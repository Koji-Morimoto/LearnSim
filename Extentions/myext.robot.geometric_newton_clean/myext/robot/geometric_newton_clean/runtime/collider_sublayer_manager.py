"""カスタムコライダー Sublayer (`.usda` / `Sdf.Layer`) の取り付け・Mute/Unmute・取り外し管理。

このモジュールの役割:
    元のロボット USD ファイル (Root Layer や参照元アセット) を一切書き換えず、
    干渉判定用の別形状コライダー (簡易カプセル化した高速コライダーや安全マージン付きコライダー等) を定義した
    外部 `.usda` レイヤーを、実行中に抜き差し・有効/無効切り替えする責務を担当する。

レイヤーの重なり順 (上が強い意見 = Strongest Opinion):
    Session Layer
      ├─ [0] GeometricLayer (`myext.robot.geometric_newton_clean` の姿勢・物理無効化用 無名 Sublayer)
      ├─ [1] カスタムコライダー Sublayer (本クラスが `insert_idx = 1` に差し込むレイヤー)
      └─ ...
    Root Layer (元のロボット USD アセット)

なぜ `GeometricLayer` の「直下 (`index + 1`)」に差し込むのか:
    - Root Layer より上にあるため、元のロボット USD が持つコライダー定義を上書きできる。
    - `GeometricLayer` より下にあるため、`GeometricLayer` が PhysX 向けに書いた `articulationEnabled=False` や
      `xformOp:transform:geometric` (姿勢上書き) をカスタムコライダー側が誤って潰してしまう事故を防げる。
    - なお Newton 側のコライダー探索 (`is_collision_enabled_ignoring_geometric_layer`) は `GeometricLayer` 自身の
      `physics:collisionEnabled=False` だけを読み飛ばすため、カスタムコライダー Sublayer に書いた
      `physics:collisionEnabled=False` (特定リンクのコライダー無効化など) は Newton の干渉判定へ正しく反映される。
"""

from __future__ import annotations

import os
from typing import Callable, get_args

from pxr import Sdf, Usd

from ..usd.layer import GeometricLayer, LayerTarget

__all__ = ["ColliderSublayerManager"]


class ColliderSublayerManager:
    """ロボット 1 台に紐づくカスタムコライダー Sublayer 群のライフサイクルを管理するクラス。

    コライダー構成が変化したタイミング (`attach` / `set_enabled` / `detach`) でコールバック `on_reload`
    (`GeometricRobot.reload_colliders`) を呼び出し、Newton コリジョン空間の再構築フラグを立てる。
    """

    def __init__(self, stage: Usd.Stage, geom_layer: GeometricLayer, on_reload: Callable[[], object]) -> None:
        """管理対象ステージ・親 `GeometricLayer`・再読込通知コールバックを受け取って初期化する。"""
        self._stage = stage
        self._geom_layer = geom_layer
        # Sublayer の構成が変わった直後に呼ぶ通知先 (通常は `robot.reload_colliders`)
        self._on_reload = on_reload
        # 取り付けた Sublayer の `(Sdf.Layer.identifier, 挿入先 "session" | "root")` 履歴
        self._layers: list[tuple[str, LayerTarget]] = []

    @property
    def layer_identifiers(self) -> list[str]:
        """現在取り付けているカスタムコライダー Sublayer の識別子 (`Sdf.Layer.identifier`) 一覧を返す。"""
        return [ident for ident, _ in self._layers]

    def _host_layer(self, target: LayerTarget) -> Sdf.Layer:
        """Sublayer の差し込み先となる親レイヤー (`Session Layer` または `Root Layer`) を返す。"""
        if target not in get_args(LayerTarget):
            raise ValueError(f"target は {get_args(LayerTarget)} のどれか: {target!r}")
        # 既定の `"session"` ならステージ保存時にファイルへ残らない Session Layer を返す
        return self._stage.GetSessionLayer() if target == "session" else self._stage.GetRootLayer()

    def _resolve_id(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, *, must_open: bool) -> str:
        """ファイルパス・匿名レイヤー識別子・`Sdf.Layer` オブジェクトを正規の `Sdf.Layer.identifier` 文字列へ統一する。

        Args:
            layer_or_path: `.usda` ファイルパス、レイヤー識別子文字列、または開いている `Sdf.Layer`。
            must_open: `attach()` 時のように未ロードのファイルをディスクから開く必要があるときは `True`。
                `set_enabled()` / `detach()` のように既に登録済みのレイヤーを探すだけのときは `False`。
        """
        if isinstance(layer_or_path, Sdf.Layer):
            return layer_or_path.identifier
        raw = os.fspath(layer_or_path)
        # 1. すでに登録済みの identifier と完全一致すればそのまま採用する
        for ident, _ in self._layers:
            if ident == raw:
                return ident
        # 2. OpenUSD のメモリ上レイヤーレジストリに既にロードされていればその正規 identifier を使う
        found = Sdf.Layer.Find(raw)
        if found is not None:
            return found.identifier
        # 3. 新規アタッチ時はディスクからレイヤーを開く (存在しなければ FileNotFoundError)
        if must_open:
            opened = Sdf.Layer.FindOrOpen(raw)
            if opened is None:
                raise FileNotFoundError(f"コライダー Sublayer を開けない: {raw!r}")
            return opened.identifier
        # 4. Windows の大文字小文字差や相対パス表記ゆれを吸収して、登録済みファイルレイヤーと照合する
        norm_raw = os.path.normcase(os.path.abspath(raw))
        for ident, _ in self._layers:
            # 匿名レイヤー (`anon:...`) はファイルシステム上のパスを持たないため `abspath` 比較から除外する
            if not ident.startswith("anon:") and os.path.normcase(os.path.abspath(ident)) == norm_raw:
                return ident
        return raw

    @staticmethod
    def _find_entry(host: Sdf.Layer, ident: str) -> str | None:
        """親レイヤー `host.subLayerPaths` 内に既に `ident` と同一のレイヤーが登録されていれば、その登録文字列を返す。"""
        norm_ident = None if ident.startswith("anon:") else os.path.normcase(os.path.abspath(ident))
        for entry in host.subLayerPaths:
            if entry == ident:
                return entry
            # 相対パス等で登録されていても、解決後の `Sdf.Layer.identifier` が一致すれば同一レイヤーと判定する
            resolved = Sdf.Layer.Find(entry)
            if resolved is not None and resolved.identifier == ident:
                return entry
            if norm_ident is not None and not entry.startswith("anon:"):
                if os.path.normcase(os.path.abspath(entry)) == norm_ident:
                    return entry
        return None

    def attach(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, *, target: LayerTarget = "session") -> str:
        """`GeometricLayer` の直下にカスタムコライダー Sublayer を差し込み、コライダー一覧を再読込する。

        Returns:
            登録されたレイヤーの正規 `Sdf.Layer.identifier`。
        """
        ident = self._resolve_id(layer_or_path, must_open=True)
        host = self._host_layer(target)
        # 二重登録を防ぐため、まだ `subLayerPaths` に存在しない場合だけ挿入する
        if self._find_entry(host, ident) is None:
            sdf_geom = self._geom_layer.sdf_layer
            insert_idx = 0
            if sdf_geom is not None:
                sub_paths = list(host.subLayerPaths)
                # `GeometricLayer` が同じ親レイヤー上に存在する場合は、その直下 (`index + 1`) に置くことで
                # `GeometricLayer` の姿勢・物理無効化オーサリングが最優先される順序を守る
                if sdf_geom.identifier in sub_paths:
                    insert_idx = sub_paths.index(sdf_geom.identifier) + 1
            host.subLayerPaths.insert(insert_idx, ident)
        # 以前に Mute (一時無効化) されていたレイヤーを再アタッチした場合は Mute を解除して有効化する
        if self._stage.IsLayerMuted(ident):
            self._stage.UnmuteLayer(ident)
        if not any(i == ident for i, _ in self._layers):
            self._layers.append((ident, target))
        # USD 上のコライダー合成結果が変わったため、ロボットと Newton シーンのキャッシュを更新させる
        self._on_reload()
        return ident

    def set_enabled(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, enabled: bool) -> None:
        """取り付け済みのカスタムコライダー Sublayer を USD の Mute / Unmute 機能で一時的に無効化・再有効化する。

        なぜ `subLayerPaths` からの削除ではなく `MuteLayer` / `UnmuteLayer` を使うのか:
            レイヤーの重なり順 (挿入位置) を保ったまま、コンポジション対象から高速に外したり戻したりできるため。
        """
        ident = self._resolve_id(layer_or_path, must_open=False)
        if enabled:
            self._stage.UnmuteLayer(ident)
        else:
            self._stage.MuteLayer(ident)
        self._on_reload()

    def detach(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer | None = None) -> bool:
        """カスタムコライダー Sublayer を親レイヤーから取り外す (`None` を渡すと全件まとめて取り外す)。

        Returns:
            実際に 1 枚以上の Sublayer を取り外した場合は `True`、該当が無ければ `False`。
        """
        if layer_or_path is None:
            targets = list(self._layers)
        else:
            ident = self._resolve_id(layer_or_path, must_open=False)
            matched = [(i, t) for i, t in self._layers if i == ident]
            targets = matched if matched else [(ident, "session"), (ident, "root")]
        removed_any = False
        removed_ids: set[str] = set()
        for ident, target in targets:
            host = self._host_layer(target)
            entry = self._find_entry(host, ident)
            if entry is not None:
                host.subLayerPaths.remove(entry)
                removed_any = True
                removed_ids.add(ident)
            # Mute 状態のまま残ると同じステージで後から再度開いたときに黙って無効化され続けるため、取り外し時に解除しておく
            if self._stage.IsLayerMuted(ident):
                self._stage.UnmuteLayer(ident)
        if removed_ids:
            self._layers = [(i, t) for i, t in self._layers if i not in removed_ids]
        elif layer_or_path is None:
            self._layers.clear()
        if removed_any:
            self._on_reload()
        return removed_any
