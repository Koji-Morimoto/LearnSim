"""カスタムコライダー Sublayer (`.usda` / `Sdf.Layer`) の取り付け・Mute/Unmute・取り外し管理 (過剰防衛除去版)。

このモジュールの役割:
    元のロボット USD ファイル (Root Layer) を一切書き換えず、干渉判定用の別形状コライダーを定義した
    外部 `.usda` レイヤーを `GeometricLayer` の直下に差し込み、実行中に抜き差し・有効/無効切り替えする。

`moreclean` での整理点:
    `detach()` で自分がアタッチしていない未登録パスに対してまで `session` と `root` の両レイヤーを手探り走査する
    過剰防衛を廃止し、`attach()` で `self._layers` に登録した管理対象レイヤーだけを確定的に操作する。
"""

from __future__ import annotations

import os
from typing import Callable, get_args

from pxr import Sdf, Usd

from ..usd.layer import GeometricLayer, LayerTarget

__all__ = ["ColliderSublayerManager"]


class ColliderSublayerManager:
    """ロボット 1 台に紐づくカスタムコライダー Sublayer 群のライフサイクルを管理するクラス。"""

    def __init__(self, stage: Usd.Stage, geom_layer: GeometricLayer, on_reload: Callable[[], object]) -> None:
        """管理対象ステージ・親 `GeometricLayer`・コライダー再読込コールバックを受け取って初期化する。"""
        self._stage = stage
        self._geom_layer = geom_layer
        self._on_reload = on_reload
        # `attach()` で取り付けた `(正規 Sdf.Layer.identifier, 挿入先 "session" | "root")` の順序付き一覧
        self._layers: list[tuple[str, LayerTarget]] = []

    @property
    def layer_identifiers(self) -> list[str]:
        """現在取り付けているカスタムコライダー Sublayer の識別子 (`Sdf.Layer.identifier`) 一覧を返す。"""
        return [ident for ident, _ in self._layers]

    def _host_layer(self, target: LayerTarget) -> Sdf.Layer:
        """Sublayer の差し込み先となる親レイヤー (`Session Layer` または `Root Layer`) を返す。"""
        if target not in get_args(LayerTarget):
            raise ValueError(f"target は {get_args(LayerTarget)} のどれか: {target!r}")
        return self._stage.GetSessionLayer() if target == "session" else self._stage.GetRootLayer()

    def _resolve_id(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, *, must_open: bool) -> str:
        """ファイルパス・識別子文字列・`Sdf.Layer` を正規の `Sdf.Layer.identifier` へ変換する。"""
        if isinstance(layer_or_path, Sdf.Layer):
            return layer_or_path.identifier
        raw = os.fspath(layer_or_path)
        for ident, _ in self._layers:
            if ident == raw:
                return ident
        found = Sdf.Layer.Find(raw)
        if found is not None:
            return found.identifier
        if must_open:
            opened = Sdf.Layer.FindOrOpen(raw)
            if opened is None:
                raise FileNotFoundError(f"コライダー Sublayer を開けない: {raw!r}")
            return opened.identifier
        norm_raw = os.path.normcase(os.path.abspath(raw))
        for ident, _ in self._layers:
            if not ident.startswith("anon:") and os.path.normcase(os.path.abspath(ident)) == norm_raw:
                return ident
        return raw

    def attach(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, *, target: LayerTarget = "session") -> str:
        """`GeometricLayer` の直下 (`index + 1`) にカスタムコライダー Sublayer を差し込み、コライダーを再読込する。"""
        ident = self._resolve_id(layer_or_path, must_open=True)
        host = self._host_layer(target)
        sub_paths = list(host.subLayerPaths)
        if ident not in sub_paths:
            sdf_geom = self._geom_layer.sdf_layer
            # `GeometricLayer` (姿勢・物理無効化用) が同じ親レイヤーにあれば、そのすぐ下に置いて優先順位を守る
            insert_idx = (sub_paths.index(sdf_geom.identifier) + 1) if (sdf_geom and sdf_geom.identifier in sub_paths) else 0
            host.subLayerPaths.insert(insert_idx, ident)
        if self._stage.IsLayerMuted(ident):
            self._stage.UnmuteLayer(ident)
        if not any(i == ident for i, _ in self._layers):
            self._layers.append((ident, target))
        self._on_reload()
        return ident

    def set_enabled(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, enabled: bool) -> None:
        """取り付け済みカスタムコライダー Sublayer の有効・無効を USD の Mute / Unmute で切り替える。"""
        ident = self._resolve_id(layer_or_path, must_open=False)
        if enabled:
            self._stage.UnmuteLayer(ident)
        else:
            self._stage.MuteLayer(ident)
        self._on_reload()

    def detach(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer | None = None) -> bool:
        """このマネージャが取り付けたカスタムコライダー Sublayer を取り外す (`None` なら全件取り外す)。"""
        if layer_or_path is None:
            targets = list(self._layers)
        else:
            ident = self._resolve_id(layer_or_path, must_open=False)
            targets = [(i, t) for i, t in self._layers if i == ident]
        if not targets:
            return False
        removed_ids: set[str] = set()
        for ident, target in targets:
            host = self._host_layer(target)
            if ident in host.subLayerPaths:
                host.subLayerPaths.remove(ident)
                removed_ids.add(ident)
            if self._stage.IsLayerMuted(ident):
                self._stage.UnmuteLayer(ident)
        self._layers = [(i, t) for i, t in self._layers if i not in removed_ids]
        if removed_ids:
            self._on_reload()
        return bool(removed_ids)
