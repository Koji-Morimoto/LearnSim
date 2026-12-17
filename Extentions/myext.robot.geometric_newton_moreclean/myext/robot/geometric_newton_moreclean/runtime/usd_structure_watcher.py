"""USD 構造変更 (`Usd.Notice.ObjectsChanged`) の検知・構造指紋比較・VariantSet 切り替え管理。

このモジュールの役割:
    USD ステージ上でロボットのエンドエフェクタやツールを `VariantSet` で切り替えたとき、または外部操作で
    関節・リンク・コライダー属性が変更されたときに、それを検知して `GeometricRobot` の運動学モデル再構築や
    コライダー再読込へつなげる責務を担当する。

データと処理の流れ:
    1. 通常監視 (`_on_objects_changed`):
       OpenUSD から届く `Usd.Notice.ObjectsChanged` は高頻度で発火するため、通知コールバック内では重い再構築を行わず、
       `self.maybe_changed = True` という軽いフラグだけを立てる (遅延再構築パターン)。
    2. 実変更の判定 (`compute_structure_signature`):
       次に `robot.model` や `robot.set_dof_positions()` が呼ばれた時点で `GeometricRobot._ensure_current()` が走り、
       `(Variant 選択一覧, Joint パス一覧, RigidBody パス一覧)` のタプル指紋 (`signature`) を前回と比較する。
       指紋が本当に変わっていたときだけ重い `_rebuild()` を実行する。
    3. 同一値 `SetVariantSelection` の事前スキップ (`apply_variant_selections`):
       OpenUSD の `SetVariantSelection()` は、現在選択されている値と全く同じ文字列を書き込んだ場合でも
       `ResyncedPaths` 通知を飛ばし、コンポジション再評価と Newton コリジョン空間の再構築を引き起こしてしまう。
       そのため書き込む前に現在値と比較し、実際に値が変わる VariantSet だけを `Session Layer` へ書き込む。
"""

from __future__ import annotations

from typing import Callable, Mapping, Sequence

from pxr import Tf, Usd, UsdPhysics

from ..usd.layer import is_authoring
from ..usd.reader import UsdArticulationSource, prim_matches

__all__ = [
    "StructureListener",
    "COLLIDER_ATTRS",
    "compute_structure_signature",
    "UsdStructureWatcher",
]

# ロボット構造の再構築完了時に `(旧 DOF 名リスト, 新 DOF 名リスト)` を受け取るコールバック型
StructureListener = Callable[[list[str], list[str]], None]

# コライダーの有効・無効や形状サイズに直結する USD 属性名の集合。
# 注意: 通常の関節動作で毎フレーム書き換わる姿勢属性 (`xformOp:transform:geometric`) をここに入れてしまうと、
# 姿勢更新のたびにコライダー再構築が走ってしまうため、形状そのものを変える属性だけを列挙している。
COLLIDER_ATTRS = frozenset(
    (
        "physics:collisionEnabled",
        "physics:approximation",
        "radius",
        "size",
        "height",
        "axis",
        "points",
        "faceVertexCounts",
        "faceVertexIndices",
    )
)


def compute_structure_signature(stage: Usd.Stage, root_prim_paths: Sequence[str]) -> tuple:
    """ロボットのルート prim 群配下を走査し、運動学構造を表すイミュータブルな指紋タプルを返す。

    Returns:
        `(variants_tuple, joint_paths_tuple, rigid_body_paths_tuple)` の 3 要素タプル。
        このタプルが前回と一致していれば、USD 通知が飛んでいても関節・リンク構成は変わっていないと判断できる。
    """
    variants, joints, bodies = [], [], []
    for root in root_prim_paths:
        root_prim = stage.GetPrimAtPath(root)
        if not root_prim or not root_prim.IsValid():
            continue
        for prim in Usd.PrimRange(root_prim):
            # 1. 各 prim が持つ VariantSet 名と現在の選択値 (例: ("/World/Robot/tool", "Gripper", "hand_a"))
            if prim.HasVariantSets():
                sets = prim.GetVariantSets()
                variants.extend((str(prim.GetPath()), n, sets.GetVariantSelection(n)) for n in sets.GetNames())
            # 2. 関節 prim と剛体リンク prim のパス一覧 (Variant 切替で子階層が差し替わるとここが変化する)
            if prim.IsA(UsdPhysics.Joint):
                joints.append(str(prim.GetPath()))
            elif prim.HasAPI(UsdPhysics.RigidBodyAPI):
                bodies.append(str(prim.GetPath()))
    return tuple(variants), tuple(joints), tuple(bodies)


class UsdStructureWatcher:
    """ロボット 1 台に対する USD 変更通知購読・構造指紋保持・VariantSet 読み書きを担当するクラス。

    注意:
        `GeometricRobotView` で数百〜千台をまとめて管理するときは、台数分の `Tf.Notice` リスナーを登録すると
        USD 通知のたびに `O(台数)` のコールバックが走って重くなる。そのため View 管理下のロボットでは
        `enable_notice=False` で生成し、View 側の単一リスナーから一括ディスパッチする。
    """

    def __init__(
        self,
        stage: Usd.Stage,
        source: UsdArticulationSource | None,
        *,
        get_root_paths: Callable[[], list[str]],
        get_prim_paths: Callable[[], list[str]],
        on_collider_dirty: Callable[[], None],
        precomputed_signature: tuple | None = None,
        enable_notice: bool = True,
    ) -> None:
        """監視対象ステージとパス取得コールバックを受け取り、必要なら `ObjectsChanged` 購読を開始する。"""
        self._stage = stage
        # DH / URDF 等のパラメータ生成ロボットでは `source=None` (USD 上の Articulation / VariantSet を持たない)
        self._source = source
        # 再構築でルートやリンクのパス一覧が差し替わっても常に最新リストを参照できるよう関数で受け取る
        self._get_root_paths = get_root_paths
        self._get_prim_paths = get_prim_paths
        # コライダー形状や有効フラグが外部変更されたときに呼ぶ無効化コールバック (`robot._invalidate_colliders`)
        self._on_collider_dirty = on_collider_dirty
        # USD からロボット範囲に関わる `ResyncedPaths` 通知を受け取ったときに立つ「要確認」フラグ
        self.maybe_changed: bool = False
        self._closed: bool = False
        # 構造再構築の完了時に通知する外部リスナー一覧
        self.listeners: list[StructureListener] = []

        # View のテンプレート複製時は親テンプレートからパス置換済みの指紋 (`precomputed_signature`) を受け取り、
        # 生成時の無駄な USD 全 prim 走査を省略する
        if precomputed_signature is not None:
            self.signature: tuple | None = precomputed_signature
        else:
            self.signature = compute_structure_signature(stage, get_root_paths()) if source is not None else None

        self._notice = None
        if enable_notice:
            self.enable_notice()

    def enable_notice(self) -> None:
        """このロボット個別の `Usd.Notice.ObjectsChanged` リスナーを有効化する (View 管理から単体へ昇格する際にも呼ぶ)。"""
        if self._notice is None and not self._closed:
            self._notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_objects_changed, self._stage)

    def close(self) -> None:
        """登録した `Tf.Notice` リスナーを解除し、以降の通知処理を停止する。"""
        self._closed = True
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None

    def _on_objects_changed(self, notice, _sender) -> None:
        """OpenUSD で prim の追加・削除・Variant 切替・属性変更が起きたときに呼ばれるイベントハンドラ。"""
        # すでにクローズ済み、またはこの拡張自身が `with authoring():` 内で Sublayer を書き換えている最中は無視する
        # (自分の姿勢書き込みで自分を再構築する無限ループを防ぐため)
        if self._closed or is_authoring():
            return
        roots = self._get_root_paths()
        watch_paths = list(dict.fromkeys([*roots, *self._get_prim_paths()]))
        collider_dirty = False

        # 1. `ResyncedPaths`: VariantSet 切替・Sublayer 挿抜・prim 追加削除など階層構造が再評価されたパス
        for path in notice.GetResyncedPaths():
            p = str(path)
            p_norm = p.rstrip("/")
            # ロボットのルート自体、その子孫 (`p.startswith(r + "/")`)、または親階層 (`r.startswith(p_norm + "/")`) が
            # 再同期されたら、次回のアクセス時に構造指紋を再チェックさせる
            if self._source is not None and not self.maybe_changed:
                if any(p == "/" or p == r or p.startswith(r + "/") or r.startswith(p_norm + "/") for r in roots):
                    self.maybe_changed = True
            if not collider_dirty and watch_paths:
                if any(p == "/" or p == w or p.startswith(w + "/") or w.startswith(p_norm + "/") for w in watch_paths):
                    collider_dirty = True

        # 2. `ChangedInfoOnlyPaths`: 階層構造は変わらず属性値だけが書き換わったパス (例: 半径 `radius` や `collisionEnabled`)
        if not collider_dirty and watch_paths:
            for path in notice.GetChangedInfoOnlyPaths():
                if path.IsPropertyPath() and path.name in COLLIDER_ATTRS:
                    prim_p = str(path.GetPrimPath())
                    if any(prim_p == w or prim_p.startswith(w + "/") for w in watch_paths):
                        collider_dirty = True
                        break

        if collider_dirty:
            self._on_collider_dirty()

    # ==========================================================================
    # VariantSet 読み取り・検証・Session Layer への切り替え書き込み
    # ==========================================================================

    def require_source(self, what: str) -> UsdArticulationSource:
        """USD Articulation 由来のロボットであることを確認し、非対応 (DH/URDF 生成等) なら理由付きで例外を送出する。"""
        if self._source is None:
            raise RuntimeError(
                f"{what} は既存の USD ロボットから作った GeometricRobot だけで使える(パラメータ生成ロボットは VariantSet を持たない)"
            )
        return self._source

    def variant_prims(self) -> list[Usd.Prim]:
        """ロボットのルート prim 配下で 1 つ以上の `VariantSet` を持つすべての prim を列挙する。"""
        out = []
        for root in self._get_root_paths():
            root_prim = self._stage.GetPrimAtPath(root)
            if not root_prim or not root_prim.IsValid():
                continue
            for prim in Usd.PrimRange(root_prim):
                if prim.HasVariantSets():
                    out.append(prim)
        return out

    def get_variants(self) -> dict[str, dict[str, str]]:
        """現在選択されている Variant 一覧を `{prim_path: {variant_set_name: selected_variant}}` 形式で返す。"""
        self.require_source("get_variants")
        out: dict[str, dict[str, str]] = {}
        for prim in self.variant_prims():
            sets = prim.GetVariantSets()
            out[str(prim.GetPath())] = {name: sets.GetVariantSelection(name) for name in sets.GetNames()}
        return out

    def get_variant_choices(self) -> dict[str, dict[str, list[str]]]:
        """選択可能な Variant 候補一覧を `{prim_path: {variant_set_name: [choice1, choice2, ...]}}` 形式で返す。"""
        self.require_source("get_variant_choices")
        out: dict[str, dict[str, list[str]]] = {}
        for prim in self.variant_prims():
            sets = prim.GetVariantSets()
            out[str(prim.GetPath())] = {
                name: list(sets.GetVariantSet(name).GetVariantNames()) for name in sets.GetNames()
            }
        return out

    def abs_prim_path(self, prim: str) -> str:
        """相対 prim パス (例: `"arm0/tool"`) が渡された場合、ロボットの第 1 ルートパス基準の絶対パスへ補完する。"""
        if prim.startswith("/"):
            return prim.rstrip("/")
        roots = self._get_root_paths()
        return f"{roots[0]}/{prim}".rstrip("/") if prim else roots[0]

    def resolve_variant_prim(
        self,
        prim: str | None,
        variant_set: str,
        patterns: Sequence[str] | None = None,
    ) -> Usd.Prim:
        """切り替え対象の `Usd.Prim` を特定する。

        `prim=None` の場合はロボット全体 (または構成要素の `patterns` 範囲内) から `variant_set` を持つ prim を自動検索し、
        ちょうど 1 個だけ見つかった場合に採用する (複数アーム等で曖昧な場合は候補パスを列挙して明示指定を促す)。
        """
        if prim is None:
            candidates = [p for p in self.variant_prims() if p.GetVariantSets().HasVariantSet(variant_set)]
            if patterns is not None:
                candidates = [p for p in candidates if any(prim_matches(str(p.GetPath()), pat) for pat in patterns)]
            if len(candidates) == 1:
                return candidates[0]
            where = "" if patterns is None else f"(範囲 {list(patterns)})"
            if not candidates:
                raise ValueError(
                    f"VariantSet {variant_set!r} を持つ prim が無い{where}。ある VariantSet: {self.get_variant_choices()}"
                )
            raise ValueError(
                f"VariantSet {variant_set!r} を持つ prim が複数ある{where}。prim= で選ぶ: {[str(p.GetPath()) for p in candidates]}"
            )
        path = self.abs_prim_path(prim)
        target = self._stage.GetPrimAtPath(path)
        if not target or not target.IsValid():
            raise ValueError(f"prim が無い: {path}")
        roots = self._get_root_paths()
        if not any(path == r or path.startswith(r + "/") for r in roots):
            raise ValueError(f"prim {path} はロボットの範囲 {roots} の外")
        if not target.GetVariantSets().HasVariantSet(variant_set):
            raise ValueError(
                f"prim {path} に VariantSet {variant_set!r} は無い。ある VariantSet: {list(target.GetVariantSets().GetNames())}"
            )
        return target

    def apply_variant_selections(
        self,
        selections: Mapping[tuple[str | None, str], str],
        *,
        patterns: Sequence[str] | None = None,
    ) -> bool:
        """指定された Variant 選択群を検証し、現在値から変化がある項目だけを `Session Layer` へ書き込む。

        なぜ Root Layer ではなく `Session Layer` へ書き込むのか:
            元のロボット USD アセットやステージファイルを汚さず、実行セッション中だけの非破壊な切り替えにするため。
            (Fabric は合成後のキャッシュであって Variant コンポジション機能を持たないため、USD の Session Layer へ書く必要がある。)

        Returns:
            1 つ以上の Variant 選択値が実際に変更されたら `True`、すべて現在値と同じでスキップしたら `False`。
        """
        self.require_source("set_variants")
        changed = []
        # 先に全指定の妥当性検査を済ませ、途中で例外が出たときに半端な書き込みが残らないようにする
        for (prim, variant_set), variant in selections.items():
            target = self.resolve_variant_prim(prim, variant_set, patterns)
            vset = target.GetVariantSets().GetVariantSet(variant_set)
            names = list(vset.GetVariantNames())
            if variant not in names:
                raise ValueError(
                    f"prim {target.GetPath()} の VariantSet {variant_set!r} に Variant {variant!r} は無い。選べるもの: {names}"
                )
            # 同一値を再設定すると無駄な `ResyncedPaths` 通知と再構築が走るため、実際に変わるものだけを抽出する
            if vset.GetVariantSelection() != variant:
                changed.append((target, variant_set, variant))
        if not changed:
            return False
        # `Usd.EditContext` で書き込み先を `Session Layer` に限定して選択値を反映する
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            for target, variant_set, variant in changed:
                target.GetVariantSets().GetVariantSet(variant_set).SetVariantSelection(variant)
        self.maybe_changed = True
        return True
