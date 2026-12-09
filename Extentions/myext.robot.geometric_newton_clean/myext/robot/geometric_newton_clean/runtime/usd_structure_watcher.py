"""USD 構造変更 (`Usd.Notice.ObjectsChanged`) の検知・指紋比較・VariantSet 切り替え管理。

なぜ同一値の `SetVariantSelection` を事前に弾くのか:
    OpenUSD は Root Layer や参照アセット由来の選択値と同じ値を Session Layer に書いた場合でも
    `ResyncedPaths` 通知を発火し、コンポジション再評価と Newton コリジョン空間の再構築を引き起こす。
    そのため変更がある項目だけを Session Layer へ書き込み、全項目が一致している場合は即座に戻る。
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

StructureListener = Callable[[list[str], list[str]], None]

# コライダーの有効状態や形状寸法に直結する USD 属性名一覧 (`xformOp:transform:geometric` は含めない)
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
    """ロボット範囲内の `(Variant 選択一覧, Joint prim パス一覧, RigidBodyAPI prim パス一覧)` の指紋を返す。"""
    variants, joints, bodies = [], [], []
    for root in root_prim_paths:
        root_prim = stage.GetPrimAtPath(root)
        if not root_prim or not root_prim.IsValid():
            continue
        for prim in Usd.PrimRange(root_prim):
            if prim.HasVariantSets():
                sets = prim.GetVariantSets()
                variants.extend((str(prim.GetPath()), n, sets.GetVariantSelection(n)) for n in sets.GetNames())
            if prim.IsA(UsdPhysics.Joint):
                joints.append(str(prim.GetPath()))
            elif prim.HasAPI(UsdPhysics.RigidBodyAPI):
                bodies.append(str(prim.GetPath()))
    return tuple(variants), tuple(joints), tuple(bodies)


class UsdStructureWatcher:
    """ロボット 1 台に対する USD 変更通知購読・構造指紋・VariantSet 読み書きを担当するクラス。"""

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
        self._stage = stage
        self._source = source
        self._get_root_paths = get_root_paths
        self._get_prim_paths = get_prim_paths
        self._on_collider_dirty = on_collider_dirty
        self.maybe_changed: bool = False
        self._closed: bool = False
        self.listeners: list[StructureListener] = []

        if precomputed_signature is not None:
            self.signature: tuple | None = precomputed_signature
        else:
            self.signature = compute_structure_signature(stage, get_root_paths()) if source is not None else None

        self._notice = None
        if enable_notice:
            self.enable_notice()

    def enable_notice(self) -> None:
        if self._notice is None and not self._closed:
            self._notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_objects_changed, self._stage)

    def close(self) -> None:
        self._closed = True
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None

    def _on_objects_changed(self, notice, _sender) -> None:
        if self._closed or is_authoring():
            return
        roots = self._get_root_paths()
        watch_paths = list(dict.fromkeys([*roots, *self._get_prim_paths()]))
        collider_dirty = False
        for path in notice.GetResyncedPaths():
            p = str(path)
            p_norm = p.rstrip("/")
            if self._source is not None and not self.maybe_changed:
                if any(p == "/" or p == r or p.startswith(r + "/") or r.startswith(p_norm + "/") for r in roots):
                    self.maybe_changed = True
            if not collider_dirty and watch_paths:
                if any(p == "/" or p == w or p.startswith(w + "/") or w.startswith(p_norm + "/") for w in watch_paths):
                    collider_dirty = True
        if not collider_dirty and watch_paths:
            for path in notice.GetChangedInfoOnlyPaths():
                if path.IsPropertyPath() and path.name in COLLIDER_ATTRS:
                    prim_p = str(path.GetPrimPath())
                    if any(prim_p == w or prim_p.startswith(w + "/") for w in watch_paths):
                        collider_dirty = True
                        break
        if collider_dirty:
            self._on_collider_dirty()

    # ------------------------------------------------------------------ VariantSet 操作

    def require_source(self, what: str) -> UsdArticulationSource:
        if self._source is None:
            raise RuntimeError(
                f"{what} は既存の USD ロボットから作った GeometricRobot だけで使える(パラメータ生成ロボットは VariantSet を持たない)"
            )
        return self._source

    def variant_prims(self) -> list[Usd.Prim]:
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
        self.require_source("get_variants")
        out: dict[str, dict[str, str]] = {}
        for prim in self.variant_prims():
            sets = prim.GetVariantSets()
            out[str(prim.GetPath())] = {name: sets.GetVariantSelection(name) for name in sets.GetNames()}
        return out

    def get_variant_choices(self) -> dict[str, dict[str, list[str]]]:
        self.require_source("get_variant_choices")
        out: dict[str, dict[str, list[str]]] = {}
        for prim in self.variant_prims():
            sets = prim.GetVariantSets()
            out[str(prim.GetPath())] = {
                name: list(sets.GetVariantSet(name).GetVariantNames()) for name in sets.GetNames()
            }
        return out

    def abs_prim_path(self, prim: str) -> str:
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
        """VariantSet を検証して Session Layer へ書き込む。実際に 1 つ以上変更があれば `True` を返す。"""
        self.require_source("set_variants")
        changed = []
        for (prim, variant_set), variant in selections.items():
            target = self.resolve_variant_prim(prim, variant_set, patterns)
            vset = target.GetVariantSets().GetVariantSet(variant_set)
            names = list(vset.GetVariantNames())
            if variant not in names:
                raise ValueError(
                    f"prim {target.GetPath()} の VariantSet {variant_set!r} に Variant {variant!r} は無い。選べるもの: {names}"
                )
            if vset.GetVariantSelection() != variant:
                changed.append((target, variant_set, variant))
        if not changed:
            return False
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            for target, variant_set, variant in changed:
                target.GetVariantSets().GetVariantSet(variant_set).SetVariantSelection(variant)
        self.maybe_changed = True
        return True
