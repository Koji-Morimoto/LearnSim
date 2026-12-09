"""ロボット部位・関節・リンクの操作ハンドル (`GeometricJoint` / `GeometricLink` / `GeometricRobotComponent`)。

曖昧な `handles.py` という名前を避け、責務 (ロボットの部分要素ハンドル) を明示したモジュール。
干渉判定はすべて Newton 自前コリジョン空間 (`robot.scene`) へ直結しており、PhysX とのバックエンド分岐を持たない。
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Literal, Mapping, Sequence, get_args

import numpy as np

from ..collision.types import CollisionScope, GeometricCollisionPair, GeometricLinkSet, PairFilter
from ..model import AngleUnit, GeometricJointSpec, GeometricLinkSpec
from ..usd.reader import component_patterns, prim_matches
from .dof_input_normalizer import GeometricLimitViolation, as_indices

if TYPE_CHECKING:
    from .robot import GeometricRobot

__all__ = [
    "GeometricStructureChangedError",
    "GeometricJoint",
    "GeometricLink",
    "GeometricRobotComponent",
]


class GeometricStructureChangedError(RuntimeError):
    """ロボットの運動学構造 (DOF の並び) が変わった後に、古い構造で作った `KinematicChain` / `IKSolver` / `GeometricRobotView` を使おうとした。"""


class GeometricJoint:
    """関節 1 つに対する軽量ハンドル。`robot.joints["名前"]` で取得する。"""

    def __init__(self, robot: "GeometricRobot", spec: GeometricJointSpec) -> None:
        self._robot = robot
        self.spec = spec

    @property
    def name(self) -> str:
        return self.spec.name

    @property
    def is_dof(self) -> bool:
        return self.spec.is_dof

    @property
    def dof_index(self) -> int:
        return self._robot.model.get_dof_index(self.spec.name)

    def get_position(self, *, unit: AngleUnit | None = None) -> float:
        return float(self._robot.get_dof_positions(dof_indices=self.dof_index, unit=unit)[0])

    def set_position(self, value: float, *, unit: AngleUnit | None = None) -> None:
        """この関節の値を変更する。mimic の従動軸に書いた値は参照軸から計算された値で上書きされる。"""
        self._robot.set_dof_positions([value], dof_indices=self.dof_index, unit=unit)

    def get_limits(self, *, unit: AngleUnit | None = None) -> tuple[float, float]:
        lower, upper = self._robot.get_dof_limits(dof_indices=self.dof_index, unit=unit)
        return float(lower[0]), float(upper[0])


class GeometricLink:
    """リンク 1 つに対する軽量ハンドル。`robot.links["名前"]` で取得する。"""

    def __init__(self, robot: "GeometricRobot", spec: GeometricLinkSpec, index: int) -> None:
        self._robot = robot
        self.spec = spec
        self.index = index

    @property
    def name(self) -> str:
        return self.spec.name

    @property
    def prim_path(self) -> str | None:
        return self._robot.link_path_map.get(self.spec.name)

    def get_world_pose(self) -> tuple[np.ndarray, np.ndarray]:
        pos, quat = self._robot.get_link_world_poses(link_indices=self.index)
        return pos[0], quat[0]

    def get_world_matrix(self) -> np.ndarray:
        return self._robot.get_link_world_matrices()[self.index]


class GeometricRobotComponent:
    """結合ロボットの構成要素 (アーム 1 本・グリッパ等) を表す部分ビュー。状態は親 `GeometricRobot` と共有する。"""

    def __init__(self, robot: "GeometricRobot", name: str) -> None:
        self._robot = robot
        self.name = name
        self._cache: tuple[int, list[str], np.ndarray] | None = None

    def _resolve(self) -> tuple[list[str], np.ndarray]:
        robot = self._robot
        version = robot.structure_version
        if self._cache is None or self._cache[0] != version:
            model = robot.model
            if self.name not in model.components:
                raise KeyError(
                    f"構成要素 {self.name!r} は、作り直した後のロボットに無い。ある名前: {list(model.components)}"
                )
            links = list(model.components[self.name])
            members = set(links)
            dofs = np.array([d for d, j in enumerate(model.dof_joints) if j.child_link in members], dtype=int)
            self._cache = (version, links, dofs)
        return self._cache[1], self._cache[2]

    @property
    def robot(self) -> "GeometricRobot":
        return self._robot

    @property
    def link_names(self) -> list[str]:
        return list(self._resolve()[0])

    @property
    def dof_indices(self) -> np.ndarray:
        return self._resolve()[1].copy()

    @property
    def num_dofs(self) -> int:
        return len(self._resolve()[1])

    @property
    def dof_names(self) -> list[str]:
        names = self._robot.dof_names
        return [names[d] for d in self._resolve()[1]]

    @property
    def independent_dof_indices(self) -> np.ndarray:
        own = self._resolve()[1]
        indep_set = set(self._robot.independent_dof_indices.tolist())
        return np.array([i for i, d in enumerate(own) if int(d) in indep_set], dtype=int)

    @property
    def independent_dof_names(self) -> list[str]:
        names = self.dof_names
        return [names[i] for i in self.independent_dof_indices]

    @property
    def link_paths(self) -> list[str | None]:
        return [self._robot.link_path_map.get(n) for n in self._resolve()[0]]

    def _map(self, dof_indices, dof_names=None) -> np.ndarray:
        own = self._resolve()[1]
        if dof_names is None:
            return own[as_indices(dof_indices, len(own))]
        if dof_indices is not None:
            raise ValueError("dof_indices と dof_names は同時に指定できない")
        own_names = self.dof_names
        name_to_global = {n: int(g) for n, g in zip(own_names, own)}
        req = [dof_names] if isinstance(dof_names, str) else list(dof_names)
        missing = [n for n in req if n not in name_to_global]
        if missing:
            raise KeyError(f"構成要素 {self.name!r} に存在しない DOF 名: {missing} (利用可能: {own_names})")
        return np.fromiter((name_to_global[n] for n in req), dtype=int, count=len(req))

    def set_dof_positions(
        self,
        positions,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
        ignore_unknown: bool = False,
        clip_length: bool = False,
    ) -> None:
        if isinstance(positions, Mapping):
            if dof_indices is not None or dof_names is not None:
                raise ValueError("positions に辞書を渡すときは dof_indices / dof_names を併用できない")
            if not positions:
                return
            if ignore_unknown:
                own = self._resolve()[1]
                name_to_global = {n: int(g) for n, g in zip(self.dof_names, own)}
                matched = [(name_to_global[k], v) for k, v in positions.items() if k in name_to_global]
                if not matched:
                    return
                g_idx = np.fromiter((i for i, _ in matched), dtype=int, count=len(matched))
                vals = np.fromiter((v for _, v in matched), dtype=float, count=len(matched))
                self._robot.set_dof_positions(vals, dof_indices=g_idx, unit=unit)
                return
            keys = list(positions.keys())
            g_idx = self._map(None, keys)
            vals = np.fromiter((positions[k] for k in keys), dtype=float, count=len(keys))
            self._robot.set_dof_positions(vals, dof_indices=g_idx, unit=unit)
            return
        if dof_names is not None:
            if dof_indices is not None:
                raise ValueError("dof_indices と dof_names は同時に指定できない")
            req = [dof_names] if isinstance(dof_names, str) else list(dof_names)
            raw_vals = np.asarray(positions, dtype=float).reshape(-1)
            if raw_vals.shape[0] != len(req):
                if not clip_length:
                    raise ValueError(f"positions の個数 {raw_vals.shape[0]} が DOF の個数 {len(req)} と合わない")
                n = min(raw_vals.shape[0], len(req))
                if n == 0:
                    return
                raw_vals = raw_vals[:n]
                req = req[:n]
            if ignore_unknown:
                own = self._resolve()[1]
                name_to_global = {n: int(g) for n, g in zip(self.dof_names, own)}
                keep_src = [i for i, n in enumerate(req) if n in name_to_global]
                if not keep_src:
                    return
                g_idx = np.fromiter((name_to_global[req[i]] for i in keep_src), dtype=int, count=len(keep_src))
                self._robot.set_dof_positions(raw_vals[keep_src], dof_indices=g_idx, unit=unit)
                return
            self._robot.set_dof_positions(raw_vals, dof_indices=self._map(None, req), unit=unit)
            return
        self._robot.set_dof_positions(
            positions,
            dof_indices=self._map(dof_indices, None),
            unit=unit,
            clip_length=clip_length,
        )

    def get_limit_violations(
        self,
        *,
        atol: float = 1e-6,
        include_at_limit: bool = True,
        unit: AngleUnit | None = None,
    ) -> list[GeometricLimitViolation]:
        own_set = set(int(d) for d in self._resolve()[1].tolist())
        return [
            v
            for v in self._robot.get_limit_violations(atol=atol, include_at_limit=include_at_limit, unit=unit)
            if v.dof_index in own_set
        ]

    def get_limit_violation_links(
        self,
        *,
        atol: float = 1e-6,
        include_at_limit: bool = True,
    ) -> dict[str, Literal["lower", "upper"]]:
        return {v.child_link: v.side for v in self.get_limit_violations(atol=atol, include_at_limit=include_at_limit)}

    def get_dof_positions(
        self,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
    ) -> np.ndarray:
        return self._robot.get_dof_positions(dof_indices=self._map(dof_indices, dof_names), unit=unit)

    def get_dof_positions_dict(
        self,
        *,
        dof_names: str | Sequence[str] | None = None,
        independent_only: bool = False,
        unit: AngleUnit | None = None,
    ) -> dict[str, float]:
        if dof_names is not None:
            req = [dof_names] if isinstance(dof_names, str) else list(dof_names)
            vals = self.get_dof_positions(dof_names=req, unit=unit)
            return dict(zip(req, vals.tolist()))
        if independent_only:
            l_idx = self.independent_dof_indices
            names = [self.dof_names[i] for i in l_idx]
            vals = self.get_dof_positions(dof_indices=l_idx, unit=unit)
            return dict(zip(names, vals.tolist()))
        names = self.dof_names
        vals = self.get_dof_positions(unit=unit)
        return dict(zip(names, vals.tolist()))

    def get_dof_limits(
        self,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        return self._robot.get_dof_limits(dof_indices=self._map(dof_indices, dof_names), unit=unit)

    def get_link_world_poses(self) -> tuple[np.ndarray, np.ndarray]:
        return self._robot.get_link_world_poses(link_indices=self._robot.get_link_indices(self._resolve()[0]))

    def _patterns(self) -> list[str]:
        source = self._robot._watcher.require_source("構成要素の set_variant")
        info = self._robot.info
        if info is not None and self.name in info.component_prim_paths:
            return list(info.component_prim_paths[self.name])
        spec = (source.components or {}).get(self.name)
        if spec is None:
            raise RuntimeError(
                f"構成要素 {self.name!r} は IsaacRobotAPI 自動生成または UsdArticulationSource(components=...) 由来ではないため、prim の範囲が決まらない"
            )
        return component_patterns(spec)

    def set_variant(self, variant_set: str, variant: str, *, prim: str | None = None) -> None:
        self._robot.set_variants({(prim, variant_set): variant}, _patterns=None if prim is not None else self._patterns())

    def get_variants(self) -> dict[str, dict[str, str]]:
        patterns = self._patterns()
        return {p: v for p, v in self._robot.get_variants().items() if any(prim_matches(p, pat) for pat in patterns)}

    @property
    def link_set(self) -> GeometricLinkSet:
        return GeometricLinkSet(self._robot, self._resolve()[0], self.name)

    def check_collisions(
        self,
        scope: CollisionScope | None = None,
        *,
        clearance: float = 0.0,
        extra_filter: PairFilter | None = None,
        ignore_prim_paths: Sequence[str] = (),
    ) -> list[GeometricCollisionPair]:
        """この構成要素に対する Newton 0 フレーム干渉判定 (`scope="within"` はこの構成要素内リンク同士)。"""
        self._robot._ensure_current()
        resolved_scope: CollisionScope = self._robot._default_scope() if scope is None else scope
        if resolved_scope not in get_args(CollisionScope):
            raise ValueError(f"scope は {get_args(CollisionScope)} のどれか: {resolved_scope!r}")
        return self._robot.scene.check_collisions(
            self._robot,
            link_set=self.link_set,
            scope=resolved_scope,
            clearance=clearance,
            extra_filter=extra_filter,
            ignore_prim_paths=ignore_prim_paths,
        )

    def compute_clearances(
        self,
        scope: CollisionScope | None = None,
        *,
        max_distance: float = 0.05,
        extra_filter: PairFilter | None = None,
        ignore_prim_paths: Sequence[str] = (),
    ) -> list[GeometricCollisionPair]:
        self._robot._ensure_current()
        return self._robot.scene.compute_clearances(
            self._robot,
            link_set=self.link_set,
            scope=scope,
            max_distance=max_distance,
            extra_filter=extra_filter,
            ignore_prim_paths=ignore_prim_paths,
        )

    def is_in_collision(self, scope: CollisionScope | None = None, **kwargs) -> bool:
        return bool(self.check_collisions(scope, **kwargs))
