"""ロボット部位・関節・リンクの操作ハンドル (`GeometricJoint` / `GeometricLink` / `GeometricRobotComponent`)。

このモジュールの役割:
    多自由度の複合ロボットに対して、親 `GeometricRobot` の状態配列をコピーせず参照する軽量な部分操作ハンドルを提供する。

`moreclean` での整理点:
    `GeometricRobotComponent.set_dof_positions()` に重複していた 60 行の辞書・`dof_names`・`ignore_unknown`・`clip_length`
    解析コードを削除し、`dof_input_normalizer.normalize_dof_positions_input()` を 1 回呼んで局所軸番号 `local_idx` を
    全体軸番号 `own[local_idx]` へ写像するだけの一直線な実装に統一している。
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Literal, Sequence, get_args

import numpy as np

from ..collision.types import CollisionScope, GeometricCollisionPair, GeometricLinkSet, PairFilter
from ..model import AngleUnit, GeometricJointSpec, GeometricLinkSpec
from ..usd.reader import component_patterns, prim_matches
from .dof_input_normalizer import (
    GeometricLimitViolation,
    normalize_dof_positions_input,
    resolve_dof_selector,
)

if TYPE_CHECKING:
    from .robot import GeometricRobot

__all__ = [
    "GeometricStructureChangedError",
    "GeometricJoint",
    "GeometricLink",
    "GeometricRobotComponent",
]


class GeometricStructureChangedError(RuntimeError):
    """VariantSet 切替等でロボットの運動学構造 (DOF 数や並び順) が変わった後に、再構築前の古い `KinematicChain`・`IKSolver`・`GeometricRobotView` を使ったときに送出される例外。"""


class GeometricJoint:
    """関節 1 つに対する軽量操作ハンドル (`robot.joints["関節名"]` で取得する)。"""

    def __init__(self, robot: "GeometricRobot", spec: GeometricJointSpec) -> None:
        self._robot = robot
        self.spec = spec

    @property
    def name(self) -> str:
        """関節名。"""
        return self.spec.name

    @property
    def is_dof(self) -> bool:
        """可動関節 (`revolute` / `prismatic`) なら `True`、固定関節 (`fixed`) なら `False`。"""
        return self.spec.is_dof

    @property
    def dof_index(self) -> int:
        """親 `GeometricRobot.dof_names` 内での 0 始まり DOF 番号 (`fixed` 関節の場合は `KeyError`)。"""
        return self._robot.model.get_dof_index(self.spec.name)

    def get_position(self, *, unit: AngleUnit | None = None) -> float:
        """この関節の現在値をスカラ `float` で返す (`unit=None` 時は `robot.angle_unit` に従う)。"""
        return float(self._robot.get_dof_positions(dof_indices=self.dof_index, unit=unit)[0])

    def set_position(self, value: float, *, unit: AngleUnit | None = None) -> None:
        """この関節の値を更新する (mimic 従動軸に書いた値は主軸からの連動値で上書きされる)。"""
        self._robot.set_dof_positions([value], dof_indices=self.dof_index, unit=unit)

    def get_limits(self, *, unit: AngleUnit | None = None) -> tuple[float, float]:
        """この関節の `(下限値, 上限値)` タプルを返す。"""
        lower, upper = self._robot.get_dof_limits(dof_indices=self.dof_index, unit=unit)
        return float(lower[0]), float(upper[0])


class GeometricLink:
    """リンク 1 つに対する軽量参照ハンドル (`robot.links["リンク名"]` で取得する)。"""

    def __init__(self, robot: "GeometricRobot", spec: GeometricLinkSpec, index: int) -> None:
        self._robot = robot
        self.spec = spec
        self.index = index

    @property
    def name(self) -> str:
        """リンク名。"""
        return self.spec.name

    @property
    def prim_path(self) -> str | None:
        """対応する USD prim パス (USD 上に実体を持たない仮想フレームの場合は `None`)。"""
        return self._robot.link_path_map.get(self.spec.name)

    def get_world_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """リンクのワールド姿勢 `(位置 shape:(3,), 四元数 (w,x,y,z) shape:(4,))` を返す。"""
        pos, quat = self._robot.get_link_world_poses(link_indices=self.index)
        return pos[0], quat[0]

    def get_world_matrix(self) -> np.ndarray:
        """リンクの列ベクトル形式 4x4 ワールド同次変換行列 (`shape: (4, 4)`) を返す。"""
        return self._robot.get_link_world_matrices()[self.index]


class GeometricRobotComponent:
    """複合ロボット内の 1 部位 (アーム 1 本・グリッパ等) を操作する部分ビュー。状態は親 `GeometricRobot` と共有する。"""

    def __init__(self, robot: "GeometricRobot", name: str) -> None:
        self._robot = robot
        self.name = name
        # `(キャッシュ時の structure_version, 所属リンク名リスト, 親ロボット上の全体 DOF 番号配列, ローカル軸名リスト, ローカル名前->番号辞書)`
        self._cache: tuple[int, list[str], np.ndarray, list[str], dict[str, int]] | None = None

    def _resolve(self) -> tuple[list[str], np.ndarray, list[str], dict[str, int]]:
        """この構成要素の所属リンクと DOF 対応表を返し、親ロボットが再構築されていれば自動更新する。"""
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
            # 子リンクがこの構成要素に属している可動関節を、この構成要素の担当 DOF とする
            dofs = np.array([d for d, j in enumerate(model.dof_joints) if j.child_link in members], dtype=int)
            all_names = robot.dof_names
            own_names = [all_names[int(d)] for d in dofs]
            local_name_map = {n: i for i, n in enumerate(own_names)}
            self._cache = (version, links, dofs, own_names, local_name_map)
        return self._cache[1], self._cache[2], self._cache[3], self._cache[4]

    @property
    def robot(self) -> "GeometricRobot":
        """親の `GeometricRobot` インスタンス。"""
        return self._robot

    @property
    def link_names(self) -> list[str]:
        """この構成要素に属するリンク名一覧。"""
        return list(self._resolve()[0])

    @property
    def dof_indices(self) -> np.ndarray:
        """親ロボット全体の DOF 配列における、この構成要素の DOF 番号配列。"""
        return self._resolve()[1].copy()

    @property
    def num_dofs(self) -> int:
        """この構成要素が持つ可動関節軸数 (mimic 従動軸を含む)。"""
        return len(self._resolve()[1])

    @property
    def dof_names(self) -> list[str]:
        """この構成要素に属する可動関節名一覧。"""
        return list(self._resolve()[2])

    @property
    def independent_dof_indices(self) -> np.ndarray:
        """構成要素内のローカル DOF 番号 (`0..self.num_dofs-1`) のうち、mimic 従動軸を除いた独立軸の番号配列。"""
        own = self._resolve()[1]
        indep_set = set(self._robot.independent_dof_indices.tolist())
        return np.array([i for i, d in enumerate(own) if int(d) in indep_set], dtype=int)

    @property
    def independent_dof_names(self) -> list[str]:
        """この構成要素内の独立可動軸 (mimic 従動軸を除く) の名前一覧。"""
        names = self._resolve()[2]
        return [names[i] for i in self.independent_dof_indices]

    @property
    def link_paths(self) -> list[str | None]:
        """この構成要素に属する各リンクの USD prim パス一覧。"""
        return [self._robot.link_path_map.get(n) for n in self._resolve()[0]]

    def _global_dof_indices(self, dof_indices, dof_names: str | Sequence[str] | None) -> np.ndarray:
        """構成要素内のローカル `dof_indices` または `dof_names` を、親ロボット全体の DOF 番号配列へ変換する。"""
        _, own, own_names, local_map = self._resolve()
        local_idx = resolve_dof_selector(dof_indices, dof_names, len(own), local_map, own_names)
        return own[local_idx]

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
        """この構成要素の関節値を更新する (`normalize_dof_positions_input` で局所番号へ正規化してから親ロボットへ渡す)。"""
        _, own, own_names, local_map = self._resolve()
        normalized = normalize_dof_positions_input(
            positions,
            dof_indices=dof_indices,
            dof_names=dof_names,
            num_dofs=len(own),
            name_to_idx=local_map,
            all_dof_names=own_names,
            ignore_unknown=ignore_unknown,
            clip_length=clip_length,
        )
        if normalized is None:
            return
        local_idx, values = normalized
        self._robot.set_dof_positions(values, dof_indices=own[local_idx], unit=unit)

    def get_dof_positions(
        self,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
    ) -> np.ndarray:
        """この構成要素に属する関節の現在値配列を返す。"""
        return self._robot.get_dof_positions(dof_indices=self._global_dof_indices(dof_indices, dof_names), unit=unit)

    def get_dof_positions_dict(
        self,
        *,
        dof_names: str | Sequence[str] | None = None,
        independent_only: bool = False,
        unit: AngleUnit | None = None,
    ) -> dict[str, float]:
        """この構成要素に属する関節の現在値を `{軸名: 値}` の辞書で返す。"""
        if dof_names is not None:
            req = [dof_names] if isinstance(dof_names, str) else list(dof_names)
            vals = self.get_dof_positions(dof_names=req, unit=unit)
            return dict(zip(req, vals.tolist()))
        if independent_only:
            l_idx = self.independent_dof_indices
            own_names = self.dof_names
            names = [own_names[i] for i in l_idx]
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
        """この構成要素に属する関節の `(下限配列, 上限配列)` を返す。"""
        return self._robot.get_dof_limits(dof_indices=self._global_dof_indices(dof_indices, dof_names), unit=unit)

    def get_limit_violations(
        self,
        *,
        atol: float = 1e-6,
        include_at_limit: bool = True,
        unit: AngleUnit | None = None,
    ) -> list[GeometricLimitViolation]:
        """この構成要素に属する関節のうち、リミットに到達または超過している軸の一覧を返す。"""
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
        """この構成要素内でリミットに到達・超過している `{子リンク名: "lower" | "upper"}` の辞書を返す。"""
        return {v.child_link: v.side for v in self.get_limit_violations(atol=atol, include_at_limit=include_at_limit)}

    def get_link_world_poses(self) -> tuple[np.ndarray, np.ndarray]:
        """この構成要素に属する全リンクのワールド姿勢 `(位置 (L_c, 3), 四元数 (w,x,y,z) (L_c, 4))` を返す。"""
        return self._robot.get_link_world_poses(link_indices=self._robot.get_link_indices(self._resolve()[0]))

    def _patterns(self) -> list[str]:
        """この構成要素が担当する USD prim パス範囲のマッチパターン一覧を返す (`VariantSet` 探索範囲の絞り込み用)。"""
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
        """この構成要素の prim 範囲内にある `VariantSet` を切り替える。"""
        self._robot.set_variants({(prim, variant_set): variant}, _patterns=None if prim is not None else self._patterns())

    def get_variants(self) -> dict[str, dict[str, str]]:
        """この構成要素の prim 範囲内にある `VariantSet` の現在選択値を返す。"""
        patterns = self._patterns()
        return {p: v for p, v in self._robot.get_variants().items() if any(prim_matches(p, pat) for pat in patterns)}

    @property
    def link_set(self) -> GeometricLinkSet:
        """この構成要素に属するリンク集合を表す `GeometricLinkSet`。"""
        return GeometricLinkSet(self._robot, self._resolve()[0], self.name)

    def check_collisions(
        self,
        scope: CollisionScope | None = None,
        *,
        clearance: float = 0.0,
        extra_filter: PairFilter | None = None,
        ignore_prim_paths: Sequence[str] = (),
    ) -> list[GeometricCollisionPair]:
        """この構成要素に対する Newton 0 フレーム干渉判定を行う (`scope="within"` はこの構成要素内リンク同士)。"""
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
        """この構成要素について `max_distance` [m] 以内に接近しているペア一覧を距離の近い順で返す。"""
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
        """この構成要素に 1 組でも干渉があれば `True` を返す。"""
        return bool(self.check_collisions(scope, **kwargs))
