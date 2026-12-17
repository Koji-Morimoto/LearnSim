"""ロボット部位・関節・リンクの操作ハンドル (`GeometricJoint` / `GeometricLink` / `GeometricRobotComponent`)。

このモジュールの役割:
    50 軸を超える複合ロボット (双腕＋台車＋複数ツール等) を「長さ 54 の 1 本の配列番号」だけで操作すると、
    どの番号がどのアームの関節か人間が追えなくなる。
    そこで親 `GeometricRobot` の内部状態 (`_q`, `_world`, `scene`) をコピーせず直接参照する「軽量な窓 (View ハンドル)」として
    以下の 3 クラスを提供する:
        - `GeometricJoint`          : 関節 1 個の読み書き・リミット取得 (`robot.joints["joint1"]`)
        - `GeometricLink`           : リンク 1 個のワールド姿勢取得 (`robot.links["tool0"]`)
        - `GeometricRobotComponent` : アーム 1 本やグリッパ 1 個など、部位単位の関節操作・Variant 切替・干渉判定
                                      (`arm = robot.get_component("left_arm")`)

    複数の `GeometricRobotComponent` を連続して動かすときは、`with robot.batch_update():` で囲むことで、
    部位ごとの関節書き込みを最後に 1 回だけの順運動学計算＋ステージ書き込みへ集約できる。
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
        """この関節の値を更新する (mimic 従動軸に書いた値は `resolve_mimic` により主軸からの連動値で上書きされる)。"""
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
        # `robot.model.links` および `robot._world` 配列内での行インデックス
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
    """複合ロボット内の 1 部位 (例: 左アーム・右グリッパ、USD の `IsaacRobotAPI` 単位) を操作する部分ビュー。

    内部データの持ち方:
        自身の関節値配列は持たず、親 `GeometricRobot` の全体 DOF 番号への対応配列 `own_dof_indices` だけを
        `robot.structure_version` と紐づけて `self._cache` に保持する。
        これにより、部位側から関節を動かしても親ロボット全体から動かしても常に同じ `_q` が更新される。
    """

    def __init__(self, robot: "GeometricRobot", name: str) -> None:
        self._robot = robot
        self.name = name
        # `(キャッシュ時の structure_version, 所属リンク名リスト, 親ロボット全体での DOF 番号配列)`
        self._cache: tuple[int, list[str], np.ndarray] | None = None

    def _resolve(self) -> tuple[list[str], np.ndarray]:
        """この構成要素に属する `(リンク名リスト, 親ロボット上の全体 DOF 番号配列)` を返す。

        VariantSet 切替で親ロボットが再構築されていた場合は `structure_version` の不一致を検知して再計算する。
        """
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
            # 「子リンクがこの構成要素に属している可動関節」を、この構成要素の担当 DOF と定義する
            dofs = np.array([d for d, j in enumerate(model.dof_joints) if j.child_link in members], dtype=int)
            self._cache = (version, links, dofs)
        return self._cache[1], self._cache[2]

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
        """親ロボット全体の DOF 配列における、この構成要素の DOF インデックス配列 (`shape: (num_component_dofs,)`)。"""
        return self._resolve()[1].copy()

    @property
    def num_dofs(self) -> int:
        """この構成要素が持つ可動関節軸数 (mimic 従動軸を含む)。"""
        return len(self._resolve()[1])

    @property
    def dof_names(self) -> list[str]:
        """この構成要素に属する可動関節名一覧。"""
        names = self._robot.dof_names
        return [names[d] for d in self._resolve()[1]]

    @property
    def independent_dof_indices(self) -> np.ndarray:
        """この構成要素内のローカル DOF 番号 (`0..self.num_dofs-1`) のうち、mimic 従動軸を除いた独立軸の番号配列。"""
        own = self._resolve()[1]
        indep_set = set(self._robot.independent_dof_indices.tolist())
        return np.array([i for i, d in enumerate(own) if int(d) in indep_set], dtype=int)

    @property
    def independent_dof_names(self) -> list[str]:
        """この構成要素内の独立可動軸 (mimic 従動軸を除く) の名前一覧。"""
        names = self.dof_names
        return [names[i] for i in self.independent_dof_indices]

    @property
    def link_paths(self) -> list[str | None]:
        """この構成要素に属する各リンクの USD prim パス一覧。"""
        return [self._robot.link_path_map.get(n) for n in self._resolve()[0]]

    def _map(self, dof_indices, dof_names=None) -> np.ndarray:
        """構成要素内のローカル番号 (`0..self.num_dofs-1`) または軸名を、親ロボット全体の DOF 番号配列へ変換する。"""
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
        """この構成要素に属する関節の値を更新する (配列・辞書・`dof_names` 指定に対応)。"""
        # 1. 辞書入力 `{軸名: 値}` の場合は構成要素内の軸名だけを解決して親ロボットへ委譲する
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
        # 2. `dof_names` 指定の場合は構成要素内の名前リストと照合して親ロボットの全体 DOF 番号へ変換する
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
        # 3. 数値配列 + ローカル `dof_indices` (または全軸 `None`) の最速経路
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

    def get_dof_positions(
        self,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
    ) -> np.ndarray:
        """この構成要素に属する関節の現在値配列を返す。"""
        return self._robot.get_dof_positions(dof_indices=self._map(dof_indices, dof_names), unit=unit)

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
        """この構成要素に属する関節の `(下限配列, 上限配列)` を返す。"""
        return self._robot.get_dof_limits(dof_indices=self._map(dof_indices, dof_names), unit=unit)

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
        """この構成要素の prim 範囲内にある `VariantSet` を切り替える (双腕で同じ VariantSet 名を持つ場合に `prim=` を省略できる)。"""
        self._robot.set_variants({(prim, variant_set): variant}, _patterns=None if prim is not None else self._patterns())

    def get_variants(self) -> dict[str, dict[str, str]]:
        """この構成要素の prim 範囲内にある `VariantSet` の現在選択値を返す。"""
        patterns = self._patterns()
        return {p: v for p, v in self._robot.get_variants().items() if any(prim_matches(p, pat) for pat in patterns)}

    @property
    def link_set(self) -> GeometricLinkSet:
        """この構成要素に属するリンク集合を表す `GeometricLinkSet` (`scene.check_between(arm_l.link_set, arm_r.link_set)` 等に使う)。"""
        return GeometricLinkSet(self._robot, self._resolve()[0], self.name)

    def check_collisions(
        self,
        scope: CollisionScope | None = None,
        *,
        clearance: float = 0.0,
        extra_filter: PairFilter | None = None,
        ignore_prim_paths: Sequence[str] = (),
    ) -> list[GeometricCollisionPair]:
        """この構成要素に対する Newton 0 フレーム干渉判定を行う (`scope="within"` はこの構成要素内リンク同士の自己干渉)。"""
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
