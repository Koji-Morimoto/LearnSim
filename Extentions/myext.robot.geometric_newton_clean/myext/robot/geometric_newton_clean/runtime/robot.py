"""GeometricRobot: Newton 1.6.1 専用・パイプライン分離版の単体幾何ロボットクラス。

旧版の 5 つの実行・書込・干渉フラグ (`collision_backend`, `execution_mode`, `fk_backend`,
`use_gpu_fabric_writer`, `write_target`) を 1 つの `pipeline` 引数 (`"cpu_fabric"` | `"gpu_fabric"` | `"usd_only"`)
へ統合し、周辺責務を次の専用モジュールへ分離している:
    - 順運動学 + ステージ書き込み + 再送同期 : `execution_pipeline.py` (`SingleExecutionPipeline`)
    - DOF 入力正規化 + 単位換算 + リミット   : `dof_input_normalizer.py`
    - USD 構造監視 + VariantSet 切り替え     : `usd_structure_watcher.py` (`UsdStructureWatcher`)
    - カスタムコライダー Sublayer 挿抜       : `collider_sublayer_manager.py` (`ColliderSublayerManager`)
    - 関節・リンク・構成要素ハンドル         : `robot_part_handles.py`
"""

from __future__ import annotations

from contextlib import contextmanager
import dataclasses
import json
import os
import time
from typing import Any, Callable, Iterator, Literal, Mapping, Sequence

import numpy as np
from pxr import Sdf, Usd, UsdGeom

from ..collision.newton_scene import GeometricScene
from ..collision.types import CollisionScope, GeometricCollisionPair, GeometricLinkSet, PairFilter, find_colliders
from ..model import (
    AngleUnit,
    DHParameters,
    GeometricCollisionFilter,
    GeometricCommandConverter,
    GeometricRobotModel,
    IKSolver,
    IKSolverConfig,
    IKSolverName,
    KinematicChain,
    MDHParameters,
    ScrewParameters,
    UrdfSource,
    create_ik_solver,
)
from ..model import transforms as tf
from ..usd.layer import GeometricLayer, GeometricLayerOptions, LayerTarget, _setting, profile_zone
from ..usd.reader import UsdArticulationSource, UsdRobotInfo, _np, read_articulation, split_scale
from ..usd.writer import GeometricUsdWriter, LocalPoseSolver
from .collider_sublayer_manager import ColliderSublayerManager
from .dof_input_normalizer import (
    GeometricDofBinder,
    GeometricLimitViolation,
    LimitPolicy,
    apply_dof_limits,
    as_indices,
    collect_limit_violations,
    compute_unit_scale,
    log_warn,
    normalize_dof_positions_input,
    resolve_dof_selector,
    validate_angle_unit,
    validate_limit_policy,
)
from .execution_pipeline import PipelineKind, SingleExecutionPipeline, create_single_pipeline
from .robot_part_handles import (
    GeometricJoint,
    GeometricLink,
    GeometricRobotComponent,
    GeometricStructureChangedError,
)
from .usd_structure_watcher import StructureListener, UsdStructureWatcher, compute_structure_signature

__all__ = ["GeometricRobot"]

_AUTO_FILTER_REASONS = ("adjacent", "mount", "usd_filtered_pairs")


class GeometricRobot:
    """物理ソルバーや Joint Drive を使わず、関節角度からリンク姿勢を計算して動かす単体ロボット (Newton 0F 干渉専用)。"""

    def __init__(
        self,
        stage: Usd.Stage,
        model: GeometricRobotModel,
        link_prim_paths: dict[str, str],
        *,
        info: UsdRobotInfo | None = None,
        source: UsdArticulationSource | None = None,
        layer: GeometricLayer | None = None,
        layer_options: GeometricLayerOptions | None = None,
        pipeline: PipelineKind | SingleExecutionPipeline | None = None,
        scene: GeometricScene | None = None,
        newton_device: str | None = None,
        convex_meshes: bool | None = None,
        limit_policy: LimitPolicy | None = None,
        angle_unit: AngleUnit | None = None,
        apply_layer: bool = True,
        _view_managed: bool = False,
        _precomputed_base: np.ndarray | None = None,
        _precomputed_signature: tuple | None = None,
        _skip_layer_register: bool = False,
    ) -> None:
        self._stage = stage
        self._source = source
        self._limit_policy: LimitPolicy = validate_limit_policy(
            limit_policy if limit_policy is not None else _setting("limit_policy", "clip")
        )
        self._angle_unit: AngleUnit = validate_angle_unit(
            angle_unit if angle_unit is not None else _setting("angle_unit", "rad")
        )
        raw_pipe = pipeline if pipeline is not None else _setting("pipeline", "cpu_fabric")
        self._pipeline: SingleExecutionPipeline = create_single_pipeline(raw_pipe)
        self._newton_device: str = newton_device if newton_device is not None else _setting("newton_device", "auto")
        self._convex_meshes: bool = (
            bool(convex_meshes)
            if convex_meshes is not None
            else (bool(scene.convex_meshes) if scene is not None else bool(_setting("convex_meshes", True)))
        )

        self._scene: GeometricScene | None = scene
        self._owns_scene: bool = False
        self._last_collision_pairs: list[GeometricCollisionPair] | None = None
        self._batch_depth: int = 0
        self._batch_dirty: bool = False
        self._closed: bool = False
        self._structure_version: int = 0
        self._collider_version: int = 0
        self._view_managed: bool = bool(_view_managed)
        self._solver_cache: LocalPoseSolver | None = None
        self._flush_delegate: Callable[[], bool] | None = None
        self._world_sync_delegate: Callable[[], None] | None = None
        self._world_dirty: bool = False
        self._update_subscription = None

        self._converters: dict[str, tuple[GeometricCommandConverter, dict[tuple[str, str], str] | None]] = {}
        self._active_converters: list[tuple[str, GeometricCommandConverter, np.ndarray, np.ndarray]] | None = None
        self.last_rebuild_timings: dict[str, float] | None = None
        self._filter = GeometricCollisionFilter()

        self._setup_structure(model, link_prim_paths, info, keep=None, precomputed_base=_precomputed_base)

        if self._scene is not None:
            self._scene.add_robot(self)

        self._layer = layer if layer is not None else GeometricLayer(stage, layer_options)
        self._usd_writer = GeometricUsdWriter(self._layer, self._prim_paths)
        self._collider_sublayers = ColliderSublayerManager(stage, self._layer, self.reload_colliders)
        self._layer_token = -1 if _skip_layer_register else self._layer.register(**self._entry_kwargs())
        if not self._view_managed:
            self._layer.add_listener(self._on_layer_changed)

        self._watcher = UsdStructureWatcher(
            stage,
            source,
            get_root_paths=lambda: self.root_prim_paths,
            get_prim_paths=lambda: self._prim_paths,
            on_collider_dirty=self._invalidate_colliders,
            precomputed_signature=_precomputed_signature,
            enable_notice=not self._view_managed,
        )

        if not self._view_managed:
            if source is not None:
                self._subscribe_update()
            if self._layer.is_applied():
                self._on_layer_changed(True)
            elif apply_layer:
                self._layer.apply()

    # ==========================================================================
    # 内部構造初期化と View 管理昇格
    # ==========================================================================

    @property
    def _solver(self) -> LocalPoseSolver:
        if self._solver_cache is None:
            self._solver_cache = LocalPoseSolver(self._stage, self._prim_paths)
        return self._solver_cache

    @_solver.setter
    def _solver(self, value: LocalPoseSolver | None) -> None:
        self._solver_cache = value

    def _promote_to_standalone(self) -> None:
        """`GeometricRobotView` 管理下から外れて単体ロボットとして継続動作する際、個別リスナーを有効化する。"""
        if not self._view_managed or self._closed:
            return
        self._view_managed = False
        self._layer.add_listener(self._on_layer_changed)
        self._watcher.enable_notice()
        if self._source is not None or self._layer.is_applied():
            self._subscribe_update()

    def _setup_structure(
        self,
        model: GeometricRobotModel,
        link_prim_paths: dict[str, str],
        info: UsdRobotInfo | None,
        keep: tuple[dict[str, float], dict[str, float]] | None,
        precomputed_base: np.ndarray | None = None,
    ) -> None:
        self._model = model
        self._info = info
        self._link_path_map = {name: path for name, path in link_prim_paths.items() if path}
        unknown = [n for n in self._link_path_map if n not in model.link_names]
        if unknown:
            raise ValueError(f"link_prim_paths にモデルに無いリンク名がある: {unknown}")
        names = model.link_names
        self._prim_link_indices = np.array([i for i, n in enumerate(names) if n in self._link_path_map], dtype=int)
        self._prim_paths = [self._link_path_map[names[i]] for i in self._prim_link_indices]
        self._solver_cache = None if (self._view_managed and keep is None) else LocalPoseSolver(self._stage, self._prim_paths)

        parent_of = {j.child_link: j.parent_link for j in model.joints}
        self._parent_link_index = np.array([model.get_link_index(parent_of.get(n, n)) for n in names], dtype=int)
        self._is_root_link = np.array([n not in parent_of for n in names], dtype=bool)

        self._lower = model.dof_lower_limits
        self._upper = model.dof_upper_limits
        self._revolute = np.array([t == "revolute" for t in model.dof_types], dtype=bool)
        dof_names = model.dof_names
        zero = np.clip(np.zeros(model.num_dofs), self._lower, self._upper)
        if keep is None:
            self._q = model.resolve_mimic(zero)
            self._default_q = self._q.copy()
            root = model.root_link or ""
            if precomputed_base is not None:
                self._base = precomputed_base.copy()
            elif root in self._link_path_map:
                cache = UsdGeom.XformCache(Usd.TimeCode.Default())
                self._base = split_scale(
                    _np(cache.GetLocalToWorldTransform(self._stage.GetPrimAtPath(self._link_path_map[root])))
                )[0]
            else:
                self._base = np.eye(4)
            self._default_base = self._base.copy()
        else:
            old_q, old_default = keep
            dof_keys = [j.prim_path or j.name for j in model.dof_joints]
            self._q = model.resolve_mimic(
                np.clip(np.array([old_q.get(k, z) for k, z in zip(dof_keys, zero)]), self._lower, self._upper)
            )
            self._default_q = model.resolve_mimic(np.array([old_default.get(k, z) for k, z in zip(dof_keys, zero)]))
        self._last_requested_q: np.ndarray = self._q.copy()
        self._world = self._base @ model.forward_kinematics(self._q, resolve_mimic=False)
        self._world_dirty = False

        for reason in _AUTO_FILTER_REASONS:
            self._filter.remove_by_reason(reason)
        for parent, child, joint_name in model.adjacent_link_pairs():
            self._filter.add_pair(parent, child, reason="mount" if joint_name.endswith("/mount") else "adjacent")
        if info is not None:
            for a, b in info.colliding_adjacent_pairs:
                self._filter.remove_pair(a, b)
            for a, b in info.filtered_pairs:
                self._filter.add_pair(a, b, reason="usd_filtered_pairs")

        self._colliders: dict[str, list[str]] | None = None
        self._collider_version += 1
        self._dof_name_to_idx: dict[str, int] = {name: i for i, name in enumerate(dof_names)}
        self._independent_dof_indices: np.ndarray = model.independent_dof_indices
        self._independent_dof_names: list[str] = [dof_names[i] for i in self._independent_dof_indices]
        self._components: dict[str, GeometricRobotComponent] = {
            comp_name: GeometricRobotComponent(self, comp_name) for comp_name in model.components
        }
        self._active_converters = None
        self.joints = {spec.name: GeometricJoint(self, spec) for spec in model.joints}
        self.links = {spec.name: GeometricLink(self, spec, i) for i, spec in enumerate(model.links)}

    def _entry_kwargs(self) -> dict[str, Any]:
        info = self._info
        adjacent = [
            (self._link_path_map[a], self._link_path_map[b])
            for a, b, _ in self._model.adjacent_link_pairs()
            if a in self._link_path_map and b in self._link_path_map
        ]
        return {
            "link_prim_paths": list(self._prim_paths),
            "articulation_root_paths": list(info.articulation_root_paths) if info is not None else [],
            "joint_prim_paths": list(info.joint_prim_paths) if info is not None else [],
            "adjacent_link_paths": adjacent,
        }

    # ==========================================================================
    # ファクトリメソッド
    # ==========================================================================

    @classmethod
    def from_articulation(
        cls,
        stage: Usd.Stage,
        source: UsdArticulationSource | str,
        *,
        auto_components: bool | None = None,
        merge_variant_components: bool | None = None,
        **kwargs,
    ) -> "GeometricRobot":
        auto_flag = bool(_setting("auto_components", True)) if auto_components is None else bool(auto_components)
        merge_flag = (
            bool(_setting("merge_variant_components", False))
            if merge_variant_components is None
            else bool(merge_variant_components)
        )
        if isinstance(source, str):
            source = UsdArticulationSource(
                source, auto_components=auto_flag, merge_variant_components=merge_flag
            )
        else:
            changes: dict[str, Any] = {}
            if auto_components is not None and source.auto_components != auto_flag:
                changes["auto_components"] = auto_flag
            if merge_variant_components is not None and source.merge_variant_components != merge_flag:
                changes["merge_variant_components"] = merge_flag
            if changes:
                source = dataclasses.replace(source, **changes)
        model, info = read_articulation(stage, source)
        for message in info.warnings:
            log_warn(message)
        return cls(stage, model, info.link_prim_paths, info=info, source=source, **kwargs)

    @classmethod
    def from_model(
        cls,
        stage: Usd.Stage,
        model: GeometricRobotModel,
        prim_path: str,
        *,
        style=None,
        base_transform: np.ndarray | None = None,
        **kwargs,
    ) -> "GeometricRobot":
        from ..usd.builder import build_robot_prims

        link_paths = build_robot_prims(stage, model, prim_path, style=style, base_transform=base_transform)
        return cls(stage, model, link_paths, **kwargs)

    @classmethod
    def from_dh(cls, stage: Usd.Stage, params: DHParameters, prim_path: str, **kwargs) -> "GeometricRobot":
        return cls.from_model(stage, params.to_model(), prim_path, **kwargs)

    @classmethod
    def from_mdh(cls, stage: Usd.Stage, params: MDHParameters, prim_path: str, **kwargs) -> "GeometricRobot":
        return cls.from_model(stage, params.to_model(), prim_path, **kwargs)

    @classmethod
    def from_screw(cls, stage: Usd.Stage, params: ScrewParameters, prim_path: str, **kwargs) -> "GeometricRobot":
        return cls.from_model(stage, params.to_model(), prim_path, **kwargs)

    @classmethod
    def from_urdf(cls, stage: Usd.Stage, source: UrdfSource | str, prim_path: str, **kwargs) -> "GeometricRobot":
        source = UrdfSource(source) if isinstance(source, str) else source
        return cls.from_model(stage, source.to_model(), prim_path, **kwargs)

    # ==========================================================================
    # パイプライン参照・実行時のパイプライン差し替え
    # ==========================================================================

    @property
    def pipeline(self) -> PipelineKind:
        """現在適用されている実行パイプライン識別子 (`"cpu_fabric"` / `"gpu_fabric"` / `"usd_only"`)。"""
        return self._pipeline.kind

    @property
    def pipeline_instance(self) -> SingleExecutionPipeline:
        """現在適用されている `SingleExecutionPipeline` インスタンス。"""
        return self._pipeline

    def set_pipeline(self, pipeline: PipelineKind | SingleExecutionPipeline) -> None:
        """作成後に実行パイプラインを丸ごと差し替え、現在の姿勢を新パイプラインへ即座に同期する。"""
        self._ensure_current()
        self._ensure_world()
        new_pipe = create_single_pipeline(pipeline)
        self._pipeline.close()
        self._pipeline = new_pipe
        if self._layer.is_applied():
            self._subscribe_update()
            self._pipeline.on_layer_changed(self, True)

    # ==========================================================================
    # モデル属性・インデックス照会
    # ==========================================================================

    @property
    def name(self) -> str:
        return self.model.name

    @property
    def stage(self) -> Usd.Stage:
        return self._stage

    @property
    def model(self) -> GeometricRobotModel:
        self._ensure_current()
        return self._model

    @property
    def layer(self) -> GeometricLayer:
        return self._layer

    @property
    def info(self) -> UsdRobotInfo | None:
        self._ensure_current()
        return self._info

    @property
    def structure_version(self) -> int:
        self._ensure_current()
        return self._structure_version

    @property
    def prim_link_indices(self) -> np.ndarray:
        """USD prim を持つリンクの `model.links` 上インデックス配列。"""
        return self._prim_link_indices

    @property
    def pending_render_sync_frames(self) -> int:
        return self._pipeline.pending_render_sync_frames

    @property
    def is_render_ready(self) -> bool:
        return (not self._watcher.maybe_changed) and (self._pipeline.pending_render_sync_frames == 0)

    @property
    def num_dofs(self) -> int:
        return self.model.num_dofs

    @property
    def dof_names(self) -> list[str]:
        return self.model.dof_names

    @property
    def dof_paths(self) -> list[str | None]:
        return [j.prim_path for j in self.model.dof_joints]

    @property
    def dof_types(self) -> list[str]:
        return list(self.model.dof_types)

    @property
    def independent_dof_indices(self) -> np.ndarray:
        self._ensure_current()
        return self._independent_dof_indices.copy()

    @property
    def independent_dof_names(self) -> list[str]:
        self._ensure_current()
        return list(self._independent_dof_names)

    @property
    def num_joints(self) -> int:
        return self.model.num_joints

    @property
    def joint_names(self) -> list[str]:
        return self.model.joint_names

    @property
    def joint_paths(self) -> list[str | None]:
        return [j.prim_path for j in self.model.joints]

    @property
    def joint_types(self) -> list[str]:
        return list(self.model.joint_types)

    @property
    def num_links(self) -> int:
        return self.model.num_links

    @property
    def link_names(self) -> list[str]:
        return self.model.link_names

    @property
    def link_paths(self) -> list[str | None]:
        return [self._link_path_map.get(n) for n in self.model.link_names]

    @property
    def link_path_map(self) -> dict[str, str]:
        self._ensure_current()
        return self._link_path_map

    def get_dof_indices(self, names: str | Sequence[str]) -> np.ndarray:
        seq = [names] if isinstance(names, str) else list(names)
        model = self.model
        return np.array([model.get_dof_index(n) for n in seq], dtype=int)

    def get_joint_indices(self, names: str | Sequence[str]) -> np.ndarray:
        seq = [names] if isinstance(names, str) else list(names)
        model = self.model
        return np.array([model.get_joint_index(n) for n in seq], dtype=int)

    def get_link_indices(self, names: str | Sequence[str]) -> np.ndarray:
        seq = [names] if isinstance(names, str) else list(names)
        model = self.model
        return np.array([model.get_link_index(n) for n in seq], dtype=int)

    # ==========================================================================
    # 関節値の読み書き・可動範囲・バッチ更新 (`dof_input_normalizer` 連携)
    # ==========================================================================

    @property
    def angle_unit(self) -> AngleUnit:
        return self._angle_unit

    @angle_unit.setter
    def angle_unit(self, value: AngleUnit) -> None:
        self._angle_unit = validate_angle_unit(value)

    def _unit_scale(self, idx: np.ndarray, unit: AngleUnit | None) -> np.ndarray | None:
        effective = self._angle_unit if unit is None else validate_angle_unit(unit)
        return compute_unit_scale(self._revolute, idx, effective)

    @contextmanager
    def batch_update(self) -> Iterator[None]:
        """複数の部位・関節更新をブロック終了時の 1 回の順運動学と書き込みへ集約する。"""
        self._batch_depth += 1
        try:
            yield
        finally:
            self._batch_depth -= 1
            if self._batch_depth == 0 and self._batch_dirty:
                self._batch_dirty = False
                self._q = self._model.resolve_mimic(self._q)
                self._pipeline.push(self)

    def bind_dofs(self, dof_names: Sequence[str], *, ignore_unknown: bool = True) -> GeometricDofBinder:
        self._ensure_current()
        return GeometricDofBinder(self, dof_names, ignore_unknown=ignore_unknown)

    @profile_zone("GeometricRobot.set_dof_positions")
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
        self._ensure_current()
        normalized = normalize_dof_positions_input(
            positions,
            dof_indices=dof_indices,
            dof_names=dof_names,
            num_dofs=self._model.num_dofs,
            name_to_idx=self._dof_name_to_idx,
            all_dof_names=self._model.dof_names,
            ignore_unknown=ignore_unknown,
            clip_length=clip_length,
        )
        if normalized is None:
            return
        idx, values = normalized
        scale = self._unit_scale(idx, unit)
        self._set_positions_rad(values if scale is None else values * scale, idx)

    def _set_positions_rad(self, values_rad: np.ndarray, idx: np.ndarray) -> None:
        self._q[idx] = apply_dof_limits(
            values_rad,
            idx,
            current_q=self._q,
            last_requested_q=self._last_requested_q,
            lower=self._lower,
            upper=self._upper,
            dof_names=self._model.dof_names,
            policy=self._limit_policy,
        )
        if self._batch_depth > 0:
            self._batch_dirty = True
            return
        self._q = self._model.resolve_mimic(self._q)
        if len(self._independent_dof_indices) < self._model.num_dofs:
            touched = set(int(i) for i in idx.tolist())
            for d, js in enumerate(self._model.dof_joints):
                if js.mimic is not None and d not in touched:
                    self._last_requested_q[d] = self._q[d]
        self._pipeline.push(self)

    def get_dof_positions(
        self,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
    ) -> np.ndarray:
        self._ensure_current()
        idx = resolve_dof_selector(
            dof_indices, dof_names, self._model.num_dofs, self._dof_name_to_idx, self._model.dof_names
        )
        scale = self._unit_scale(idx, unit)
        return self._q[idx].copy() if scale is None else self._q[idx] / scale

    def get_dof_positions_dict(
        self,
        *,
        dof_names: str | Sequence[str] | None = None,
        independent_only: bool = False,
        unit: AngleUnit | None = None,
    ) -> dict[str, float]:
        self._ensure_current()
        if dof_names is not None:
            idx = resolve_dof_selector(None, dof_names, self._model.num_dofs, self._dof_name_to_idx, self._model.dof_names)
            names = [self._model.dof_names[i] for i in idx]
        elif independent_only:
            idx = self._independent_dof_indices
            names = self._independent_dof_names
        else:
            idx = np.arange(self._model.num_dofs, dtype=int)
            names = self._model.dof_names
        vals = self.get_dof_positions(dof_indices=idx, unit=unit)
        return dict(zip(names, vals.tolist()))

    def set_dof_position_targets(self, positions, **kwargs) -> None:
        self.set_dof_positions(positions, **kwargs)

    def get_dof_position_targets(self, **kwargs) -> np.ndarray:
        return self.get_dof_positions(**kwargs)

    def get_dof_limits(
        self,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        self._ensure_current()
        idx = resolve_dof_selector(
            dof_indices, dof_names, self._model.num_dofs, self._dof_name_to_idx, self._model.dof_names
        )
        scale = self._unit_scale(idx, unit)
        if scale is None:
            return self._lower[idx].copy(), self._upper[idx].copy()
        return self._lower[idx] / scale, self._upper[idx] / scale

    def set_dof_limits(
        self,
        lower=None,
        upper=None,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
    ) -> None:
        self._ensure_current()
        idx = resolve_dof_selector(
            dof_indices, dof_names, self._model.num_dofs, self._dof_name_to_idx, self._model.dof_names
        )
        scale = self._unit_scale(idx, unit)
        factor = 1.0 if scale is None else scale
        if lower is not None:
            self._lower[idx] = np.asarray(lower, dtype=float).reshape(-1) * factor
        if upper is not None:
            self._upper[idx] = np.asarray(upper, dtype=float).reshape(-1) * factor

    @property
    def limit_policy(self) -> LimitPolicy:
        return self._limit_policy

    @limit_policy.setter
    def limit_policy(self, value: LimitPolicy) -> None:
        self._limit_policy = validate_limit_policy(value)

    def get_limit_violations(
        self,
        *,
        atol: float = 1e-6,
        include_at_limit: bool = True,
        unit: AngleUnit | None = None,
    ) -> list[GeometricLimitViolation]:
        self._ensure_current()
        n = self._model.num_dofs
        scale = self._unit_scale(np.arange(n, dtype=int), unit) if n > 0 else None
        return collect_limit_violations(
            self._model.dof_joints,
            current_q=self._q,
            last_requested_q=self._last_requested_q,
            lower=self._lower,
            upper=self._upper,
            link_path_map=self._link_path_map,
            scale=scale,
            atol=atol,
            include_at_limit=include_at_limit,
        )

    def get_limit_violation_links(
        self,
        *,
        atol: float = 1e-6,
        include_at_limit: bool = True,
    ) -> dict[str, Literal["lower", "upper"]]:
        return {v.child_link: v.side for v in self.get_limit_violations(atol=atol, include_at_limit=include_at_limit)}

    def is_at_limit(self, *, atol: float = 1e-6, include_at_limit: bool = True) -> bool:
        return bool(self.get_limit_violations(atol=atol, include_at_limit=include_at_limit))

    def describe_dict(self) -> dict[str, Any]:
        self._ensure_current()
        model = self._model
        unit_label = self._angle_unit
        lo, hi = self.get_dof_limits()
        pos = self.get_dof_positions()

        def _json_num(val: float) -> float | None:
            f = float(val)
            return f if np.isfinite(f) else None

        return {
            "name": model.name,
            "summary": {
                "num_links": model.num_links,
                "num_joints": model.num_joints,
                "num_dofs": model.num_dofs,
                "num_independent_dofs": len(self._independent_dof_indices),
            },
            "config": {
                "pipeline": self._pipeline.kind,
                "collision_mode": self._layer.options.collision_mode,
                "convex_meshes": self._convex_meshes,
                "angle_unit": unit_label,
                "limit_policy": self._limit_policy,
                "merge_variant_components": (
                    bool(self._source.merge_variant_components) if self._source is not None else False
                ),
            },
            "components": {
                c: {
                    "num_dofs": self._components[c].num_dofs,
                    "num_links": len(lks),
                    "dof_names": self._components[c].dof_names,
                    "independent_dof_names": self._components[c].independent_dof_names,
                }
                for c, lks in model.components.items()
            },
            "dofs": [
                {
                    "index": d,
                    "name": js.name,
                    "type": js.joint_type,
                    "unit": unit_label if js.joint_type == "revolute" else "m",
                    "position": _json_num(pos[d]),
                    "lower_limit": _json_num(lo[d]),
                    "upper_limit": _json_num(hi[d]),
                    "parent_link": js.parent_link,
                    "child_link": js.child_link,
                    "component": model.component_of_link(js.child_link),
                    "prim_path": js.prim_path,
                    "mimic": (
                        {
                            "reference_joint": js.mimic.reference_joint,
                            "multiplier": float(js.mimic.multiplier),
                            "offset": float(js.mimic.offset),
                        }
                        if js.mimic is not None
                        else None
                    ),
                }
                for d, js in enumerate(model.dof_joints)
            ],
            "variant_sets": self.get_variants() if self._source is not None else {},
        }

    def describe(self, *, indent: int = 2) -> str:
        return json.dumps(self.describe_dict(), ensure_ascii=False, indent=indent, allow_nan=False)

    # ==========================================================================
    # 根リンク・各リンクの姿勢・ヤコビアン・既定状態・逆運動学
    # ==========================================================================

    def get_world_poses(self) -> tuple[np.ndarray, np.ndarray]:
        self._ensure_current()
        return self._base[:3, 3].copy(), tf.matrix_to_quat(self._base[:3, :3])

    def set_world_poses(self, positions=None, orientations=None) -> None:
        self._ensure_current()
        if positions is not None:
            self._base[:3, 3] = np.asarray(positions, dtype=float).reshape(3)
        if orientations is not None:
            self._base[:3, :3] = tf.quat_to_matrix(np.asarray(orientations, dtype=float).reshape(4))
        if self._batch_depth > 0:
            self._batch_dirty = True
            return
        self._pipeline.push(self)

    def _root_parent_world(self) -> np.ndarray:
        path = self._link_path_map.get(self._model.root_link or "")
        if path is None:
            return np.eye(4)
        parent = self._stage.GetPrimAtPath(path).GetParent()
        if parent.IsPseudoRoot():
            return np.eye(4)
        return split_scale(_np(UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(parent)))[0]

    def get_local_poses(self) -> tuple[np.ndarray, np.ndarray]:
        self._ensure_current()
        local = tf.invert(self._root_parent_world()) @ self._base
        return local[:3, 3].copy(), tf.matrix_to_quat(local[:3, :3])

    def set_local_poses(self, translations=None, orientations=None) -> None:
        self._ensure_current()
        parent = self._root_parent_world()
        local = tf.invert(parent) @ self._base
        if translations is not None:
            local[:3, 3] = np.asarray(translations, dtype=float).reshape(3)
        if orientations is not None:
            local[:3, :3] = tf.quat_to_matrix(np.asarray(orientations, dtype=float).reshape(4))
        self._base = parent @ local
        if self._batch_depth > 0:
            self._batch_dirty = True
            return
        self._pipeline.push(self)

    def _ensure_world(self) -> None:
        if not self._world_dirty:
            return
        if self._world_sync_delegate is not None:
            self._world_sync_delegate()
            return
        self._pipeline.ensure_world(self)

    def get_link_world_matrices(self) -> np.ndarray:
        self._ensure_current()
        self._ensure_world()
        return self._world.copy()

    def get_link_world_poses(self, *, link_indices=None) -> tuple[np.ndarray, np.ndarray]:
        self._ensure_current()
        self._ensure_world()
        world = self._world[as_indices(link_indices, self._model.num_links)]
        return world[:, :3, 3].copy(), tf.matrix_to_quat(world[:, :3, :3])

    def get_link_local_poses(self, *, link_indices=None) -> tuple[np.ndarray, np.ndarray]:
        self._ensure_current()
        self._ensure_world()
        idx = as_indices(link_indices, self._model.num_links)
        parent = self._world[self._parent_link_index[idx]]
        parent[self._is_root_link[idx]] = np.eye(4)
        local = tf.invert(parent) @ self._world[idx]
        return local[:, :3, 3], tf.matrix_to_quat(local[:, :3, :3])

    def get_jacobian_matrices(self) -> np.ndarray:
        self._ensure_current()
        jac = self._model.jacobian(self._q)
        rot = self._base[:3, :3]
        out = np.empty_like(jac)
        out[:, :3, :] = np.einsum("ij,ljd->lid", rot, jac[:, :3, :])
        out[:, 3:, :] = np.einsum("ij,ljd->lid", rot, jac[:, 3:, :])
        return out

    def set_default_state(
        self, positions=None, orientations=None, dof_positions=None, *, unit: AngleUnit | None = None
    ) -> None:
        self._ensure_current()
        if positions is not None:
            self._default_base[:3, 3] = np.asarray(positions, dtype=float).reshape(3)
        if orientations is not None:
            self._default_base[:3, :3] = tf.quat_to_matrix(np.asarray(orientations, dtype=float).reshape(4))
        if dof_positions is not None:
            values = np.asarray(dof_positions, dtype=float).reshape(self._model.num_dofs)
            scale = self._unit_scale(np.arange(self._model.num_dofs), unit)
            self._default_q = self._model.resolve_mimic(values if scale is None else values * scale)

    def get_default_state(self, *, unit: AngleUnit | None = None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        self._ensure_current()
        scale = self._unit_scale(np.arange(self._model.num_dofs), unit)
        q = self._default_q.copy() if scale is None else self._default_q / scale
        return self._default_base[:3, 3].copy(), tf.matrix_to_quat(self._default_base[:3, :3]), q

    def reset_to_default_state(self) -> None:
        self._ensure_current()
        self._base = self._default_base.copy()
        self._q = self._default_q.copy()
        self._last_requested_q = self._q.copy()
        self._pipeline.push(self)

    def get_kinematic_chain(
        self, base_link: str, tip_link: str, tip_offset: np.ndarray | None = None
    ) -> KinematicChain:
        chain = self.model.get_kinematic_chain(base_link, tip_link, tip_offset)
        return dataclasses.replace(chain, source=(id(self), self._structure_version))

    def create_ik_solver(
        self,
        name: IKSolverName | str,
        base_link: str,
        tip_link: str,
        config: IKSolverConfig | None = None,
        *,
        tip_offset: np.ndarray | None = None,
    ) -> IKSolver:
        return create_ik_solver(name, self.get_kinematic_chain(base_link, tip_link, tip_offset), config)

    def world_to_link_frame(self, link: str, position, orientation=None) -> tuple[np.ndarray, np.ndarray | None]:
        self._ensure_world()
        inv = tf.invert(self._world[self.model.get_link_index(link)])
        pos = inv[:3, :3] @ np.asarray(position, dtype=float).reshape(3) + inv[:3, 3]
        if orientation is None:
            return pos, None
        return pos, tf.matrix_to_quat(inv[:3, :3] @ tf.quat_to_matrix(np.asarray(orientation, dtype=float).reshape(4)))

    @profile_zone("GeometricRobot.solve_ik")
    def solve_ik(self, solver: IKSolver, target_position, target_orientation=None, *, apply: bool = True):
        self._ensure_current()
        src = solver.structure_source
        if src is not None and src != (id(self), self._structure_version):
            raise GeometricStructureChangedError(
                "この IK ソルバーの鎖はロボット再構築前のもの(DOF の並びが変わっている)。create_ik_solver で作り直す"
            )
        cached_idx = solver.dof_indices
        if cached_idx is not None:
            dof_idx = np.asarray(cached_idx, dtype=int)
        else:
            dof_idx = resolve_dof_selector(
                None, solver.dof_names, self._model.num_dofs, self._dof_name_to_idx, self._model.dof_names
            )
        if solver.base_link is not None:
            pos, ori = self.world_to_link_frame(solver.base_link, target_position, target_orientation)
        else:
            pos = np.asarray(target_position, dtype=float).reshape(3)
            ori = None if target_orientation is None else np.asarray(target_orientation, dtype=float)
        result = solver.solve(pos, ori, seed=self._q[dof_idx])
        if apply and result.success:
            self._set_positions_rad(np.asarray(result.dof_positions, dtype=float), dof_idx)
        return result

    # ==========================================================================
    # VariantSet 切替と USD 構造変化追従 (`UsdStructureWatcher` 連携)
    # ==========================================================================

    @property
    def root_prim_paths(self) -> list[str]:
        return list(self._info.root_prim_paths) if self._info is not None else []

    def get_variants(self) -> dict[str, dict[str, str]]:
        return self._watcher.get_variants()

    def get_variant_choices(self) -> dict[str, dict[str, list[str]]]:
        return self._watcher.get_variant_choices()

    def set_variant(self, variant_set: str, variant: str, *, prim: str | None = None) -> None:
        self.set_variants({(prim, variant_set): variant})

    @profile_zone("GeometricRobot.set_variants")
    def set_variants(
        self, selections: Mapping[tuple[str | None, str], str], *, _patterns: Sequence[str] | None = None
    ) -> None:
        self._ensure_current()
        if self._watcher.apply_variant_selections(selections, patterns=_patterns):
            self._ensure_current(reason="set_variants")

    def add_structure_listener(self, callback: StructureListener) -> None:
        self._watcher.listeners.append(callback)

    def remove_structure_listener(self, callback: StructureListener) -> None:
        if callback in self._watcher.listeners:
            self._watcher.listeners.remove(callback)

    def _ensure_current(self, reason: str = "external") -> None:
        if not self._watcher.maybe_changed or self._source is None or self._closed:
            return
        self._watcher.maybe_changed = False
        signature = compute_structure_signature(self._stage, self.root_prim_paths)
        if signature != self._watcher.signature:
            self._rebuild(reason, signature)

    def rebuild(self) -> None:
        self._watcher.require_source("rebuild")
        self._rebuild("manual", compute_structure_signature(self._stage, self.root_prim_paths))

    @profile_zone("GeometricRobot._rebuild")
    def _rebuild(self, _reason: str, signature: tuple) -> None:
        if self._view_managed:
            self._promote_to_standalone()
        t0 = time.perf_counter()
        old_names = list(self._model.dof_names)
        old_keys = [j.prim_path or j.name for j in self._model.dof_joints]
        keep = (dict(zip(old_keys, self._q.tolist())), dict(zip(old_keys, self._default_q.tolist())))
        model, info = read_articulation(self._stage, self._source)  # type: ignore[arg-type]
        for message in info.warnings:
            log_warn(message)
        t1 = time.perf_counter()
        self._setup_structure(model, info.link_prim_paths, info, keep=keep)
        t2 = time.perf_counter()
        counts = self._layer.update_entry(self._layer_token, **self._entry_kwargs())
        t3 = time.perf_counter()
        self._usd_writer.close()
        self._usd_writer = GeometricUsdWriter(self._layer, self._prim_paths)
        self._watcher.signature = signature
        self._structure_version += 1
        if self._scene is not None:
            self._scene.mark_dirty()
        self._pipeline.on_rebuild(self)
        t4 = time.perf_counter()
        self.last_rebuild_timings = {
            "read_usd_ms": round((t1 - t0) * 1e3, 3),
            "setup_ms": round((t2 - t1) * 1e3, 3),
            "layer_ms": round((t3 - t2) * 1e3, 3),
            "write_ms": round((t4 - t3) * 1e3, 3),
            "total_ms": round((t4 - t0) * 1e3, 3),
            "layer_removed_prims": counts["removed"],
            "layer_added_prims": counts["added"],
        }
        new_names = list(model.dof_names)
        for callback in list(self._watcher.listeners):
            callback(old_names, new_names)

    # ==========================================================================
    # コマンド変換 (外部指令 <-> DOF 値)
    # ==========================================================================

    def set_command_converter(
        self,
        name: str,
        converter: GeometricCommandConverter,
        *,
        when: Mapping[tuple[str, str], str] | None = None,
    ) -> None:
        condition = None
        if when is not None:
            self._watcher.require_source("when=")
            condition = {
                (self._watcher.abs_prim_path(prim), variant_set): variant for (prim, variant_set), variant in when.items()
            }
        self._converters[name] = (converter, condition)
        self._active_converters = None

    def remove_command_converter(self, name: str) -> None:
        self._converters.pop(name, None)
        self._active_converters = None

    def active_command_converters(self) -> list[str]:
        return [name for name, *_ in self._active()]

    def _active(self) -> list[tuple[str, GeometricCommandConverter, np.ndarray, np.ndarray]]:
        self._ensure_current()
        if self._active_converters is None:
            variants = None
            active = []
            for name, (converter, condition) in self._converters.items():
                if condition:
                    if variants is None:
                        variants = self.get_variants()
                    if any(variants.get(prim, {}).get(vset) != v for (prim, vset), v in condition.items()):
                        continue
                missing = [d for d in converter.output_dofs if d not in self._model.dof_names]
                if missing:
                    raise KeyError(f"コマンド変換 {name!r} の出力の DOF がロボットに無い: {missing}")
                idx = np.array([self._model.get_dof_index(d) for d in converter.output_dofs], dtype=int)
                scale = (
                    np.where(self._revolute[idx], np.pi / 180.0, 1.0)
                    if converter.output_angle_unit == "deg"
                    else np.ones(len(idx))
                )
                active.append((name, converter, idx, scale))
            self._active_converters = active
        return self._active_converters

    def apply_command(self, command: Mapping[str, float], *, unit: AngleUnit | None = None) -> None:
        used: set[str] = set()
        idx_parts, value_parts = [], []
        for _name, converter, idx, scale in self._active():
            if all(k in command for k in converter.input_names):
                x = np.fromiter((command[k] for k in converter.input_names), dtype=float, count=len(converter.input_names))
                idx_parts.append(idx)
                value_parts.append(converter.to_dof_positions(x) * scale)
                used.update(converter.input_names)
        direct = [k for k in command if k not in used]
        if direct:
            unknown = [k for k in direct if k not in self._model.dof_names]
            if unknown:
                raise KeyError(f"コマンドの名前 {unknown} は、使われている変換の入力でも DOF 名でもない")
            idx = np.array([self._model.get_dof_index(k) for k in direct], dtype=int)
            values = np.fromiter((command[k] for k in direct), dtype=float, count=len(direct))
            scale = self._unit_scale(idx, unit)
            idx_parts.append(idx)
            value_parts.append(values if scale is None else values * scale)
        if not idx_parts:
            return
        idx_all = np.concatenate(idx_parts)
        if len(np.unique(idx_all)) != len(idx_all):
            raise ValueError("同じ DOF に複数の変換(または変換と直接の値)から書こうとしている")
        self._set_positions_rad(np.concatenate(value_parts), idx_all)

    def read_command(self) -> dict[str, float]:
        out: dict[str, float] = {}
        for _name, converter, idx, scale in self._active():
            try:
                x = converter.from_dof_positions(self._q[idx] / scale)
            except NotImplementedError:
                continue
            out.update(zip(converter.input_names, np.asarray(x, dtype=float).reshape(-1).tolist()))
        return out

    # ==========================================================================
    # Newton 0フレーム干渉判定・クリアランス・カスタムコライダー Sublayer
    # ==========================================================================

    @property
    def convex_meshes(self) -> bool:
        return self._convex_meshes

    @convex_meshes.setter
    def convex_meshes(self, value: bool) -> None:
        flag = bool(value)
        if flag == self._convex_meshes:
            return
        self._convex_meshes = flag
        if self._scene is not None:
            self._scene.convex_meshes = flag

    @property
    def scene(self) -> GeometricScene:
        self._ensure_current()
        if self._scene is None:
            self._scene = GeometricScene(self._stage, device=self._newton_device, convex_meshes=self._convex_meshes)
            self._owns_scene = True
            self._scene.add_robot(self)
        return self._scene

    @property
    def collision_filter(self) -> GeometricCollisionFilter:
        self._ensure_current()
        return self._filter

    @property
    def collider_version(self) -> int:
        return self._collider_version

    @property
    def collider_paths(self) -> dict[str, list[str]]:
        self._ensure_current()
        if self._colliders is None:
            self._colliders = {
                name: find_colliders(self._stage, path, self._prim_paths) for name, path in self._link_path_map.items()
            }
        return self._colliders

    def _invalidate_colliders(self) -> None:
        self._colliders = None
        self._collider_version += 1
        if self._scene is not None:
            self._scene.mark_dirty()

    def refresh_colliders(self) -> None:
        self._invalidate_colliders()

    def reload_colliders(self) -> dict[str, list[str]]:
        self._invalidate_colliders()
        return self.collider_paths

    @property
    def collider_layers(self) -> list[str]:
        return self._collider_sublayers.layer_identifiers

    def attach_collider_layer(
        self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, *, target: LayerTarget = "session"
    ) -> str:
        return self._collider_sublayers.attach(layer_or_path, target=target)

    def set_collider_layer_enabled(
        self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, enabled: bool
    ) -> None:
        self._collider_sublayers.set_enabled(layer_or_path, enabled)

    def detach_collider_layer(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer | None = None) -> bool:
        return self._collider_sublayers.detach(layer_or_path)

    @property
    def link_set(self) -> GeometricLinkSet:
        return GeometricLinkSet(self, self.model.link_names, self.name)

    def _default_scope(self) -> CollisionScope:
        if self._info is not None and self._info.self_collision_enabled is False:
            return "environment"
        return "all"

    @profile_zone("GeometricRobot.check_collisions")
    def check_collisions(
        self,
        scope: CollisionScope | None = None,
        *,
        clearance: float = 0.0,
        extra_filter: PairFilter | None = None,
        ignore_prim_paths: Sequence[str] = (),
    ) -> list[GeometricCollisionPair]:
        """Newton 自前コリジョン空間を使い、USD フラッシュ不要・0 フレーム遅延で干渉ペア一覧を返す。"""
        self._ensure_current()
        resolved_scope: CollisionScope = self._default_scope() if scope is None else scope
        pairs = self.scene.check_collisions(
            self,
            link_set=self.link_set,
            scope=resolved_scope,
            clearance=clearance,
            extra_filter=extra_filter,
            ignore_prim_paths=ignore_prim_paths,
        )
        self._last_collision_pairs = pairs
        return pairs

    def is_in_collision(self, scope: CollisionScope | None = None, **kwargs) -> bool:
        return bool(self.check_collisions(scope, **kwargs))

    def touching_pairs(self, *, clearance: float = 0.0) -> list[GeometricCollisionPair]:
        self._ensure_current()
        return self.scene.touching_pairs(self.link_set, clearance=clearance)

    @profile_zone("GeometricRobot.compute_clearances")
    def compute_clearances(
        self,
        scope: CollisionScope | None = None,
        *,
        max_distance: float = 0.05,
        extra_filter: PairFilter | None = None,
        ignore_prim_paths: Sequence[str] = (),
    ) -> list[GeometricCollisionPair]:
        self._ensure_current()
        pairs = self.scene.compute_clearances(
            self,
            link_set=self.link_set,
            scope=scope,
            max_distance=max_distance,
            extra_filter=extra_filter,
            ignore_prim_paths=ignore_prim_paths,
        )
        self._last_collision_pairs = pairs
        return pairs

    def ignore_touching_pairs(
        self,
        reason: str | None = None,
        *,
        samples: int = 0,
        seed: int = 0,
        always_ratio: float = 1.0,
    ) -> list[tuple[str, str]]:
        """Newton メモリ内のみで現在姿勢またはランダム姿勢の接触リンク組を検査し、`collision_filter` へ除外登録する。"""
        self._ensure_current()
        if samples < 0:
            raise ValueError(f"samples は 0 以上: {samples}")
        if not (0.0 < always_ratio <= 1.0):
            raise ValueError(f"always_ratio は (0.0, 1.0] の範囲: {always_ratio}")

        tag = reason if reason is not None else ("touching_at_setup" if samples == 0 else "always_touching")
        if samples == 0:
            added: list[tuple[str, str]] = []
            for pair in self.scene.check_within(self.link_set):
                self._filter.add_pair(pair.link_a, pair.link_b, reason=tag)
                added.append((pair.link_a, pair.link_b))
            return added

        saved_q = self._q.copy()
        num_dofs = self._model.num_dofs
        rng = np.random.default_rng(seed)
        low = self._lower.copy()
        high = self._upper.copy()
        for i in range(num_dofs):
            if not np.isfinite(low[i]):
                low[i] = -np.pi if self._revolute[i] else -0.5
            if not np.isfinite(high[i]):
                high[i] = np.pi if self._revolute[i] else 0.5
            if high[i] < low[i]:
                low[i], high[i] = high[i], low[i]

        counts: dict[tuple[str, str], int] = {}
        scene = self.scene
        try:
            for _ in range(samples):
                q_sample = rng.uniform(low, high) if num_dofs > 0 else np.zeros(0, dtype=float)
                self._q = self._model.resolve_mimic(q_sample)
                seen_in_sample: set[tuple[str, str]] = set()
                for pair in scene.check_within(self.link_set):
                    assert pair.link_b is not None
                    key = (pair.link_a, pair.link_b) if pair.link_a <= pair.link_b else (pair.link_b, pair.link_a)
                    if key not in seen_in_sample:
                        seen_in_sample.add(key)
                        counts[key] = counts.get(key, 0) + 1
        finally:
            self._q = saved_q
            if self._scene is not None and self._scene._model is not None:
                self._scene.sync_robots()

        min_hits = int(np.ceil(always_ratio * samples - 1e-12))
        added = []
        for a, b in sorted(counts):
            if counts[(a, b)] >= min_hits:
                self._filter.add_pair(a, b, reason=tag)
                added.append((a, b))
        return added

    def draw_colliders(
        self,
        pairs: Sequence[GeometricCollisionPair] | None = None,
        *,
        include_environment: bool = True,
        clear: bool = True,
        sync_robots: bool = True,
        sync_env: bool = True,
    ) -> int:
        use_pairs = self._last_collision_pairs if pairs is None else pairs
        return self.scene.draw_colliders(
            use_pairs,
            robot=self,
            include_environment=include_environment,
            clear=clear,
            sync_robots=sync_robots,
            sync_env=sync_env,
        )

    def clear_collider_debug_draw(self) -> None:
        if self._scene is not None:
            self._scene.clear_debug_draw()
            return
        dd = GeometricScene._get_debug_draw_interface()
        if dd is not None:
            dd.clear_lines()
            dd.clear_points()

    # ==========================================================================
    # 構成要素 (GeometricRobotComponent)
    # ==========================================================================

    @property
    def component_names(self) -> list[str]:
        return list(self.model.components)

    @property
    def components(self) -> dict[str, GeometricRobotComponent]:
        self._ensure_current()
        return dict(self._components)

    def get_component(self, name: str) -> GeometricRobotComponent:
        self._ensure_current()
        comp = self._components.get(name)
        if comp is None:
            raise KeyError(f"構成要素 {name!r} は無い。ある名前: {list(self._components)}")
        return comp

    # ==========================================================================
    # USD フラッシュ・親姿勢再取得・フレーム更新・終了処理
    # ==========================================================================

    @profile_zone("GeometricRobot.flush_to_usd")
    def flush_to_usd(self) -> bool:
        self._ensure_current()
        if self._flush_delegate is not None:
            return self._flush_delegate()
        return self._pipeline.flush_to_usd(self)

    def refresh(self) -> None:
        self._ensure_current()
        if self._solver_cache is None:
            _ = self._solver
        else:
            self._solver_cache.refresh()
        self._pipeline.on_refresh(self)
        self._pipeline.push(self)

    def _on_layer_changed(self, applied: bool) -> None:
        if self._closed:
            return
        if applied:
            if self._solver_cache is None:
                _ = self._solver
            else:
                self._solver_cache.refresh()
            self._pipeline.on_refresh(self)
            self._subscribe_update()
        self._pipeline.on_layer_changed(self, applied)

    def _subscribe_update(self) -> None:
        if self._update_subscription is not None:
            return
        try:
            import omni.kit.app

            self._update_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
                self._on_update, name="myext.robot.geometric_newton_clean.update"
            )
        except ImportError:
            self._update_subscription = None
        except Exception as exc:
            self._update_subscription = None
            if "omni::kit::IApp" not in str(exc):
                log_warn(f"GeometricRobot の更新イベント購読に失敗した: {exc}")

    def _on_update(self, _event) -> None:
        if self._closed:
            return
        if self._prim_paths:
            try:
                valid = self._stage.GetPrimAtPath(self._prim_paths[0]).IsValid()
            except Exception:
                valid = False
            if not valid:
                self._update_subscription = None
                return
        if self._watcher.maybe_changed:
            try:
                self._ensure_current()
            except Exception as exc:
                self._watcher.maybe_changed = True
                log_warn(f"作り直しに失敗した: {exc}")
        self._pipeline.on_frame_update(self)

    def close(self, *, remove_layer: bool = True) -> None:
        if self._closed:
            return
        if remove_layer:
            if self._collider_sublayers.layer_identifiers:
                self._collider_sublayers.detach()
            self._layer.remove()
        self._layer.remove_listener(self._on_layer_changed)
        self._update_subscription = None
        self._watcher.close()
        self._closed = True
        self._pipeline.close()
        if self._scene is not None:
            if self._owns_scene:
                self._scene.close()
            else:
                self._scene.remove_robot(self)
            self._scene = None
