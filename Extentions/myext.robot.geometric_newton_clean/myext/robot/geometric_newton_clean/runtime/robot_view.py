"""GeometricRobotView: 同一運動学構造のロボット複数台を一括駆動・一括干渉判定するビュー (パイプライン分離版)。

旧版の 5 つの実行・書込・干渉フラグを 1 つの `pipeline` 引数 (`"cpu_fabric"` | `"gpu_fabric"` | `"usd_only"`)
へ統合し、バッチ順運動学とステージ一括書き込みは `BatchExecutionPipeline`、バッチ干渉判定は
`BatchedNewtonScene` (`CUDA Graph` 対応) がそれぞれ専任で担当する。
"""

from __future__ import annotations

import dataclasses
from typing import Any, Sequence

import numpy as np
import warp as wp
from pxr import Tf, Usd, UsdGeom

from ..collision.newton_batched import BatchedNewtonScene
from ..collision.types import CollisionScope, GeometricCollisionPair, PairFilter
from ..model import AngleUnit
from ..model import transforms as tf
from ..usd.layer import GeometricLayer, GeometricLayerOptions, _setting, is_authoring, profile_zone
from ..usd.reader import (
    WORLD_LINK,
    UsdArticulationSource,
    UsdRobotInfo,
    _marker_layers,
    _np as _usd_mat_to_np,
    read_articulation,
    split_scale,
)
from ..usd.writer import GeometricUsdWriter, LocalPoseSolver
from .dof_input_normalizer import as_indices, compute_unit_scale, log_warn, validate_angle_unit
from .execution_pipeline import BatchExecutionPipeline, PipelineKind, create_batch_pipeline
from .robot import GeometricRobot
from .robot_part_handles import GeometricStructureChangedError
from .usd_structure_watcher import COLLIDER_ATTRS, compute_structure_signature

__all__ = ["GeometricRobotView"]


# ==============================================================================
# 内部テンプレート複製ヘルパー
# ==============================================================================


def _np(value) -> np.ndarray:
    return value.numpy() if isinstance(value, wp.array) else np.asarray(value, dtype=float)


def _normalize_view_source(
    source: UsdArticulationSource | str,
    *,
    auto_components: bool | None,
    merge_variant_components: bool | None,
) -> UsdArticulationSource:
    auto_flag = bool(_setting("auto_components", True)) if auto_components is None else bool(auto_components)
    merge_flag = (
        bool(_setting("merge_variant_components", False))
        if merge_variant_components is None
        else bool(merge_variant_components)
    )
    if isinstance(source, str):
        return UsdArticulationSource(source, auto_components=auto_flag, merge_variant_components=merge_flag)
    changes: dict[str, Any] = {}
    if auto_components is not None and source.auto_components != auto_flag:
        changes["auto_components"] = auto_flag
    if merge_variant_components is not None and source.merge_variant_components != merge_flag:
        changes["merge_variant_components"] = merge_flag
    return dataclasses.replace(source, **changes) if changes else source


def _remap_prefix(path: str, old_prefix: str, new_prefix: str) -> str:
    old_p = old_prefix.rstrip("/")
    new_p = new_prefix.rstrip("/")
    if path == old_p:
        return new_p
    if path.startswith(old_p + "/"):
        return new_p + path[len(old_p) :]
    return path


def _remap_usd_robot_info(
    info: UsdRobotInfo,
    old_prefix: str,
    new_prefix: str,
    *,
    rename_component: tuple[str, str] | None = None,
) -> UsdRobotInfo:
    old_c, new_c = rename_component if rename_component is not None else ("", "")
    comp_paths: dict[str, list[str]] = {}
    for k, plist in info.component_prim_paths.items():
        new_k = new_c if (rename_component is not None and k == old_c) else k
        comp_paths[new_k] = [_remap_prefix(p, old_prefix, new_prefix) for p in plist]
    return UsdRobotInfo(
        root_prim_paths=[_remap_prefix(p, old_prefix, new_prefix) for p in info.root_prim_paths],
        articulation_root_paths=[_remap_prefix(p, old_prefix, new_prefix) for p in info.articulation_root_paths],
        joint_prim_paths=[_remap_prefix(p, old_prefix, new_prefix) for p in info.joint_prim_paths],
        link_prim_paths={k: _remap_prefix(p, old_prefix, new_prefix) for k, p in info.link_prim_paths.items()},
        self_collision_enabled=info.self_collision_enabled,
        colliding_adjacent_pairs=list(info.colliding_adjacent_pairs),
        filtered_pairs=list(info.filtered_pairs),
        reversed_joints=list(info.reversed_joints),
        component_prim_paths=comp_paths,
        warnings=[],
        timings_ms={},
    )


def _remap_signature(signature: tuple, old_prefix: str, new_prefix: str) -> tuple:
    variants, joints, bodies = signature
    return (
        tuple((_remap_prefix(p, old_prefix, new_prefix), vn, vsel) for p, vn, vsel in variants),
        tuple(_remap_prefix(p, old_prefix, new_prefix) for p in joints),
        tuple(_remap_prefix(p, old_prefix, new_prefix) for p in bodies),
    )


def _pure_root_composition_fingerprint(
    stage: Usd.Stage,
    non_marker_layers: list,
    root_path: str,
) -> tuple | None:
    prim = stage.GetPrimAtPath(root_path)
    if not prim or not prim.IsValid():
        return None
    specs: list[tuple] = []
    for lyr in non_marker_layers:
        ps = lyr.GetPrimAtPath(root_path)
        if ps is None:
            continue
        if len(ps.nameChildren) > 0:
            return None
        specs.append(
            (
                lyr.identifier,
                ps.specifier,
                ps.typeName,
                bool(ps.active),
                bool(ps.instanceable),
                tuple(sorted(ps.variantSelections.items())),
                tuple(ps.referenceList.GetAddedOrExplicitItems()),
                tuple(ps.payloadList.GetAddedOrExplicitItems()),
                tuple(ps.inheritPathList.GetAddedOrExplicitItems()),
                tuple(ps.specializesList.GetAddedOrExplicitItems()),
            )
        )
    return tuple(specs) if specs else None


def _create_view_robots(
    stage: Usd.Stage,
    norm_sources: Sequence[UsdArticulationSource],
    *,
    layer: GeometricLayer,
    convex_meshes: bool | None,
    template_robot: GeometricRobot | None = None,
) -> list[GeometricRobot]:
    if not norm_sources:
        return []
    marker_layers = _marker_layers(stage)
    non_marker_layers = [
        lyr for lyr in stage.GetLayerStack(includeSessionLayers=True) if lyr.identifier not in marker_layers
    ]
    xc = UsdGeom.XformCache(Usd.TimeCode.Default())

    tmpl_root: str | None = None
    tmpl_source: UsdArticulationSource | None = None
    tmpl_model = None
    tmpl_info: UsdRobotInfo | None = None
    tmpl_sig: tuple | None = None
    tmpl_fp: tuple | None = None
    tmpl_root_scale: np.ndarray | None = None
    tmpl_root_link_suffix: str = ""
    tmpl_root_has_own_comp_name: bool = False

    def _try_capture_template(r: GeometricRobot) -> None:
        nonlocal tmpl_root, tmpl_source, tmpl_model, tmpl_info, tmpl_sig
        nonlocal tmpl_fp, tmpl_root_scale, tmpl_root_link_suffix, tmpl_root_has_own_comp_name
        if tmpl_fp is not None:
            return
        src = r._source
        inf = r._info
        mdl = r._model
        if (
            src is None
            or inf is None
            or not isinstance(src.root_prim_path, str)
            or src.components is not None
            or src.extra_joint_paths
            or src.ignore_joint_paths
            or mdl.root_link is None
            or mdl.root_link == WORLD_LINK
        ):
            return
        r0 = src.root_prim_path.rstrip("/")
        if inf.root_prim_paths != [r0]:
            return
        r0_slash = r0 + "/"
        all_p = list(inf.articulation_root_paths) + list(inf.joint_prim_paths) + list(inf.link_prim_paths.values())
        if not all(p == r0 or p.startswith(r0_slash) for p in all_p):
            return
        rl_path = inf.link_prim_paths.get(mdl.root_link)
        if not rl_path or not (rl_path == r0 or rl_path.startswith(r0_slash)):
            return
        fp = _pure_root_composition_fingerprint(stage, non_marker_layers, r0)
        if fp is None:
            return
        rl_prim = stage.GetPrimAtPath(rl_path)
        if not rl_prim or not rl_prim.IsValid():
            return
        _, scale0 = split_scale(_usd_mat_to_np(xc.GetLocalToWorldTransform(rl_prim)))
        r0_prim = stage.GetPrimAtPath(r0)
        ns_attr = r0_prim.GetAttribute("isaac:namespace") if r0_prim else None
        ns_val = ns_attr.Get() if ns_attr else None
        has_ns = isinstance(ns_val, str) and bool(ns_val.strip())
        r0_name = r0.rsplit("/", 1)[-1]

        tmpl_root = r0
        tmpl_source = src
        tmpl_model = mdl
        tmpl_info = inf
        tmpl_sig = r._watcher.signature if r._watcher.signature is not None else compute_structure_signature(stage, r.root_prim_paths)
        tmpl_fp = fp
        tmpl_root_scale = scale0
        tmpl_root_link_suffix = rl_path[len(r0) :]
        tmpl_root_has_own_comp_name = (
            (not has_ns) and (r0_name in inf.component_prim_paths) and (inf.component_prim_paths.get(r0_name) == [r0])
        )

    if template_robot is not None:
        _try_capture_template(template_robot)

    robots: list[GeometricRobot] = []
    for src in norm_sources:
        can_clone = False
        base_i: np.ndarray | None = None
        root_i = src.root_prim_path.rstrip("/") if isinstance(src.root_prim_path, str) else ""
        if (
            tmpl_fp is not None
            and tmpl_root is not None
            and tmpl_source is not None
            and tmpl_model is not None
            and tmpl_info is not None
            and tmpl_sig is not None
            and tmpl_root_scale is not None
            and root_i
            and src.components is None
            and not src.extra_joint_paths
            and not src.ignore_joint_paths
            and src.auto_components == tmpl_source.auto_components
            and src.merge_variant_components == tmpl_source.merge_variant_components
            and src.dof_order == tmpl_source.dof_order
            and src.unsupported_joints == tmpl_source.unsupported_joints
            and src.world_joints == tmpl_source.world_joints
            and _pure_root_composition_fingerprint(stage, non_marker_layers, root_i) == tmpl_fp
        ):
            rl_i = stage.GetPrimAtPath(root_i + tmpl_root_link_suffix)
            if rl_i and rl_i.IsValid():
                base_cand, scale_i = split_scale(_usd_mat_to_np(xc.GetLocalToWorldTransform(rl_i)))
                if np.allclose(scale_i, tmpl_root_scale, atol=1e-9):
                    can_clone = True
                    base_i = base_cand

        if can_clone and tmpl_root is not None and tmpl_model is not None and tmpl_info is not None and tmpl_sig is not None:
            old_rname = tmpl_root.rsplit("/", 1)[-1]
            new_rname = root_i.rsplit("/", 1)[-1]
            rename_comp = (old_rname, new_rname) if tmpl_root_has_own_comp_name and old_rname != new_rname else None
            new_mname = src.name if src.name is not None else new_rname
            model_i = tmpl_model.clone_with_prim_prefix(
                tmpl_root, root_i, new_name=new_mname, rename_component=rename_comp
            )
            info_i = _remap_usd_robot_info(tmpl_info, tmpl_root, root_i, rename_component=rename_comp)
            sig_i = _remap_signature(tmpl_sig, tmpl_root, root_i)
            robot = GeometricRobot(
                stage,
                model_i,
                info_i.link_prim_paths,
                info=info_i,
                source=src,
                layer=layer,
                pipeline="usd_only",
                apply_layer=False,
                convex_meshes=convex_meshes,
                _view_managed=True,
                _precomputed_base=base_i,
                _precomputed_signature=sig_i,
                _skip_layer_register=True,
            )
        else:
            model_i, info_i = read_articulation(stage, src)
            for message in info_i.warnings:
                log_warn(message)
            robot = GeometricRobot(
                stage,
                model_i,
                info_i.link_prim_paths,
                info=info_i,
                source=src,
                layer=layer,
                pipeline="usd_only",
                apply_layer=False,
                convex_meshes=convex_meshes,
                _view_managed=True,
                _skip_layer_register=True,
            )
            _try_capture_template(robot)
        robots.append(robot)

    tokens = layer.register_many([r._entry_kwargs() for r in robots])
    for robot, tok in zip(robots, tokens):
        robot._layer_token = tok
    return robots


# ==============================================================================
# GeometricRobotView 本体
# ==============================================================================


class GeometricRobotView:
    """同一構造の `GeometricRobot` 複数台を 1 枚のバッチ配列として一括駆動・一括干渉判定するクラス。"""

    def __init__(
        self,
        robots: Sequence[GeometricRobot],
        *,
        pipeline: PipelineKind | BatchExecutionPipeline | None = None,
        angle_unit: AngleUnit | None = None,
        newton_device: str | None = None,
        convex_meshes: bool | None = None,
        environment_roots: Sequence[str] | None = None,
        use_cuda_graph: bool = True,
    ) -> None:
        if not robots:
            raise ValueError("ロボットが 1 台も無い")
        first = robots[0]
        for robot in robots[1:]:
            if not first.model.is_kinematically_equal(robot.model):
                raise ValueError(f"構造が違うロボットは 1 つの View にまとめられない: {first.name} と {robot.name}")
            if robot.layer is not first.layer:
                raise ValueError("View のロボットは同じ Sublayer を共有すること(from_articulations か layer= を渡して作る)")

        raw_pipe = pipeline if pipeline is not None else _setting("pipeline", "cpu_fabric")
        self._pipeline: BatchExecutionPipeline = create_batch_pipeline(raw_pipe)
        self._robots = list(robots)
        self._model = first.model
        self._layer = first.layer
        self._newton_device: str = newton_device if newton_device is not None else _setting("newton_device", "auto")
        self._convex_meshes: bool = bool(convex_meshes) if convex_meshes is not None else bool(first.convex_meshes)
        self._environment_roots = None if environment_roots is None else list(environment_roots)
        self._use_cuda_graph = bool(use_cuda_graph)

        self._newton_scene: BatchedNewtonScene | None = None
        self._newton_scene_collider_version: int = -1
        self._newton_scene_filter_versions: tuple = ()
        self._newton_scene_fast_token: tuple | None = None

        self._angle_unit: AngleUnit = validate_angle_unit(angle_unit if angle_unit is not None else first.angle_unit)
        self._revolute = first._revolute.copy()
        self._stale_reason: str | None = None

        self._q = np.stack([r._q for r in robots])
        self._base = np.stack([r._base for r in robots])
        self._lower = np.stack([r._lower for r in robots])
        self._upper = np.stack([r._upper for r in robots])
        self._prim_link_indices = first.prim_link_indices
        self._prim_paths = [p for r in robots for p in r._prim_paths]
        self._solver = LocalPoseSolver(first.stage, self._prim_paths)
        self._usd_writer = GeometricUsdWriter(self._layer, self._prim_paths)
        self._world_dirty = False
        self._world = self._base[:, None] @ self._model.forward_kinematics(self._q, resolve_mimic=False)

        self._update_subscription = None
        self._notice = None
        self._any_managed_maybe_changed = False
        self._managed_robots = [r for r in self._robots if r._view_managed]
        self._has_unmanaged_robots = len(self._managed_robots) != len(self._robots)
        self._root_to_managed: dict[str, list[GeometricRobot]] = {}
        self._ancestor_prefixes: set[str] = set()
        if self._managed_robots:
            for r in self._managed_robots:
                watch_roots = list(dict.fromkeys([*r.root_prim_paths, *r._prim_paths]))
                for rp in watch_roots:
                    norm_rp = rp.rstrip("/")
                    if not norm_rp:
                        continue
                    self._root_to_managed.setdefault(norm_rp, [])
                    if r not in self._root_to_managed[norm_rp]:
                        self._root_to_managed[norm_rp].append(r)
                for rp in r.root_prim_paths:
                    cur = rp.rstrip("/")
                    while "/" in cur[1:]:
                        cur = cur.rsplit("/", 1)[0]
                        self._ancestor_prefixes.add(cur)
            self._notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_objects_changed, first.stage)

        self._layer.add_listener(self._on_layer_changed)
        for robot in self._robots:
            robot._flush_delegate = self.flush_to_usd
            robot._world_sync_delegate = self._ensure_world
            robot.add_structure_listener(self._on_structure_changed)
        try:
            import omni.kit.app

            self._update_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
                self._on_update, name="myext.robot.geometric_newton_clean.view"
            )
        except ImportError:
            self._update_subscription = None
        except Exception as exc:
            self._update_subscription = None
            if "omni::kit::IApp" not in str(exc):
                log_warn(f"GeometricRobotView の更新イベント購読に失敗した: {exc}")

        self._pipeline.push(self)

    # ==========================================================================
    # ファクトリ・台数増減
    # ==========================================================================

    @classmethod
    def from_articulations(
        cls,
        stage: Usd.Stage,
        sources: Sequence[UsdArticulationSource | str],
        *,
        layer_options: GeometricLayerOptions | None = None,
        apply_layer: bool = True,
        pipeline: PipelineKind | BatchExecutionPipeline | None = None,
        newton_device: str | None = None,
        convex_meshes: bool | None = None,
        environment_roots: Sequence[str] | None = None,
        use_cuda_graph: bool = True,
        auto_components: bool | None = None,
        merge_variant_components: bool | None = None,
    ) -> "GeometricRobotView":
        if not sources:
            raise ValueError("ロボットが 1 台も無い")
        norm_sources = [
            _normalize_view_source(s, auto_components=auto_components, merge_variant_components=merge_variant_components)
            for s in sources
        ]
        layer = GeometricLayer(stage, layer_options)
        robots = _create_view_robots(stage, norm_sources, layer=layer, convex_meshes=convex_meshes)
        if apply_layer:
            layer.apply()
        return cls(
            robots,
            pipeline=pipeline,
            newton_device=newton_device,
            convex_meshes=convex_meshes,
            environment_roots=environment_roots,
            use_cuda_graph=use_cuda_graph,
        )

    @profile_zone("GeometricRobotView.with_articulations")
    def with_articulations(
        self,
        sources: Sequence[UsdArticulationSource | str],
        *,
        auto_components: bool | None = None,
        merge_variant_components: bool | None = None,
    ) -> "GeometricRobotView":
        if not sources:
            raise ValueError("ロボットが 1 台も無い")
        if self._stale_reason is not None:
            raise GeometricStructureChangedError(f"{self._stale_reason}。GeometricRobotView を作り直す")
        first = self._robots[0]
        stage = first.stage
        default_auto = first._source.auto_components if first._source is not None else None
        default_merge = first._source.merge_variant_components if first._source is not None else None
        norm_sources = [
            _normalize_view_source(
                s,
                auto_components=default_auto if auto_components is None else auto_components,
                merge_variant_components=default_merge if merge_variant_components is None else merge_variant_components,
            )
            for s in sources
        ]

        existing_by_root: dict[str, GeometricRobot] = {}
        for r in self._robots:
            if not r._closed and len(r.root_prim_paths) == 1:
                existing_by_root[r.root_prim_paths[0].rstrip("/")] = r

        kept_roots: set[str] = set()
        ordered_slots: list[GeometricRobot | None] = []
        missing_indices: list[int] = []
        missing_sources: list[UsdArticulationSource] = []
        for idx, src in enumerate(norm_sources):
            r_key = src.root_prim_path.rstrip("/") if isinstance(src.root_prim_path, str) else ""
            existing = existing_by_root.get(r_key) if (r_key and r_key not in kept_roots) else None
            if existing is not None and existing._source == src:
                kept_roots.add(r_key)
                ordered_slots.append(existing)
            else:
                ordered_slots.append(None)
                missing_indices.append(idx)
                missing_sources.append(src)

        kept_robots = [r for r in ordered_slots if r is not None]
        if self._has_unmanaged_robots or self._any_managed_maybe_changed:
            self._any_managed_maybe_changed = False
            for r in kept_robots:
                r._ensure_current()
            if self._stale_reason is not None:
                raise GeometricStructureChangedError(f"{self._stale_reason}。GeometricRobotView を作り直す")

        old_pipeline_kind = self._pipeline.kind
        self._update_subscription = None
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None
        self._layer.remove_listener(self._on_layer_changed)
        self._pipeline.close()
        if self._newton_scene is not None:
            self._newton_scene.close()
            self._newton_scene = None
        for r in self._robots:
            r._flush_delegate = None
            r._world_sync_delegate = None
            r.remove_structure_listener(self._on_structure_changed)
        self._stale_reason = "with_articulations により新しい GeometricRobotView へ引き継がれた"

        removed_robots = [
            r for r in self._robots if not (len(r.root_prim_paths) == 1 and r.root_prim_paths[0].rstrip("/") in kept_roots)
        ]
        if removed_robots:
            removed_tokens = [r._layer_token for r in removed_robots if r._layer_token >= 0]
            self._layer.unregister_many(removed_tokens)
            for r in removed_robots:
                r._layer_token = -1
                r.close(remove_layer=False)

        if kept_robots:
            xc = UsdGeom.XformCache(Usd.TimeCode.Default())
            for r in kept_robots:
                root_ln = r._model.root_link or ""
                rl_path = r._link_path_map.get(root_ln)
                if rl_path:
                    rl_prim = stage.GetPrimAtPath(rl_path)
                    if rl_prim and rl_prim.IsValid():
                        r._base = split_scale(_usd_mat_to_np(xc.GetLocalToWorldTransform(rl_prim)))[0]
                        r._default_base = r._base.copy()

        if missing_sources:
            tmpl_robot = kept_robots[0] if kept_robots else None
            added_robots = _create_view_robots(
                stage,
                missing_sources,
                layer=self._layer,
                convex_meshes=self._convex_meshes,
                template_robot=tmpl_robot,
            )
            for slot_idx, new_r in zip(missing_indices, added_robots):
                ordered_slots[slot_idx] = new_r

        final_robots = [r for r in ordered_slots if r is not None]
        if not self._layer.is_applied():
            self._layer.apply()
        return GeometricRobotView(
            final_robots,
            pipeline=old_pipeline_kind,
            angle_unit=self._angle_unit,
            newton_device=self._newton_device,
            convex_meshes=self._convex_meshes,
            environment_roots=self._environment_roots,
            use_cuda_graph=self._use_cuda_graph,
        )

    # ==========================================================================
    # 変更通知・鮮度チェック・パイプライン差し替え
    # ==========================================================================

    def _on_objects_changed(self, notice, _sender) -> None:
        if self._stale_reason is not None or is_authoring() or not self._managed_robots:
            return
        for path in notice.GetResyncedPaths():
            p = str(path).rstrip("/") or "/"
            if p == "/" or p in self._ancestor_prefixes:
                self._any_managed_maybe_changed = True
                for r in self._managed_robots:
                    if p == "/" or any(r_root.startswith(p + "/") for r_root in r.root_prim_paths):
                        if r._source is not None:
                            r._watcher.maybe_changed = True
                        r._invalidate_colliders()
                continue
            cur = p
            while cur:
                matched = self._root_to_managed.get(cur)
                if matched:
                    self._any_managed_maybe_changed = True
                    for r in matched:
                        if r._source is not None:
                            r._watcher.maybe_changed = True
                        r._invalidate_colliders()
                    break
                slash = cur.rfind("/")
                if slash <= 0:
                    break
                cur = cur[:slash]

        for path in notice.GetChangedInfoOnlyPaths():
            if path.IsPropertyPath() and path.name in COLLIDER_ATTRS:
                cur = str(path.GetPrimPath()).rstrip("/")
                while cur:
                    matched = self._root_to_managed.get(cur)
                    if matched:
                        for r in matched:
                            r._invalidate_colliders()
                        break
                    slash = cur.rfind("/")
                    if slash <= 0:
                        break
                    cur = cur[:slash]

    def _on_structure_changed(self, old_names: list[str], new_names: list[str]) -> None:
        self._stale_reason = f"中のロボットが作り直された(DOF {len(old_names)} -> {len(new_names)})"
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None
        for robot in self._robots:
            robot._flush_delegate = None
            robot._world_sync_delegate = None
            robot._promote_to_standalone()

    def _check_fresh(self) -> None:
        if self._has_unmanaged_robots or self._any_managed_maybe_changed:
            self._any_managed_maybe_changed = False
            for robot in self._robots:
                robot._ensure_current()
        if self._stale_reason is not None:
            raise GeometricStructureChangedError(f"{self._stale_reason}。GeometricRobotView を作り直す")

    @property
    def pipeline(self) -> PipelineKind:
        return self._pipeline.kind

    def set_pipeline(self, pipeline: PipelineKind | BatchExecutionPipeline) -> None:
        """作成後にバッチ実行パイプラインを差し替え、全台の姿勢を新パイプラインへ即座に同期する。"""
        self._check_fresh()
        self._ensure_world()
        new_pipe = create_batch_pipeline(pipeline)
        self._pipeline.close()
        self._pipeline = new_pipe
        self._pipeline.on_layer_changed(self, self._layer.is_applied())

    @property
    def angle_unit(self) -> AngleUnit:
        return self._angle_unit

    @angle_unit.setter
    def angle_unit(self, value: AngleUnit) -> None:
        self._angle_unit = validate_angle_unit(value)

    @property
    def convex_meshes(self) -> bool:
        return self._convex_meshes

    @convex_meshes.setter
    def convex_meshes(self, value: bool) -> None:
        flag = bool(value)
        if flag == self._convex_meshes:
            return
        self._convex_meshes = flag
        if self._newton_scene is not None:
            self._newton_scene.close()
            self._newton_scene = None
            self._newton_scene_collider_version = -1
        self._pipeline.on_colliders_reloaded()

    @property
    def newton_scene(self) -> BatchedNewtonScene:
        from ..model.collision_filter import GeometricCollisionFilter

        self._check_fresh()
        cur_cver = self._robots[0].collider_version
        cur_gver = GeometricCollisionFilter.global_version()
        fast_token = (cur_cver, cur_gver)
        if self._newton_scene is not None and fast_token == self._newton_scene_fast_token:
            return self._newton_scene

        cur_fver = tuple((id(r.collision_filter), r.collision_filter.version) for r in self._robots)
        if self._newton_scene is not None and (
            cur_cver != self._newton_scene_collider_version or cur_fver != self._newton_scene_filter_versions
        ):
            self._newton_scene.close()
            self._newton_scene = None
            self._pipeline.on_colliders_reloaded()
        if self._newton_scene is None:
            self._newton_scene = BatchedNewtonScene(
                self,
                device=self._newton_device,
                environment_roots=self._environment_roots,
                convex_meshes=self._convex_meshes,
                use_cuda_graph=self._use_cuda_graph,
            )
            self._newton_scene_collider_version = cur_cver
            self._newton_scene_filter_versions = cur_fver
        self._newton_scene_fast_token = fast_token
        return self._newton_scene

    def reload_colliders(self) -> None:
        self._check_fresh()
        for robot in self._robots:
            robot.reload_colliders()
        if self._newton_scene is not None:
            self._newton_scene.close()
            self._newton_scene = None
        self._pipeline.on_colliders_reloaded()
        self._newton_scene_collider_version = -1

    def _unit_scale(self, cols: np.ndarray, unit: AngleUnit | None) -> np.ndarray | None:
        effective = self._angle_unit if unit is None else validate_angle_unit(unit)
        return compute_unit_scale(self._revolute, cols, effective)

    def _on_layer_changed(self, applied: bool) -> None:
        self._pipeline.on_layer_changed(self, applied)

    def _on_update(self, _event) -> None:
        if self._stale_reason is not None:
            self._update_subscription = None
            return
        if self._prim_paths:
            try:
                valid = self._robots[0].stage.GetPrimAtPath(self._prim_paths[0]).IsValid()
            except Exception:
                valid = False
            if not valid:
                self._update_subscription = None
                return
        if self._any_managed_maybe_changed:
            try:
                self._check_fresh()
            except Exception:
                return
        self._pipeline.on_frame_update(self)

    # ==========================================================================
    # 属性・インデックス照会
    # ==========================================================================

    def __len__(self) -> int:
        return len(self._robots)

    @property
    def robots(self) -> list[GeometricRobot]:
        return list(self._robots)

    @property
    def layer(self) -> GeometricLayer:
        return self._layer

    @property
    def num_dofs(self) -> int:
        return self._model.num_dofs

    @property
    def dof_names(self) -> list[str]:
        return self._model.dof_names

    @property
    def dof_types(self) -> list[str]:
        return list(self._model.dof_types)

    @property
    def num_joints(self) -> int:
        return self._model.num_joints

    @property
    def joint_names(self) -> list[str]:
        return self._model.joint_names

    @property
    def num_links(self) -> int:
        return self._model.num_links

    @property
    def link_names(self) -> list[str]:
        return self._model.link_names

    @property
    def dof_paths(self) -> list[list[str | None]]:
        return [r.dof_paths for r in self._robots]

    @property
    def joint_paths(self) -> list[list[str | None]]:
        return [r.joint_paths for r in self._robots]

    @property
    def link_paths(self) -> list[list[str | None]]:
        return [r.link_paths for r in self._robots]

    def get_dof_indices(self, names: str | Sequence[str]) -> wp.array:
        return wp.array(self._robots[0].get_dof_indices(names), dtype=wp.int32, device="cpu")

    def get_joint_indices(self, names: str | Sequence[str]) -> wp.array:
        return wp.array(self._robots[0].get_joint_indices(names), dtype=wp.int32, device="cpu")

    def get_link_indices(self, names: str | Sequence[str]) -> wp.array:
        return wp.array(self._robots[0].get_link_indices(names), dtype=wp.int32, device="cpu")

    # ==========================================================================
    # 関節値と姿勢の一括読み書き
    # ==========================================================================

    def _rows_cols(self, indices, dof_indices) -> tuple[np.ndarray, np.ndarray]:
        rows = as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        cols = as_indices(None if dof_indices is None else _np(dof_indices).astype(int), self.num_dofs)
        return rows, cols

    @profile_zone("GeometricRobotView.set_dof_positions")
    def set_dof_positions(self, positions, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> None:
        self._check_fresh()
        rows, cols = self._rows_cols(indices, dof_indices)
        values = np.broadcast_to(_np(positions).reshape(-1, len(cols)), (len(rows), len(cols)))
        scale = self._unit_scale(cols, unit)
        if scale is not None:
            values = values * scale
        self._q[np.ix_(rows, cols)] = np.clip(values, self._lower[np.ix_(rows, cols)], self._upper[np.ix_(rows, cols)])
        self._q[:] = self._model.resolve_mimic(self._q)
        self._pipeline.push(self)

    def get_dof_positions(self, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> wp.array:
        self._check_fresh()
        rows, cols = self._rows_cols(indices, dof_indices)
        q = self._q[np.ix_(rows, cols)]
        scale = self._unit_scale(cols, unit)
        return wp.array((q if scale is None else q / scale).astype(np.float32), dtype=wp.float32, device="cpu")

    def set_dof_position_targets(self, positions, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> None:
        self.set_dof_positions(positions, indices=indices, dof_indices=dof_indices, unit=unit)

    def get_dof_position_targets(self, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> wp.array:
        return self.get_dof_positions(indices=indices, dof_indices=dof_indices, unit=unit)

    def get_dof_limits(self, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> tuple[wp.array, wp.array]:
        self._check_fresh()
        rows, cols = self._rows_cols(indices, dof_indices)
        scale = self._unit_scale(cols, unit)
        factor = 1.0 if scale is None else scale
        lower = wp.array((self._lower[np.ix_(rows, cols)] / factor).astype(np.float32), dtype=wp.float32, device="cpu")
        upper = wp.array((self._upper[np.ix_(rows, cols)] / factor).astype(np.float32), dtype=wp.float32, device="cpu")
        return lower, upper

    def get_world_poses(self, *, indices=None) -> tuple[wp.array, wp.array]:
        self._check_fresh()
        rows = as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        base = self._base[rows]
        return (
            wp.array(base[:, :3, 3].astype(np.float32), dtype=wp.float32, device="cpu"),
            wp.array(tf.matrix_to_quat(base[:, :3, :3]).astype(np.float32), dtype=wp.float32, device="cpu"),
        )

    def set_world_poses(self, positions=None, orientations=None, *, indices=None) -> None:
        self._check_fresh()
        rows = as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        if positions is not None:
            self._base[rows, :3, 3] = np.broadcast_to(_np(positions).reshape(-1, 3), (len(rows), 3))
        if orientations is not None:
            self._base[rows, :3, :3] = tf.quat_to_matrix(np.broadcast_to(_np(orientations).reshape(-1, 4), (len(rows), 4)))
        self._pipeline.push(self)

    def _ensure_world(self) -> None:
        self._pipeline.ensure_world(self)

    def get_link_world_poses(self, *, indices=None, link_indices=None) -> tuple[wp.array, wp.array]:
        self._check_fresh()
        self._ensure_world()
        rows = as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        cols = as_indices(None if link_indices is None else _np(link_indices).astype(int), self.num_links)
        world = self._world[np.ix_(rows, cols)]
        return (
            wp.array(world[..., :3, 3].astype(np.float32), dtype=wp.float32, device="cpu"),
            wp.array(tf.matrix_to_quat(world[..., :3, :3]).astype(np.float32), dtype=wp.float32, device="cpu"),
        )

    def get_link_world_matrices(self) -> np.ndarray:
        self._check_fresh()
        self._ensure_world()
        return self._world.copy()

    # ==========================================================================
    # バッチ干渉判定・クリアランス・フラッシュ・終了処理
    # ==========================================================================

    def sync_environment(self, *, use_fabric: bool | str = "auto") -> None:
        self.newton_scene.sync_environment(use_fabric=use_fabric)  # type: ignore[arg-type]

    @profile_zone("GeometricRobotView.check_collisions_batch")
    def check_collisions_batch(
        self,
        scope: CollisionScope = "all",
        *,
        clearance: float = 0.0,
        extra_filter: PairFilter | None = None,
        ignore_prim_paths: Sequence[str] = (),
        sync_env: bool = True,
    ) -> list[list[GeometricCollisionPair]]:
        self._check_fresh()
        return self.newton_scene.check_collisions_batch(
            self._q,
            self._base,
            scope=scope,
            clearance=clearance,
            extra_filter=extra_filter,
            ignore_prim_paths=ignore_prim_paths,
            sync_env=sync_env,
            resolve_mimic=False,
        )

    @profile_zone("GeometricRobotView.compute_clearances_batch")
    def compute_clearances_batch(
        self,
        scope: CollisionScope = "all",
        *,
        max_distance: float = 0.05,
        extra_filter: PairFilter | None = None,
        ignore_prim_paths: Sequence[str] = (),
        sync_env: bool = True,
    ) -> list[list[GeometricCollisionPair]]:
        self._check_fresh()
        return self.newton_scene.compute_clearances_batch(
            self._q,
            self._base,
            scope=scope,
            max_distance=max_distance,
            extra_filter=extra_filter,
            ignore_prim_paths=ignore_prim_paths,
            sync_env=sync_env,
            resolve_mimic=False,
        )

    @profile_zone("GeometricRobotView.flush_to_usd")
    def flush_to_usd(self) -> bool:
        if self._stale_reason is not None:
            return False
        return self._pipeline.flush_to_usd(self)

    def close(self, *, remove_layer: bool = True) -> None:
        self._update_subscription = None
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None
        self._layer.remove_listener(self._on_layer_changed)
        self._pipeline.close()
        if self._newton_scene is not None:
            self._newton_scene.close()
            self._newton_scene = None
        for robot in self._robots:
            robot._flush_delegate = None
            robot._world_sync_delegate = None
            robot.remove_structure_listener(self._on_structure_changed)
            robot.close(remove_layer=False)
        if remove_layer:
            self._layer.remove()
