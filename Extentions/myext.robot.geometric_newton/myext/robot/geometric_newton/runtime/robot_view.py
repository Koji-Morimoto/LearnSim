"""GeometricRobotView: 同じ運動学構造のロボット複数台を一括駆動・一括干渉判定するビュー (Newton GPU バッチ対応)。

`isaacsim.core.experimental.prims.Articulation` とメソッド名・引数 (`indices=`, `dof_indices=`)・
配列形状 `(台数, num_dofs)`・戻り値型 (`wp.array`) を揃えているため、既存の複数台 `Articulation` 用コードを
最小限の書き換えで移行できる。

設計のポイント:
    - 順運動学は全 N 台まとめて 1 回で計算し、Transform の書き込みも全台分を一括で行う
      (台数ぶんの Python ループを回さない)。
    - `self._q` / `self._base` / `self._world` の各行を個別の `GeometricRobot` へ共有させることで、
      View 側とロボット単体側のどちらから読み書きしても状態が食い違わない。
    - 実行モード `execution_mode` (`"safe"` 既定 / `"gpu_batch"`) で順運動学と Fabric 書き込み方式を
      一括指定できる。台数による暗黙のバックエンド切り替えは行わず、複数台＋毎フレーム干渉判定の
      高速化が必要な場合に利用者が明示的に `"gpu_batch"` を選択する設計としている。
    - 構成ロボットの 1 台でも構造が再構築された場合 (Variant の切り替えなど) は、安全のため
      この View を失効扱い (`GeometricStructureChangedError`) とし、作り直しを促す。

座標・四元数・行列の規約:
    - `get_world_poses` / `set_world_poses` / `get_link_world_poses` の四元数は `(w, x, y, z)`。
    - `get_link_world_matrices` は `(N, num_links, 4, 4)` の列ベクトル形式・スケール抜き・倍精度 NumPy 配列。
"""

from __future__ import annotations

import dataclasses
from typing import Any, Sequence, get_args

import numpy as np
import warp as wp
from pxr import Tf, Usd, UsdGeom

from ..collision.types import CollisionScope, GeometricCollisionPair, PairFilter
from ..usd.layer import GeometricLayer, GeometricLayerOptions, _setting, is_authoring, profile_zone
from ..model import AngleUnit
from ..model import transforms as tf
from ..model.command import check_angle_unit
from ..collision.newton_batched import BatchedNewtonScene
from ..collision.newton_shapes import CollisionBackend, ExecutionMode, FkBackend, resolve_execution_options
from .handles import _COLLIDER_ATTRS, GeometricStructureChangedError, _as_indices, _log_warn
from .robot import GeometricRobot
from ..usd.reader import WORLD_LINK, UsdArticulationSource, UsdRobotInfo, _marker_layers, _np as _usd_mat_to_np, read_articulation, split_scale
from ..usd.writer import GeometricFabricWriter, GeometricGpuFabricWriter, GeometricUsdWriter, LocalPoseSolver, WriteTarget

__all__ = ["GeometricRobotView"]

# ==============================================================================
# 内部ヘルパー
# ==============================================================================


def _np(value) -> np.ndarray:
    """`wp.array` または配列風オブジェクトを倍精度 `np.ndarray` へ統一する。"""
    return value.numpy() if isinstance(value, wp.array) else np.asarray(value, dtype=float)


def _normalize_view_source(
    source: UsdArticulationSource | str,
    *,
    auto_components: bool | None,
    merge_variant_components: bool | None,
) -> UsdArticulationSource:
    """`GeometricRobot.from_articulation` と同一規則で `UsdArticulationSource` へ正規化する。"""
    auto_flag = bool(_setting("auto_components", True)) if auto_components is None else bool(auto_components)
    merge_flag = (
        bool(_setting("merge_variant_components", False))
        if merge_variant_components is None
        else bool(merge_variant_components)
    )
    if isinstance(source, str):
        return UsdArticulationSource(
            source, auto_components=auto_flag, merge_variant_components=merge_flag
        )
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
    """同一アセットの別ルート prim 向けに `UsdRobotInfo` の全パスを接頭辞置換で複製する。"""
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
    """`GeometricRobot._structure_signature()` のタプルを別ルート prim 向けに接頭辞置換する。"""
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
    """`root_path` に子孫 PrimSpec の個別上書きが存在せず、参照・Variant 構成だけで決まる場合の指紋を返す。

    いずれかのレイヤーで `root_path` 配下に 1 つでも子 `PrimSpec` (`len(ps.nameChildren) > 0`) が書かれていれば
    個別上書きありとみなして `None` を返し、通常の `read_articulation` へ安全にフォールバックさせる。
    """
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
    collision_backend: CollisionBackend | None,
    convex_meshes: bool | None,
    template_robot: GeometricRobot | None = None,
) -> list[GeometricRobot]:
    """`GeometricRobotView` 用の `GeometricRobot` 群を一括生成し、`layer.register_many` で一括登録する。

    先頭ロボット (または既存 `template_robot`) と同じ USD 参照指紋・同一ルートスケールを持つ後続ロボットは、
    `read_articulation` と `Usd.PrimRange` 指紋走査を省略してテンプレート複製で高速生成する。
    """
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
        all_p = (
            list(inf.articulation_root_paths)
            + list(inf.joint_prim_paths)
            + list(inf.link_prim_paths.values())
        )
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
        tmpl_sig = r._signature if r._signature is not None else r._structure_signature()
        tmpl_fp = fp
        tmpl_root_scale = scale0
        tmpl_root_link_suffix = rl_path[len(r0) :]
        tmpl_root_has_own_comp_name = (
            (not has_ns)
            and (r0_name in inf.component_prim_paths)
            and (inf.component_prim_paths.get(r0_name) == [r0])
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
                write_target="usd",
                apply_layer=False,
                collision_backend=collision_backend,
                execution_mode="safe",
                convex_meshes=convex_meshes,
                _view_managed=True,
                _precomputed_base=base_i,
                _precomputed_signature=sig_i,
                _skip_layer_register=True,
            )
        else:
            model_i, info_i = read_articulation(stage, src)
            for message in info_i.warnings:
                _log_warn(message)
            robot = GeometricRobot(
                stage,
                model_i,
                info_i.link_prim_paths,
                info=info_i,
                source=src,
                layer=layer,
                write_target="usd",
                apply_layer=False,
                collision_backend=collision_backend,
                execution_mode="safe",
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
    """同一構造の `GeometricRobot` 複数台を 1 枚のバッチ配列として扱う管理クラス。"""

    def __init__(
        self,
        robots: Sequence[GeometricRobot],
        *,
        write_target: WriteTarget | None = None,
        angle_unit: AngleUnit | None = None,
        collision_backend: CollisionBackend | None = None,
        execution_mode: ExecutionMode | None = None,
        fk_backend: FkBackend | None = None,
        newton_device: str | None = None,
        convex_meshes: bool | None = None,
        environment_roots: Sequence[str] | None = None,
        use_cuda_graph: bool = True,
        use_gpu_fabric_writer: bool | None = None,
    ) -> None:
        """`robots` は同一の運動学構造を持ち、同じ `GeometricLayer` を共有している必要がある。

        通常は `GeometricRobotView.from_articulations()` を使うと共有 `GeometricLayer` ごと一括生成できる。

        実行モード `execution_mode` の選定目安:
            - `"safe"` (既定 → `fk_backend="numpy"`, `use_gpu_fabric_writer=False`):
              単体・少数台、および干渉判定を行わない姿勢更新中心の用途向け。
              `GeometricFabricWriter` で `omni:fabric:localMatrix` へ書き込む。
            - `"gpu_batch"` (→ `fk_backend="newton"`, `use_gpu_fabric_writer=True`):
              多数台のロボットに対して毎フレーム `check_collisions_batch()` や一括姿勢更新を実行する用途向け。
              Newton の GPU 順運動学の結果 (`state.body_q`) を CPU へコピーせず GPU 上で直接 Fabric の
              `omni:fabric:localMatrix` へ書き込み、`IFabricHierarchy` (大規模時は `update_world_xforms_gpu()`)
              で子 prim (末端リンクの子カメラ・センサー・メッシュ等) へ `worldMatrix` を伝播させる。
            - 実測による確認の注意:
              何台以上から `"gpu_batch"` が速くなるかは、ロボット 1 台あたりのリンク数・木の深さ・
              コライダー形状（プリミティブか凸包か三角形メッシュか）・CPU と GPU の性能比によって変わる。
              最終的には対象ロボットと実環境で処理時間を実測して選択すること。
            - 個別指定の優先順位:
              `fk_backend` または `use_gpu_fabric_writer` に `None` 以外の値を直接指定した項目は、
              `execution_mode` の展開結果を無視してその生の値をそのまま適用する。
        """
        if not robots:
            raise ValueError("ロボットが 1 台も無い")
        first = robots[0]
        for robot in robots[1:]:
            if not first.model.is_kinematically_equal(robot.model):
                raise ValueError(f"構造が違うロボットは 1 つの View にまとめられない: {first.name} と {robot.name}")
            if robot.layer is not first.layer:
                raise ValueError("View のロボットは同じ Sublayer を共有すること(from_articulations か、layer= を渡して作る)")
        target = write_target if write_target is not None else _setting("write_target", "fabric")
        if target not in get_args(WriteTarget):
            raise ValueError(f"write_target は {get_args(WriteTarget)} のどれか: {target!r}")
        col_be = collision_backend if collision_backend is not None else _setting("collision_backend", "newton")
        if col_be not in get_args(CollisionBackend):
            raise ValueError(f"collision_backend は {get_args(CollisionBackend)} のどれか: {col_be!r}")
        raw_mode = execution_mode if execution_mode is not None else _setting("execution_mode", "safe")
        exec_mode, fk_be, gpu_fw = resolve_execution_options(raw_mode, fk_backend, use_gpu_fabric_writer)

        self._robots = list(robots)
        self._model = first.model
        self._layer = first.layer
        self._write_target: WriteTarget = target
        self._collision_backend: CollisionBackend = col_be
        self._execution_mode: ExecutionMode = exec_mode
        self._fk_backend: FkBackend = fk_be
        self._newton_device: str = newton_device if newton_device is not None else _setting("newton_device", "auto")
        self._convex_meshes: bool = bool(convex_meshes) if convex_meshes is not None else bool(first.convex_meshes)
        self._environment_roots = None if environment_roots is None else list(environment_roots)
        self._use_cuda_graph = bool(use_cuda_graph)
        self._use_gpu_fabric_writer = gpu_fw
        self._newton_scene: BatchedNewtonScene | None = None
        self._newton_scene_collider_version: int = -1
        self._gpu_fabric_writer: GeometricGpuFabricWriter | None = None
        self._gpu_fabric_failed = False

        self._angle_unit: AngleUnit = check_angle_unit(angle_unit if angle_unit is not None else first.angle_unit)
        self._revolute = first._revolute.copy()
        self._stale_reason: str | None = None
        n, d = len(robots), first.num_dofs
        # 全ロボットの関節値・ベース姿勢・可動範囲を 1 枚の連続配列にまとめる。
        # `_push()` で `robot._q = self._q[i]` のようにビュー行を差し戻すため、単体 API と値が同期する。
        self._q = np.stack([r._q for r in robots])
        self._base = np.stack([r._base for r in robots])
        self._lower = np.stack([r._lower for r in robots])
        self._upper = np.stack([r._upper for r in robots])
        self._prim_link_indices = first._prim_link_indices
        self._prim_paths = [p for r in robots for p in r._prim_paths]
        self._solver = LocalPoseSolver(first.stage, self._prim_paths)
        self._usd_writer = GeometricUsdWriter(self._layer, self._prim_paths)
        self._fabric_writer: GeometricFabricWriter | None = None
        self._usd_dirty = False
        self._usd_sync_pending = True
        self._world_dirty = False
        self._world = self._base[:, None] @ self._model.forward_kinematics(self._q, resolve_mimic=False)
        self._shape = (n, d)
        # Sublayer を付けた直後は USD -> Fabric の遅延同期で古い姿勢へ巻き戻ることがあるため、
        # 最初の数フレームは `_usd_sync_pending` と `_repush_frames` で USD 追随と Fabric 再送を行う。
        self._repush_frames = 3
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
            # 単体ロボット側で `flush_to_usd()` やリンク姿勢参照が呼ばれても、View 側の一括状態と整合させる
            robot._flush_delegate = self.flush_to_usd
            robot._world_sync_delegate = self._ensure_world
            robot.add_structure_listener(self._on_structure_changed)
        try:
            import omni.kit.app

            self._update_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
                self._on_update, name="myext.robot.geometric_newton.view"
            )
        except ImportError:
            # Kit 非起動の Pure Python 環境では更新イベント購読は不要
            self._update_subscription = None
        except Exception as exc:
            self._update_subscription = None
            if "omni::kit::IApp" not in str(exc):
                _log_warn(f"GeometricRobotView の更新イベント購読に失敗した: {exc}")
        self._push()

    # ==========================================================================
    # 鮮度検証・バックエンド設定・イベントコールバック
    # ==========================================================================

    def _on_objects_changed(self, notice, _sender) -> None:
        """View 管理下ロボット群 (`_view_managed=True`) に対する単一集約 USD 変更通知リスナー。

        1,000 台が個別に `Tf.Notice` を購読して全パスへ線形走査する代わりに、この 1 つのコールバックで
        変更パスから祖先方向へ辞書照会 (`O(階層深さ)`) し、該当ロボットのみフラグを更新する。
        """
        if self._stale_reason is not None or is_authoring() or not self._managed_robots:
            return
        for path in notice.GetResyncedPaths():
            p = str(path).rstrip("/") or "/"
            if p == "/" or p in self._ancestor_prefixes:
                self._any_managed_maybe_changed = True
                for r in self._managed_robots:
                    if p == "/" or any(r_root.startswith(p + "/") for r_root in r.root_prim_paths):
                        if r._source is not None:
                            r._maybe_changed = True
                        r._invalidate_colliders()
                continue
            cur = p
            while cur:
                matched = self._root_to_managed.get(cur)
                if matched:
                    self._any_managed_maybe_changed = True
                    for r in matched:
                        if r._source is not None:
                            r._maybe_changed = True
                        r._invalidate_colliders()
                    break
                slash = cur.rfind("/")
                if slash <= 0:
                    break
                cur = cur[:slash]

        for path in notice.GetChangedInfoOnlyPaths():
            if path.IsPropertyPath() and path.name in _COLLIDER_ATTRS:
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
        """全ロボットの USD 構造変化を確認し、1 台でも再構築されていれば `GeometricStructureChangedError` を送出する。"""
        if self._has_unmanaged_robots or self._any_managed_maybe_changed:
            self._any_managed_maybe_changed = False
            for robot in self._robots:
                robot._ensure_current()  # 外から Variant が変えられていれば、ここで再構築が走り `_stale_reason` が立つ
        if self._stale_reason is not None:
            raise GeometricStructureChangedError(f"{self._stale_reason}。GeometricRobotView を作り直す")

    @property
    def angle_unit(self) -> AngleUnit:
        return self._angle_unit

    @angle_unit.setter
    def angle_unit(self, value: AngleUnit) -> None:
        self._angle_unit = check_angle_unit(value)

    @property
    def collision_backend(self) -> CollisionBackend:
        return self._collision_backend

    @property
    def execution_mode(self) -> ExecutionMode:
        return self._execution_mode

    @property
    def fk_backend(self) -> FkBackend:
        return self._fk_backend

    @property
    def use_gpu_fabric_writer(self) -> bool:
        return self._use_gpu_fabric_writer

    @property
    def convex_meshes(self) -> bool:
        """Newton バッチ干渉判定で `UsdGeom.Mesh` を単一凸包へ変換するか (`True`=凸包 / `False`=元の三角形メッシュ)。"""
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

    @property
    def newton_scene(self) -> BatchedNewtonScene:
        """全 N 台を multi-world で扱う `BatchedNewtonScene` (初回アクセス時に遅延生成する)。"""
        from ..model.collision_filter import GeometricCollisionFilter

        self._check_fresh()
        cur_cver = self._robots[0].collider_version
        cur_gver = GeometricCollisionFilter.global_version()
        fast_token = (cur_cver, cur_gver)
        # 全フィルタ共通世代とコライダー世代が前回構築時と同一なら O(1) で即返し、
        # 256 台分の Python 走査 (`r.collision_filter` -> `_ensure_current()`) を省く。
        if self._newton_scene is not None and fast_token == getattr(self, "_newton_scene_fast_token", None):
            return self._newton_scene

        cur_fver = tuple((id(r.collision_filter), r.collision_filter.version) for r in self._robots)
        if self._newton_scene is not None and (
            cur_cver != self._newton_scene_collider_version
            or cur_fver != getattr(self, "_newton_scene_filter_versions", ())
        ):
            self._newton_scene.close()
            self._newton_scene = None
            if self._gpu_fabric_writer is not None:
                self._gpu_fabric_writer.close()
                self._gpu_fabric_writer = None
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
        """全ロボットのコライダーキャッシュと `BatchedNewtonScene` を破棄し、次の判定で最新 USD コライダーを読み直す。"""
        self._check_fresh()
        for robot in self._robots:
            robot.reload_colliders()
        if self._newton_scene is not None:
            self._newton_scene.close()
            self._newton_scene = None
        if self._gpu_fabric_writer is not None:
            self._gpu_fabric_writer.close()
            self._gpu_fabric_writer = None
        self._newton_scene_collider_version = -1

    def _use_newton_fk(self) -> bool:
        """現在の `fk_backend` 設定から、順運動学に `BatchedNewtonScene` を使うか判定する。

        ロボット台数による暗黙の切り替えは行わず、`fk_backend == "newton"` の場合のみ使用する。
        """
        return self._fk_backend == "newton"

    def _unit_scale(self, cols: np.ndarray, unit: AngleUnit | None) -> np.ndarray | None:
        unit = self._angle_unit if unit is None else check_angle_unit(unit)
        return None if unit == "rad" else np.where(self._revolute[cols], np.pi / 180.0, 1.0)

    def _on_layer_changed(self, applied: bool) -> None:
        if applied:
            self._solver.refresh()
            if self._gpu_fabric_writer is not None:
                self._gpu_fabric_writer.sync_from_solver(self._solver)
            self._usd_sync_pending = True
            self._repush_frames = 3
            self._push()

    def _on_update(self, _event) -> None:
        """USD 書き込み直後の数フレーム間、USD -> Fabric 同期による姿勢の巻き戻りを防ぐ再送コールバック。

        `use_gpu_fabric_writer=True` かつ `fk_backend="newton"` のときは CPU へ戻さず
        `GeometricGpuFabricWriter.write_body_q` で再送し、失敗時は原因を警告ログへ出力して
        通常 Fabric ライターへフォールバックする。
        """
        if self._any_managed_maybe_changed:
            try:
                self._check_fresh()
            except Exception:
                pass
        if self._repush_frames <= 0 or not self._layer.is_applied() or self._write_target == "usd":
            self._usd_sync_pending = False
            return
        if self._prim_paths:
            try:
                valid = self._robots[0].stage.GetPrimAtPath(self._prim_paths[0]).IsValid()
            except Exception:
                valid = False
            if not valid:
                # ステージ破棄または prim 削除済み (`close()` 未呼び出しのまま捨てられた)。購読を解除する
                self._update_subscription = None
                return
        self._usd_sync_pending = False
        self._repush_frames -= 1
        if self._use_gpu_fabric_writer and self._use_newton_fk():
            gpu_fab = self._gpu_fabric()
            if gpu_fab is not None:
                try:
                    ns = self.newton_scene
                    gpu_fab.write_body_q(ns.newton_state.body_q, int(ns.newton_model.body_count))
                    return
                except Exception as exc:
                    self._gpu_fabric_writer = None
                    _log_warn(f"View の GPU Fabric への書き直しに失敗した: {exc}")
        fabric = self._fabric()
        if fabric is not None:
            try:
                self._ensure_world()
                fabric.write(self._solver, self._world[:, self._prim_link_indices].reshape(-1, 4, 4))
            except Exception as exc:
                self._repush_frames = 0
                self._fabric_writer = None
                _log_warn(f"View の Fabric への書き直しに失敗した: {exc}")

    # ==========================================================================
    # ファクトリメソッド
    # ==========================================================================

    @classmethod
    def from_articulations(
        cls,
        stage: Usd.Stage,
        sources: Sequence[UsdArticulationSource | str],
        *,
        layer_options: GeometricLayerOptions | None = None,
        write_target: WriteTarget | None = None,
        apply_layer: bool = True,
        collision_backend: CollisionBackend | None = None,
        execution_mode: ExecutionMode | None = None,
        fk_backend: FkBackend | None = None,
        newton_device: str | None = None,
        convex_meshes: bool | None = None,
        auto_components: bool | None = None,
        merge_variant_components: bool | None = None,
        environment_roots: Sequence[str] | None = None,
        use_cuda_graph: bool = True,
        use_gpu_fabric_writer: bool | None = None,
    ) -> "GeometricRobotView":
        """ステージ上の同じ構造のロボット複数台から `GeometricRobotView` を構築する。

        高速化のポイント:
            - 先頭 1 台の USD Articulation を解析し、同一アセット参照・同一スケールの後続ロボットは
              `GeometricRobotModel` の `_cache` を共有したテンプレート複製で生成する。
            - `GeometricLayer` への登録・物理無効化・初期姿勢書き込みを単一の `Sdf.ChangeBlock` と
              単一の集約 `Tf.Notice` リスナーで処理し、1,000 台以上の初期構築でも `O(N^2)` 通知爆発を起こさない。
        """
        if not sources:
            raise ValueError("ロボットが 1 台も無い")
        norm_sources = [
            _normalize_view_source(
                s, auto_components=auto_components, merge_variant_components=merge_variant_components
            )
            for s in sources
        ]
        layer = GeometricLayer(stage, layer_options)
        robots = _create_view_robots(
            stage,
            norm_sources,
            layer=layer,
            collision_backend=collision_backend,
            convex_meshes=convex_meshes,
        )
        if apply_layer:
            layer.apply()
        return cls(
            robots,
            write_target=write_target,
            collision_backend=collision_backend,
            execution_mode=execution_mode,
            fk_backend=fk_backend,
            newton_device=newton_device,
            convex_meshes=convex_meshes,
            environment_roots=environment_roots,
            use_cuda_graph=use_cuda_graph,
            use_gpu_fabric_writer=use_gpu_fabric_writer,
        )

    @profile_zone("GeometricRobotView.with_articulations")
    def with_articulations(
        self,
        sources: Sequence[UsdArticulationSource | str],
        *,
        auto_components: bool | None = None,
        merge_variant_components: bool | None = None,
    ) -> "GeometricRobotView":
        """既存の共有 `GeometricLayer` と継続ロボットの関節状態を維持したまま、台数を増減 (`+N` / `-N`) または再配置した新しい `GeometricRobotView` を返す。

        設計上の意図:
            - ステージ上の台数限界を試す際、全ロボットと Sublayer を毎回破棄してゼロから再読込すると、
              既存 M 台分の USD コンポジションと Sublayer 書き込みが無駄に繰り返される。
            - このメソッドは `sources` に残っている既存ロボットインスタンスと Sublayer 上書きをそのまま再利用し、
              減った台数分だけを `layer.unregister_many()` で一括削除、増えた台数分だけをテンプレート複製 +
              `layer.register_many()` で一括追記し、全ロボットの最新ルート姿勢 (`_base`) を 1 回の `XformCache` で更新する。
            - 呼び出し元の古い View インスタンスは安全のため失効状態になり、戻り値の新しい View が管理を引き継ぐ。
        """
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

        # 既存ロボットを単一ルートパスで索引化する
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

        # 呼び出し側が先にステージから削除したロボット (`removed_robots`) に対して `_ensure_current()` を走らせないよう、
        # 継続利用する `kept_robots` のみ構造変化を検査する。
        kept_robots = [r for r in ordered_slots if r is not None]
        if self._has_unmanaged_robots or self._any_managed_maybe_changed:
            self._any_managed_maybe_changed = False
            for r in kept_robots:
                r._ensure_current()
            if self._stale_reason is not None:
                raise GeometricStructureChangedError(f"{self._stale_reason}。GeometricRobotView を作り直す")

        # 旧 View の購読・GPU ライター・BatchedNewtonScene を切り離す (`self._layer` は外さない)
        self._update_subscription = None
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None
        self._layer.remove_listener(self._on_layer_changed)
        if self._gpu_fabric_writer is not None:
            self._gpu_fabric_writer.close()
            self._gpu_fabric_writer = None
        if self._newton_scene is not None:
            self._newton_scene.close()
            self._newton_scene = None
        for r in self._robots:
            r._flush_delegate = None
            r._world_sync_delegate = None
            r.remove_structure_listener(self._on_structure_changed)
        self._stale_reason = "with_articulations により新しい GeometricRobotView へ引き継がれた"

        # 削減されたロボットの Sublayer 上書きを 1 回の Sdf.ChangeBlock で一括解除して close する
        removed_robots = [
            r for r in self._robots if not (len(r.root_prim_paths) == 1 and r.root_prim_paths[0].rstrip("/") in kept_roots)
        ]
        if removed_robots:
            removed_tokens = [r._layer_token for r in removed_robots if r._layer_token >= 0]
            self._layer.unregister_many(removed_tokens)
            for r in removed_robots:
                r._layer_token = -1
                r.close(remove_layer=False)

        # 継続ロボットの根リンク姿勢 (`_base`) を最新のステージ配置 (グリッド再整列後など) から一括更新する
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

        # 追加されたロボットのみテンプレート複製 + `layer.register_many` で一括生成する
        if missing_sources:
            tmpl_robot = kept_robots[0] if kept_robots else None
            added_robots = _create_view_robots(
                stage,
                missing_sources,
                layer=self._layer,
                collision_backend=self._collision_backend,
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
            write_target=self._write_target,
            angle_unit=self._angle_unit,
            collision_backend=self._collision_backend,
            execution_mode=self._execution_mode,
            fk_backend=self._fk_backend,
            newton_device=self._newton_device,
            convex_meshes=self._convex_meshes,
            environment_roots=self._environment_roots,
            use_cuda_graph=self._use_cuda_graph,
            use_gpu_fabric_writer=self._use_gpu_fabric_writer,
        )

    # ==========================================================================
    # 名前・個数・インデックス照会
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
    # 関節値の一括読み書き
    # ==========================================================================

    def _rows_cols(self, indices, dof_indices) -> tuple[np.ndarray, np.ndarray]:
        rows = _as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        cols = _as_indices(None if dof_indices is None else _np(dof_indices).astype(int), self.num_dofs)
        return rows, cols

    @profile_zone("GeometricRobotView.set_dof_positions")
    def set_dof_positions(self, positions, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> None:
        """全台 (または `indices` で指定した台) の関節値を一括設定し、FK と書き込みを実行する。

        `positions` は `(len(rows), len(cols))` または 1 行 `(len(cols),)` (全台へブロードキャスト)。
        可動範囲外の値は切り詰められ、その後 `model.resolve_mimic(self._q)` で従動軸が参照軸から計算される。
        """
        self._check_fresh()
        rows, cols = self._rows_cols(indices, dof_indices)
        values = np.broadcast_to(_np(positions).reshape(-1, len(cols)), (len(rows), len(cols)))
        scale = self._unit_scale(cols, unit)
        if scale is not None:
            values = values * scale
        self._q[np.ix_(rows, cols)] = np.clip(values, self._lower[np.ix_(rows, cols)], self._upper[np.ix_(rows, cols)])
        # mimic の従動軸をこの場で解決しておくため、下流の `eval_fk_batch` / `check_collisions_batch` は
        # `resolve_mimic=False` を渡して二重計算を省ける。
        self._q[:] = self._model.resolve_mimic(self._q)
        self._push()

    def get_dof_positions(self, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> wp.array:
        self._check_fresh()
        rows, cols = self._rows_cols(indices, dof_indices)
        q = self._q[np.ix_(rows, cols)]
        scale = self._unit_scale(cols, unit)
        return wp.array((q if scale is None else q / scale).astype(np.float32), dtype=wp.float32, device="cpu")

    def set_dof_position_targets(self, positions, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> None:
        """`Articulation` 互換の別名。Drive を持たないため `set_dof_positions` と同義。"""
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

    # ==========================================================================
    # 姿勢の一括読み書き
    # ==========================================================================

    def get_world_poses(self, *, indices=None) -> tuple[wp.array, wp.array]:
        """各ロボットの根リンクのワールド姿勢 `(位置 (N, 3), 四元数 (N, 4) = (w, x, y, z))` を返す。"""
        self._check_fresh()
        rows = _as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        base = self._base[rows]
        return (
            wp.array(base[:, :3, 3].astype(np.float32), dtype=wp.float32, device="cpu"),
            wp.array(tf.matrix_to_quat(base[:, :3, :3]).astype(np.float32), dtype=wp.float32, device="cpu"),
        )

    def set_world_poses(self, positions=None, orientations=None, *, indices=None) -> None:
        """各ロボットの根リンクのワールド姿勢を更新し、FK と書き込みを実行する。`orientations` は `(w, x, y, z)`。"""
        self._check_fresh()
        rows = _as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        if positions is not None:
            self._base[rows, :3, 3] = np.broadcast_to(_np(positions).reshape(-1, 3), (len(rows), 3))
        if orientations is not None:
            self._base[rows, :3, :3] = tf.quat_to_matrix(np.broadcast_to(_np(orientations).reshape(-1, 4), (len(rows), 4)))
        self._push()

    def _ensure_world(self) -> None:
        """GPU 順運動学で遅延していた CPU 側 `self._world` の読み戻しを必要時だけ実行し、各ロボットへ共有する。"""
        if not self._world_dirty:
            return
        if self._newton_scene is not None and self._use_newton_fk():
            self._world = self._newton_scene.read_world_matrices()
        else:
            self._world = self._base[:, None] @ self._model.forward_kinematics(self._q, resolve_mimic=False)
        for i, robot in enumerate(self._robots):
            robot._world = self._world[i]
            robot._world_dirty = False
        self._world_dirty = False

    def get_link_world_poses(self, *, indices=None, link_indices=None) -> tuple[wp.array, wp.array]:
        """各リンクのワールド姿勢 `(位置 (N, L, 3), 四元数 (N, L, 4) = (w, x, y, z))`。`Articulation` には無い拡張メソッド。"""
        self._check_fresh()
        self._ensure_world()
        rows = _as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        cols = _as_indices(None if link_indices is None else _np(link_indices).astype(int), self.num_links)
        world = self._world[np.ix_(rows, cols)]
        return (
            wp.array(world[..., :3, 3].astype(np.float32), dtype=wp.float32, device="cpu"),
            wp.array(tf.matrix_to_quat(world[..., :3, :3]).astype(np.float32), dtype=wp.float32, device="cpu"),
        )

    def get_link_world_matrices(self) -> np.ndarray:
        """全台・全リンクのワールド姿勢 `(N, num_links, 4, 4)` (列ベクトル形式・スケール抜き・倍精度 NumPy)。"""
        self._check_fresh()
        self._ensure_world()
        return self._world.copy()

    # ==========================================================================
    # バッチ干渉チェック・クリアランス (Newton multi-world GPU)
    # ==========================================================================

    def sync_environment(self, *, use_fabric: bool | str = "auto") -> None:
        """共有環境障害物 (`world=-1`) の姿勢を `BatchedNewtonScene` へ同期する。

        `use_fabric="auto"` の挙動は `BatchedNewtonScene.sync_environment` と同一
        (Play=ON 中の有効な `RigidBodyAPI` 障害物のみ Fabric、静的障害物・Stop 中は USD `XformCache`)。
        """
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
        """全 N 台分の干渉を Newton GPU バッチ (multi-world + 共有環境) で 1 回にまとめて判定する (0 フレーム遅延)。

        `self._q` は `set_dof_positions` で mimic 解決済みのため `resolve_mimic=False` で渡す。
        """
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
        """全 N 台分について `max_distance` [m] 以内の組と符号付き距離 (`separation`) を近い順で返す。"""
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

    # ==========================================================================
    # 書き込み・フラッシュ・終了処理
    # ==========================================================================

    def _gpu_fabric(self) -> GeometricGpuFabricWriter | None:
        if not self._use_gpu_fabric_writer or self._gpu_fabric_failed or not self._prim_paths:
            return None
        if self._gpu_fabric_writer is None:
            try:
                ns = self.newton_scene
                self._gpu_fabric_writer = GeometricGpuFabricWriter(
                    self._robots[0].stage,
                    self._prim_paths,
                    ns.prim_body_indices,
                    solver=self._solver,
                    device=ns.device,
                )
            except Exception as exc:
                self._gpu_fabric_failed = True
                _log_warn(f"View で GPU Fabric 直接書き込みを使えないので通常 Fabric ライターに切替: {exc}")
        return self._gpu_fabric_writer

    @profile_zone("GeometricRobotView._push")
    def _push(self) -> None:
        """全台の FK を評価し、各ロボットのキャッシュを揃えたうえで `write_target` へ一括書き込みする。

        `execution_mode="gpu_batch"` かつ定常の `write_target="fabric"` では `eval_fk_batch(..., return_matrices=False)` で
        GPU 上の `state.body_q` のみを更新して `GeometricGpuFabricWriter` へ直接流し、CPU 側 `self._world` の
        読み戻しを `get_link_world_matrices()` や `flush_to_usd()` の呼び出し時まで遅延させる。
        """
        use_newton = self._use_newton_fk()
        if (
            use_newton
            and self._layer.is_applied()
            and self._prim_paths
            and self._write_target == "fabric"
            and not self._usd_sync_pending
        ):
            gpu_fab = self._gpu_fabric()
            if gpu_fab is not None:
                ns = self.newton_scene
                ns.eval_fk_batch(self._q, self._base, resolve_mimic=False, return_matrices=False)
                self._world_dirty = True
                self._usd_dirty = True
                for i, robot in enumerate(self._robots):
                    robot._q, robot._base = self._q[i], self._base[i]
                    robot._world_dirty = True
                    robot._usd_dirty = False
                gpu_fab.write_body_q(ns.newton_state.body_q, int(ns.newton_model.body_count))
                return

        if use_newton:
            ns = self.newton_scene
            self._world = ns.eval_fk_batch(self._q, self._base, resolve_mimic=False, return_matrices=True)
            assert self._world is not None
        else:
            self._world = self._base[:, None] @ self._model.forward_kinematics(self._q, resolve_mimic=False)
        self._world_dirty = False
        # 各ロボットが保持する状態を View のスライスへ差し替える (代入のみで再計算・個別書き込みはしない)
        for i, robot in enumerate(self._robots):
            robot._q, robot._base, robot._world = self._q[i], self._base[i], self._world[i]
            robot._world_dirty = False
            robot._usd_dirty = False
        if not self._layer.is_applied() or not self._prim_paths:
            return
        world = self._world[:, self._prim_link_indices].reshape(-1, 4, 4)
        gpu_fab = self._gpu_fabric() if (use_newton and self._write_target in ("fabric", "both")) else None
        fabric = None if gpu_fab is not None else (self._fabric() if self._write_target in ("fabric", "both") else None)
        if self._write_target in ("usd", "both") or self._usd_sync_pending or (gpu_fab is None and fabric is None):
            self._usd_writer.write(self._solver, world)
            self._usd_dirty = False
            if (gpu_fab is not None or fabric is not None) and self._write_target in ("usd", "both"):
                self._repush_frames = 2
                self._usd_sync_pending = True
        else:
            self._usd_dirty = True
        if gpu_fab is not None:
            ns = self.newton_scene
            gpu_fab.write_body_q(ns.newton_state.body_q, int(ns.newton_model.body_count))
        elif fabric is not None:
            fabric.write(self._solver, world)

    def _fabric(self) -> GeometricFabricWriter | None:
        if self._fabric_writer is None:
            try:
                self._fabric_writer = GeometricFabricWriter(self._robots[0].stage, self._prim_paths)
            except Exception as exc:
                self._write_target = "usd"
                _log_warn(f"View で Fabric に書けないので USD に書く: {exc}")
        return self._fabric_writer

    @profile_zone("GeometricRobotView.flush_to_usd")
    def flush_to_usd(self) -> bool:
        """Fabric にのみ書いてある全台の姿勢を USD Sublayer へ一括書き出しする。

        `collision_backend="newton"` の `check_collisions_batch` では不要。
        PhysX バックエンド (`collision_backend="physx"`) や USD を直接読む外部処理の前に呼ぶ。
        """
        if self._stale_reason is not None or not self._usd_dirty or not self._layer.is_applied():
            return False
        self._ensure_world()
        self._usd_writer.write(self._solver, self._world[:, self._prim_link_indices].reshape(-1, 4, 4))
        self._usd_dirty = False
        # USD 書き込み直後の 1 フレーム目で USD -> Fabric 遅延同期が古い姿勢へ戻すのを防ぐため、
        # 同フレーム内の直後更新を USD にも追随させつつ 2 フレーム間は Fabric 再送を行う。
        self._usd_sync_pending = True
        self._repush_frames = 2
        return True

    def close(self, *, remove_layer: bool = True) -> None:
        """購読・GPU ライター・Newton バッチシーン・各ロボットを解放する。

        `remove_layer=True` (既定) なら共有 `GeometricLayer` をステージから外して元の構成へ戻す。
        """
        self._update_subscription = None
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None
        self._layer.remove_listener(self._on_layer_changed)
        if self._gpu_fabric_writer is not None:
            self._gpu_fabric_writer.close()
            self._gpu_fabric_writer = None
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
