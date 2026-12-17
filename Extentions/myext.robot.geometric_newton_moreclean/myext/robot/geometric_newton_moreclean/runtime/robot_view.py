"""GeometricRobotView: 同一運動学構造のロボット複数台を一括駆動・一括干渉判定するビュー (パイプライン分離版)。

このモジュールの役割:
    強化学習・軌道サンプリング・群制御などで同一ロボット N 台 (数台〜1,000 台) を同時に扱うとき、
    `GeometricRobot` を N 回ループで呼ぶ代わりに、全 N 台の関節角 `_q (N, D)` とベース姿勢 `_base (N, 4, 4)` を
    1 枚の連続配列として一括処理するクラスを提供する。

高速化のための 3 つの設計意図 (コードを読む前に押さえる要点):
    1. テンプレート複製 (`_create_view_robots` / `_pure_root_composition_fingerprint`):
       同じロボット USD を 1,000 台並べるシーンで `read_articulation()` (USD 全 prim 走査) を 1,000 回繰り返すと
       ロードだけで数十秒かかる。そのため 1 台目を読み取った結果を「テンプレート」として記憶し、2 台目以降は
       ルート prim の参照先・Variant 選択 (`_pure_root_composition_fingerprint`) とスケールが 1 台目と同一であることを
       確認したうえで、メモリ上のパス文字列置換 (`clone_with_prim_prefix`) だけで瞬時に複製する。
    2. 通知と Sublayer 登録の一括化 (`_view_managed=True`, `register_many`):
       各単体ロボットが個別に `Tf.Notice` リスナーや `Sdf.ChangeBlock` を持つと `O(N^2)` で破綻するため、
       View 管理下のロボットでは個別リスナーを止め、View 自身が持つ 1 個の `ObjectsChanged` リスナーと
       プレフィックス辞書 (`_root_to_managed`) で該当ロボットへ `O(階層深さ)` で振り分ける。
    3. パイプラインと multi-world GPU 衝突空間の分離:
       順運動学とステージ一括書き込みは `BatchExecutionPipeline` (`execution_pipeline.py`) が担当し、
       全 N 台独立ワールド＋共有環境障害物の GPU 一括干渉判定は `BatchedNewtonScene` (`CUDA Graph` 録画済み) が担当する。
"""

from __future__ import annotations

import dataclasses
from typing import Any, Sequence

import numpy as np
import warp as wp
from pxr import Tf, Usd, UsdGeom

from ..collision.newton_batched import BatchedNewtonScene
from ..collision.types import CollisionScope, GeometricCollisionPair, PairFilter
from ..model import AngleUnit, GeometricRobotModel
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
from .dof_input_normalizer import (
    as_indices,
    compute_unit_scale,
    log_warn,
    subscribe_kit_update,
    validate_angle_unit,
)
from .execution_pipeline import BatchExecutionPipeline, PipelineKind, create_batch_pipeline
from .robot import GeometricRobot
from .robot_part_handles import GeometricStructureChangedError
from .usd_structure_watcher import COLLIDER_ATTRS, compute_structure_signature

__all__ = ["GeometricRobotView"]


# ==============================================================================
# 内部テンプレート複製ヘルパー (大台数ロード時に USD 走査を 1 台分に抑える仕組み)
# ==============================================================================


def _np(value) -> np.ndarray:
    """Warp `wp.array` または数値シーケンスを CPU `float` の NumPy 配列へ統一変換する。"""
    return value.numpy() if isinstance(value, wp.array) else np.asarray(value, dtype=float)


def _normalize_view_source(
    source: UsdArticulationSource | str,
    *,
    auto_components: bool | None,
    merge_variant_components: bool | None,
) -> UsdArticulationSource:
    """文字列パスまたは `UsdArticulationSource` を、設定解決済みの `UsdArticulationSource` へ正規化する。"""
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
    """1 台目の prim パス接頭辞 `old_prefix` (例: `"/World/UR_0"`) を i 台目の `new_prefix` (`"/World/UR_i"`) へ置換する。"""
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
    """1 台目の `UsdRobotInfo` 内の全 prim パスを、USD を再走査せずに文字列接頭辞の差し替えだけで i 台目用へ複製する。"""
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
    """1 台目の構造指紋タプル `(variants, joints, bodies)` 内のパス接頭辞を i 台目用へ置換する。"""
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
    """`root_path` が「子 prim への個別ローカル上書きを持たない純粋な参照インスタンス」かを判定し、その構成指紋を返す。

    なぜ `len(ps.nameChildren) > 0` のときに `None` (テンプレート複製不可) を返すのか:
        もしステージ側レイヤーで `/World/UR_3/wrist_3_link` のように特定の子 prim へ個別の上書き (関節軸変更や
        子 Variant 変更など) が書かれていた場合、1 台目のモデルを単純コピーするとその個別差分を見落としてしまう。
        逆に `nameChildren` が空で、ルート prim の `references` / `payloads` / `variantSelections` 等が 1 台目と完全一致
        していれば、配下の展開結果は 1 台目と数学的に 100% 同一構造であると保証できるため、安全に高速複製できる。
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


@dataclasses.dataclass(frozen=True)
class _RobotCloneTemplate:
    """同一アセットを並べる大台数 View で、1 台目の USD 読取結果を 2 台目以降へパス置換複製するためのテンプレート情報。

    なぜ 9 個の属性を 1 つの不変データクラスにまとめるか:
        旧コードでは 9 個の `nonlocal tmpl_*` 変数が個別に `Optional` で散らばり、複製判定の `if` 文が 18 行に膨らんでいた。
        テンプレートとして成立する条件を `try_capture()` に閉じ込め、成立したときだけ `_RobotCloneTemplate` インスタンスを
        返すことで、複製側の判定と処理の見通しを明快にする。
    """

    root_path: str  # テンプレート元ロボットのルート prim パス (例: "/World/UR_0")
    source: UsdArticulationSource  # テンプレート元の読取設定
    model: GeometricRobotModel  # テンプレート元の運動学モデル
    info: UsdRobotInfo  # テンプレート元の USD メタ情報
    signature: tuple  # テンプレート元の構造指紋タプル
    composition_fp: tuple  # ルート prim の参照・Variant 構成指紋
    root_scale: np.ndarray  # ルートリンクのワールド拡大縮小率 (3,)
    root_link_suffix: str  # ルート prim から根リンク prim までの相対パス接尾辞 (例: "/base_link")
    root_has_own_comp_name: bool  # ルート prim 名自身が自動構成要素名になっているか

    @classmethod
    def try_capture(
        cls,
        stage: Usd.Stage,
        non_marker_layers: list,
        xc: UsdGeom.XformCache,
        robot: GeometricRobot,
    ) -> "_RobotCloneTemplate | None":
        """`robot` が純粋な単一ルート参照ロボットであれば複製用テンプレートを生成し、特殊構成なら `None` を返す。"""
        src, inf, mdl = robot._source, robot._info, robot._model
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
            return None
        r0 = src.root_prim_path.rstrip("/")
        if inf.root_prim_paths != [r0]:
            return None
        r0_slash = r0 + "/"
        all_paths = [*inf.articulation_root_paths, *inf.joint_prim_paths, *inf.link_prim_paths.values()]
        if not all(p == r0 or p.startswith(r0_slash) for p in all_paths):
            return None
        rl_path = inf.link_prim_paths.get(mdl.root_link)
        if not rl_path or not (rl_path == r0 or rl_path.startswith(r0_slash)):
            return None
        fp = _pure_root_composition_fingerprint(stage, non_marker_layers, r0)
        if fp is None:
            return None
        rl_prim = stage.GetPrimAtPath(rl_path)
        if not rl_prim or not rl_prim.IsValid():
            return None
        _, scale0 = split_scale(_usd_mat_to_np(xc.GetLocalToWorldTransform(rl_prim)))
        r0_prim = stage.GetPrimAtPath(r0)
        ns_attr = r0_prim.GetAttribute("isaac:namespace") if r0_prim else None
        ns_val = ns_attr.Get() if ns_attr else None
        has_ns = isinstance(ns_val, str) and bool(ns_val.strip())
        r0_name = r0.rsplit("/", 1)[-1]
        sig = (
            robot._watcher.signature
            if robot._watcher.signature is not None
            else compute_structure_signature(stage, robot.root_prim_paths)
        )
        return cls(
            root_path=r0,
            source=src,
            model=mdl,
            info=inf,
            signature=sig,
            composition_fp=fp,
            root_scale=scale0,
            root_link_suffix=rl_path[len(r0) :],
            root_has_own_comp_name=(not has_ns) and (inf.component_prim_paths.get(r0_name) == [r0]),
        )

    def match_root_base(
        self,
        stage: Usd.Stage,
        non_marker_layers: list,
        xc: UsdGeom.XformCache,
        src: UsdArticulationSource,
    ) -> tuple[str, np.ndarray] | None:
        """`src` がこのテンプレートと同一構造・同一スケールなら `(正規化 root_path, 根リンク初期ワールド剛体行列)` を返す。"""
        if not isinstance(src.root_prim_path, str):
            return None
        root_i = src.root_prim_path.rstrip("/")
        if (
            not root_i
            or src.components is not None
            or src.extra_joint_paths
            or src.ignore_joint_paths
            or src.auto_components != self.source.auto_components
            or src.merge_variant_components != self.source.merge_variant_components
            or src.dof_order != self.source.dof_order
            or src.unsupported_joints != self.source.unsupported_joints
            or src.world_joints != self.source.world_joints
            or _pure_root_composition_fingerprint(stage, non_marker_layers, root_i) != self.composition_fp
        ):
            return None
        rl_i = stage.GetPrimAtPath(root_i + self.root_link_suffix)
        if not rl_i or not rl_i.IsValid():
            return None
        base_cand, scale_i = split_scale(_usd_mat_to_np(xc.GetLocalToWorldTransform(rl_i)))
        if not np.allclose(scale_i, self.root_scale, atol=1e-9):
            return None
        return root_i, base_cand

    def instantiate_clone(
        self,
        stage: Usd.Stage,
        src: UsdArticulationSource,
        root_i: str,
        base_i: np.ndarray,
        *,
        layer: GeometricLayer,
        convex_meshes: bool | None,
    ) -> GeometricRobot:
        """USD の子 prim 走査を行わず、パス接頭辞の文字列置換だけで新しい `GeometricRobot` を生成する。"""
        old_rname = self.root_path.rsplit("/", 1)[-1]
        new_rname = root_i.rsplit("/", 1)[-1]
        rename_comp = (old_rname, new_rname) if (self.root_has_own_comp_name and old_rname != new_rname) else None
        new_mname = src.name if src.name is not None else new_rname
        model_i = self.model.clone_with_prim_prefix(
            self.root_path, root_i, new_name=new_mname, rename_component=rename_comp
        )
        info_i = _remap_usd_robot_info(self.info, self.root_path, root_i, rename_component=rename_comp)
        sig_i = _remap_signature(self.signature, self.root_path, root_i)
        return GeometricRobot(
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


def _create_view_robots(
    stage: Usd.Stage,
    norm_sources: Sequence[UsdArticulationSource],
    *,
    layer: GeometricLayer,
    convex_meshes: bool | None,
    template_robot: GeometricRobot | None = None,
) -> list[GeometricRobot]:
    """View 配下の `GeometricRobot` 群を生成し、`GeometricLayer.register_many()` で 1 回で一括登録して返す。

    同一アセット参照かつ同一スケールの 2 台目以降は、最初に読み取った 1 台目 (または `template_robot`) の
    `_RobotCloneTemplate` からパス文字列置換のみで複製することで、大台数生成時の USD 走査コストを激減させる。
    """
    if not norm_sources:
        return []
    marker_layers = _marker_layers(stage)
    non_marker_layers = [
        lyr for lyr in stage.GetLayerStack(includeSessionLayers=True) if lyr.identifier not in marker_layers
    ]
    xc = UsdGeom.XformCache(Usd.TimeCode.Default())

    tmpl: _RobotCloneTemplate | None = (
        _RobotCloneTemplate.try_capture(stage, non_marker_layers, xc, template_robot)
        if template_robot is not None
        else None
    )

    robots: list[GeometricRobot] = []
    for src in norm_sources:
        matched = tmpl.match_root_base(stage, non_marker_layers, xc, src) if tmpl is not None else None
        if tmpl is not None and matched is not None:
            root_i, base_i = matched
            robot = tmpl.instantiate_clone(stage, src, root_i, base_i, layer=layer, convex_meshes=convex_meshes)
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
            if tmpl is None:
                tmpl = _RobotCloneTemplate.try_capture(stage, non_marker_layers, xc, robot)
        robots.append(robot)

    # 全台分の物理無効化対象パスを 1 回で `GeometricLayer` へ一括登録する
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

        # 全 N 台分の関節値・ベース姿勢・可動範囲を連続したバッチ NumPy 配列へ束ねる
        # _q: shape (N, num_dofs), _base: shape (N, 4, 4), _world: shape (N, num_links, 4, 4)
        self._q = np.stack([r._q for r in robots])
        self._base = np.stack([r._base for r in robots])
        self._lower = np.stack([r._lower for r in robots])
        self._upper = np.stack([r._upper for r in robots])
        self._prim_link_indices = first.prim_link_indices
        # 全 N 台分の書き込み対象リンク prim パスを 1 列に並べ、単一の `LocalPoseSolver` とライターで一括更新できるようにする
        self._prim_paths = [p for r in robots for p in r._prim_paths]
        self._solver = LocalPoseSolver(first.stage, self._prim_paths)
        self._usd_writer = GeometricUsdWriter(self._layer, self._prim_paths)
        self._world_dirty = False
        self._world = self._base[:, None] @ self._model.forward_kinematics(self._q, resolve_mimic=False)

        # N 台それぞれに `Usd.Notice.ObjectsChanged` リスナーを持たせる代わりに、View が 1 つだけ購読し、
        # パス辞書 `_root_to_managed` と親階層集合 `_ancestor_prefixes` で変更対象のロボットを `O(階層深さ)` で特定する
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
        # 配下の単体ロボットに対して `flush_to_usd()` や `get_link_world_matrices()` が直接呼ばれた場合も、
        # View 側の一括フラッシュ・一括 GPU 読み戻しへ合流するようデリゲートを設定する
        for robot in self._robots:
            robot._flush_delegate = self.flush_to_usd
            robot._world_sync_delegate = self._ensure_world
            robot.add_structure_listener(self._on_structure_changed)
        self._update_subscription = subscribe_kit_update(
            self._on_update, "myext.robot.geometric_newton_moreclean.view"
        )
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
        """ステージ上の同一構造 USD Articulation 群から共有 `GeometricLayer` 付きの `GeometricRobotView` を一括構築する。"""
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
        """新しい対象ロボット一覧 `sources` に合わせて台数を増減させた新しい `GeometricRobotView` を返す。

        なぜ最初から `from_articulations()` で全作り直ししないのか:
            1. 引き続き残るロボットの現在の関節角度 `_q` や `collision_filter` (`ignore_touching_pairs()` 結果) を維持できる。
            2. 共有 `GeometricLayer` を外さずに、減った台数だけを `unregister_many()` で一括削除し、
               増えた台数だけを生き残りロボットをテンプレートとして高速複製・`register_many()` で追記できる。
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

        # Step 1: 既存のロボットをルート prim パスで引ける辞書にし、新リストのどのスロットが再利用できるか仕分ける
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

        # Step 2: 旧 View の購読・GPU リソースを閉じ、旧 View への誤アクセスには例外が出るよう `_stale_reason` を記録する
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

        # Step 3: 新リストに含まれなくなった余剰ロボットを 1 回の `unregister_many()` で Sublayer から一括解除する
        removed_robots = [
            r for r in self._robots if not (len(r.root_prim_paths) == 1 and r.root_prim_paths[0].rstrip("/") in kept_roots)
        ]
        if removed_robots:
            removed_tokens = [r._layer_token for r in removed_robots if r._layer_token >= 0]
            self._layer.unregister_many(removed_tokens)
            for r in removed_robots:
                r._layer_token = -1
                r.close(remove_layer=False)

        # Step 4: 継続ロボットのルート位置が外部で動かされていた場合に備えて `_base` 姿勢を再取得する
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

        # Step 5: 新規追加分のロボットだけを、継続ロボットをテンプレートに使って高速生成する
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
        """View 全体で共有する単一の USD 変更通知ハンドラ。変更パスから親をたどって該当ロボットだけに dirty を立てる。"""
        if self._stale_reason is not None or is_authoring() or not self._managed_robots:
            return
        for path in notice.GetResyncedPaths():
            p = str(path).rstrip("/") or "/"
            # `/World` など複数ロボットを束ねる上位親 Xform が再同期された場合は配下の管理ロボットすべてへ伝播する
            if p == "/" or p in self._ancestor_prefixes:
                self._any_managed_maybe_changed = True
                for r in self._managed_robots:
                    if p == "/" or any(r_root.startswith(p + "/") for r_root in r.root_prim_paths):
                        if r._source is not None:
                            r._watcher.maybe_changed = True
                        r._invalidate_colliders()
                continue
            # 個別ロボット配下のパスが変更された場合は `/` 区切りで親へ遡り、`O(階層深さ)` で担当ロボットを引く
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
        """配下の 1 台でも個別 VariantSet 切替で DOF 構造が変わったら、均一構造前提の View を失効させて各個体を単体管理へ戻す。"""
        self._stale_reason = f"中のロボットが作り直された(DOF {len(old_names)} -> {len(new_names)})"
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None
        for robot in self._robots:
            robot._flush_delegate = None
            robot._world_sync_delegate = None
            robot._promote_to_standalone()

    def _check_fresh(self) -> None:
        """保留中の USD 変更があれば各ロボットの構造指紋を確認し、View が失効していれば `GeometricStructureChangedError` を送出する。"""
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
        """全 N 台分の multi-world GPU コリジョン空間 `BatchedNewtonScene` を返し、コライダーや除外ペアが変わっていれば再構築する。

        なぜ `fast_token = (cur_cver, cur_gver)` の 2 整数比較を先頭に入れるのか:
            1,000 台のループで毎フレーム `[r.collision_filter.version for r in self._robots]` を走査すると Python ループ負荷が無視できない。
            `GeometricCollisionFilter.global_version()` はプロセス内のどのフィルタが 1 回でも変更されたときだけ進む単一カウンタなので、
            `fast_token` が一致している定常フレームでは `O(1)` (タプル比較 1 回) で即座に既存シーンを返せる。
        """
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
        """Kit の 1 フレーム更新ごとに呼ばれ、ステージ破棄検知・構造整合チェック・Fabric 巻き戻り防止再送を行う。"""
        if self._stale_reason is not None:
            self._update_subscription = None
            return
        if self._prim_paths and not self._robots[0].stage.GetPrimAtPath(self._prim_paths[0]).IsValid():
            self._update_subscription = None
            return
        if self._any_managed_maybe_changed:
            self._check_fresh()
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
        """対象ロボット番号 `indices` と対象軸番号 `dof_indices` を `(行番号配列 rows, 列番号配列 cols)` へ変換する。"""
        rows = as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        cols = as_indices(None if dof_indices is None else _np(dof_indices).astype(int), self.num_dofs)
        return rows, cols

    @profile_zone("GeometricRobotView.set_dof_positions")
    def set_dof_positions(self, positions, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> None:
        """全 N 台 (または `indices` 部分集合) の関節値 `positions` `(len(rows), len(cols))` を一括更新し、ステージへ反映する。"""
        self._check_fresh()
        rows, cols = self._rows_cols(indices, dof_indices)
        values = np.broadcast_to(_np(positions).reshape(-1, len(cols)), (len(rows), len(cols)))
        scale = self._unit_scale(cols, unit)
        if scale is not None:
            values = values * scale
        # `np.ix_(rows, cols)` で対象ロボット×対象軸の 2 次元部分行列を切り出して可動範囲でクランプし、全ロボットの mimic を一括解決する
        self._q[np.ix_(rows, cols)] = np.clip(values, self._lower[np.ix_(rows, cols)], self._upper[np.ix_(rows, cols)])
        self._q[:] = self._model.resolve_mimic(self._q)
        self._pipeline.push(self)

    def get_dof_positions(self, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> wp.array:
        """対象ロボット×対象軸の現在関節値を CPU 上の `wp.array` (`dtype=wp.float32`, `shape: (len(rows), len(cols))`) で返す。"""
        self._check_fresh()
        rows, cols = self._rows_cols(indices, dof_indices)
        q = self._q[np.ix_(rows, cols)]
        scale = self._unit_scale(cols, unit)
        return wp.array((q if scale is None else q / scale).astype(np.float32), dtype=wp.float32, device="cpu")

    def set_dof_position_targets(self, positions, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> None:
        """Isaac Sim 標準 `ArticulationView` 互換の別名メソッド (幾何モードでは目標値＝即時姿勢のため `set_dof_positions` と同一)。"""
        self.set_dof_positions(positions, indices=indices, dof_indices=dof_indices, unit=unit)

    def get_dof_position_targets(self, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> wp.array:
        """Isaac Sim 標準 `ArticulationView` 互換の別名メソッド (`get_dof_positions` と同一)。"""
        return self.get_dof_positions(indices=indices, dof_indices=dof_indices, unit=unit)

    def get_dof_limits(self, *, indices=None, dof_indices=None, unit: AngleUnit | None = None) -> tuple[wp.array, wp.array]:
        """対象ロボット×対象軸の可動範囲 `(下限 wp.array, 上限 wp.array)` を返す。"""
        self._check_fresh()
        rows, cols = self._rows_cols(indices, dof_indices)
        scale = self._unit_scale(cols, unit)
        factor = 1.0 if scale is None else scale
        lower = wp.array((self._lower[np.ix_(rows, cols)] / factor).astype(np.float32), dtype=wp.float32, device="cpu")
        upper = wp.array((self._upper[np.ix_(rows, cols)] / factor).astype(np.float32), dtype=wp.float32, device="cpu")
        return lower, upper

    def get_world_poses(self, *, indices=None) -> tuple[wp.array, wp.array]:
        """各ロボットの根リンクのワールド姿勢 `(位置 (M, 3), 四元数 (w,x,y,z) (M, 4))` を `wp.array` で返す。"""
        self._check_fresh()
        rows = as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        base = self._base[rows]
        return (
            wp.array(base[:, :3, 3].astype(np.float32), dtype=wp.float32, device="cpu"),
            wp.array(tf.matrix_to_quat(base[:, :3, :3]).astype(np.float32), dtype=wp.float32, device="cpu"),
        )

    def set_world_poses(self, positions=None, orientations=None, *, indices=None) -> None:
        """各ロボットの根リンクのワールド位置 `(M, 3)`・四元数 `(w,x,y,z) (M, 4)` を一括更新し、ステージへ反映する。"""
        self._check_fresh()
        rows = as_indices(None if indices is None else _np(indices).astype(int), len(self._robots))
        if positions is not None:
            self._base[rows, :3, 3] = np.broadcast_to(_np(positions).reshape(-1, 3), (len(rows), 3))
        if orientations is not None:
            self._base[rows, :3, :3] = tf.quat_to_matrix(np.broadcast_to(_np(orientations).reshape(-1, 4), (len(rows), 4)))
        self._pipeline.push(self)

    def _ensure_world(self) -> None:
        """`"gpu_fabric"` 使用時に遅延していた CPU `self._world` `(N, num_links, 4, 4)` を最新化する。"""
        self._pipeline.ensure_world(self)

    def get_link_world_poses(self, *, indices=None, link_indices=None) -> tuple[wp.array, wp.array]:
        """対象ロボット×対象リンクのワールド姿勢 `(位置 (M, K, 3), 四元数 (w,x,y,z) (M, K, 4))` を `wp.array` で返す。"""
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
        """全ロボット×全リンクの列ベクトル形式 4x4 ワールド行列 (`shape: (N, num_links, 4, 4)`) を NumPy 配列で返す。"""
        self._check_fresh()
        self._ensure_world()
        return self._world.copy()

    # ==========================================================================
    # バッチ干渉判定・クリアランス・フラッシュ・終了処理
    # ==========================================================================

    def sync_environment(self, *, use_fabric: bool | str = "auto") -> None:
        """共有環境障害物 (`world=-1`) の最新ワールド姿勢を USD / Fabric から `BatchedNewtonScene` へ取り込む。"""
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
        """全 N 台分の自己干渉・共有環境障害物との干渉を GPU (`CUDA Graph`) 1 パスで一括判定し、ロボットごとの結果リストを返す。"""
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
        """全 N 台分について `max_distance` [m] 以内に接近しているペアと符号付き距離をロボットごとに近い順で返す。"""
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
        """Fabric のみに書かれていた全 N 台分の姿勢を単一の `Sdf.ChangeBlock` で USD Sublayer へ一括書き出しする。"""
        if self._stale_reason is not None:
            return False
        return self._pipeline.flush_to_usd(self)

    def close(self, *, remove_layer: bool = True) -> None:
        """購読・バッチパイプライン・`BatchedNewtonScene`・配下ロボットを解放し、`remove_layer=True` なら共有 Sublayer を外す。"""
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
