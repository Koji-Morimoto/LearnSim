"""GeometricRobot: Newton 1.6.1 専用・パイプライン分離版の単体幾何ロボットクラス。

このモジュールの役割:
    PhysX の剛体ソルバーや Joint Drive を動かさず、「関節角度 `q` -> 順運動学 -> ステージ描画反映 & Newton 0フレーム干渉判定」
    という流れ全体の司令塔 (ファサード) となる単体ロボットクラスを提供する。

データと処理の全体像 (コードを読むときの地図):
    1. 初期化 (`from_articulation` / `from_model` -> `__init__` -> `_setup_structure`):
       USD ステージ (または DH/MDH/Screw/URDF) から運動学木 `GeometricRobotModel` を作り、
       非破壊 Session Sublayer (`GeometricLayer`) を差し込んで PhysX の関節・剛体ソルバーを止める。
    2. 関節角度の更新 (`set_dof_positions` -> `_set_positions_rad` -> `self._pipeline.push(self)`):
       `dof_input_normalizer` で入力配列・辞書・単位・可動範囲を正規化し、mimic 従動軸を解決したうえで、
       選択中の `SingleExecutionPipeline` (`"cpu_fabric"` / `"gpu_fabric"` / `"usd_only"`) に順運動学と書き込みを委譲する。
    3. 0フレーム干渉・距離判定 (`check_collisions` / `compute_clearances` -> `self.scene`):
       USD への書き戻し (`flush_to_usd`) を待たず、最新の `self._q` と `self._base` を Newton 自前コリジョン空間
       (`GeometricScene`) へ直接渡してその場で接触ペアと符号付き距離を返す。
    4. VariantSet 切替と自動再構築 (`set_variant` -> `_ensure_current` -> `_rebuild`):
       ツール切り替え等で USD 階層が変わったとき、共通する関節の現在角度を引き継いだまま運動学木・Sublayer・
       パイプライン・Newton シーンの dirty フラグを一貫して更新する。

周辺モジュールへの責務分割:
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
    subscribe_kit_update,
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
        # 既存の USD Articulation から生成した場合のみ読取条件を保持する (DH/URDF 生成時は `None`)
        self._source = source
        # 引数が `None` のときは `config/extension.toml` の設定値 -> ハードコード既定値の順で解決する
        self._limit_policy: LimitPolicy = validate_limit_policy(
            limit_policy if limit_policy is not None else _setting("limit_policy", "clip")
        )
        self._angle_unit: AngleUnit = validate_angle_unit(
            angle_unit if angle_unit is not None else _setting("angle_unit", "rad")
        )
        raw_pipe = pipeline if pipeline is not None else _setting("pipeline", "cpu_fabric")
        # 順運動学とステージ書き込みを担当する Strategy オブジェクト (`CpuFabric` / `GpuFabric` / `UsdOnly`)
        self._pipeline: SingleExecutionPipeline = create_single_pipeline(raw_pipe)
        self._newton_device: str = newton_device if newton_device is not None else _setting("newton_device", "auto")
        # `UsdGeom.Mesh` コライダーを単一凸包へ近似するか (`True`=高速凸包 / `False`=元の閉じた三角形メッシュ)
        self._convex_meshes: bool = (
            bool(convex_meshes)
            if convex_meshes is not None
            else (bool(scene.convex_meshes) if scene is not None else bool(_setting("convex_meshes", True)))
        )

        # Newton コリジョン空間 (`check_collisions` 初回呼び出しまたは `"gpu_fabric"` 使用時に遅延生成する)
        self._scene: GeometricScene | None = scene
        # `self.scene` プロパティが内部で自動生成した場合のみ `True` (`close()` 時に一緒に破棄するため)
        self._owns_scene: bool = False
        # 直近の干渉判定結果キャッシュ (`draw_colliders()` を引数なしで呼んだときに再利用する)
        self._last_collision_pairs: list[GeometricCollisionPair] | None = None
        # `with robot.batch_update():` のネスト深さと、ブロック内で関節・ベース姿勢が変更されたかのフラグ
        self._batch_depth: int = 0
        self._batch_dirty: bool = False
        self._closed: bool = False
        # VariantSet 切替等で `_rebuild()` が走るたびに `+1` される世代番号 (`IKSolver` や `GeometricDofBinder` の失効検知用)
        self._structure_version: int = 0
        # コライダー構成が変わるたびに `+1` される世代番号 (`GeometricScene` の再 finalize 判定用)
        self._collider_version: int = 0
        # `GeometricRobotView` の配下要素として生成された場合は `True` (個別 Notice や個別 update 購読を抑止する)
        self._view_managed: bool = bool(_view_managed)
        self._solver_cache: LocalPoseSolver | None = None
        # `GeometricRobotView` 管理中は `robot.flush_to_usd()` や `_ensure_world()` を View 一括処理へ委譲するフック
        self._flush_delegate: Callable[[], bool] | None = None
        self._world_sync_delegate: Callable[[], None] | None = None
        # `"gpu_fabric"` パイプラインで GPU 側だけ更新し、CPU の `self._world` がまだ古いときに `True` になる
        self._world_dirty: bool = False
        self._update_subscription = None

        # 外部コマンド名 <-> 内部 DOF 値の変換器マップと、現在の Variant 条件に合致している有効変換器キャッシュ
        self._converters: dict[str, tuple[GeometricCommandConverter, dict[tuple[str, str], str] | None]] = {}
        self._active_converters: list[tuple[str, GeometricCommandConverter, np.ndarray, np.ndarray]] | None = None
        self.last_rebuild_timings: dict[str, float] | None = None
        # 自己干渉から除外するリンクペア集合 (隣接リンク・USD FilteredPairs・`ignore_touching_pairs`・ユーザー追加分)
        self._filter = GeometricCollisionFilter()

        # 運動学モデル・リンク prim 対応・初期関節値 `_q`・初期ワールド行列 `_world`・隣接除外フィルタを構築する
        self._setup_structure(model, link_prim_paths, info, keep=None, precomputed_base=_precomputed_base)

        if self._scene is not None:
            self._scene.add_robot(self)

        # 物理無効化と姿勢書き込みを受け持つ非破壊 Sublayer (`GeometricLayer`) にこのロボットを登録する
        self._layer = layer if layer is not None else GeometricLayer(stage, layer_options)
        self._usd_writer = GeometricUsdWriter(self._layer, self._prim_paths)
        self._collider_sublayers = ColliderSublayerManager(stage, self._layer, self.reload_colliders)
        # View からの大量生成時は `layer.register_many()` で一括登録するため、ここでは `_skip_layer_register=True` でスキップできる
        self._layer_token = -1 if _skip_layer_register else self._layer.register(**self._entry_kwargs())
        if not self._view_managed:
            self._layer.add_listener(self._on_layer_changed)

        # USD 上の VariantSet 切替やコライダー属性変更を監視するウォッチャーを初期化する
        self._watcher = UsdStructureWatcher(
            stage,
            source,
            get_root_paths=lambda: self.root_prim_paths,
            get_prim_paths=lambda: self._prim_paths,
            on_collider_dirty=self._invalidate_colliders,
            precomputed_signature=_precomputed_signature,
            enable_notice=not self._view_managed,
        )

        # 単体ロボットとして使う場合は Kit のフレーム更新購読と Sublayer の有効化を行う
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
        """運動学モデル `model` と USD リンクパス辞書から、内部インデックス・初期関節値・衝突除外ペアを構築する。

        初回生成時 (`keep=None`) と VariantSet 切替による再構築時 (`keep=(旧 _q 辞書, 旧 _default_q 辞書)`) の両方で使われる。
        """
        self._model = model
        self._info = info
        self._link_path_map = {name: path for name, path in link_prim_paths.items() if path}
        unknown = [n for n in self._link_path_map if n not in model.link_names]
        if unknown:
            raise ValueError(f"link_prim_paths にモデルに無いリンク名がある: {unknown}")
        names = model.link_names
        # モデル内の全リンクのうち、実際にステージ上の USD prim を持つリンクだけの番号リストを作る
        # (DH の tool フレームなど USD prim を持たない仮想リンクをステージ書き込み対象から外すため)
        self._prim_link_indices = np.array([i for i, n in enumerate(names) if n in self._link_path_map], dtype=int)
        self._prim_paths = [self._link_path_map[names[i]] for i in self._prim_link_indices]
        # View 管理下の初回生成では View 側が一括 `LocalPoseSolver` を持つため、単体側の `XformCache` 走査を遅延して高速化する
        self._solver_cache = None if (self._view_managed and keep is None) else LocalPoseSolver(self._stage, self._prim_paths)

        # `get_link_local_poses()` で「運動学上の親リンクに対する相対姿勢」を `O(1)` 配列参照で求めるための親番号表
        parent_of = {j.child_link: j.parent_link for j in model.joints}
        self._parent_link_index = np.array([model.get_link_index(parent_of.get(n, n)) for n in names], dtype=int)
        self._is_root_link = np.array([n not in parent_of for n in names], dtype=bool)

        self._lower = model.dof_lower_limits
        self._upper = model.dof_upper_limits
        self._revolute = np.array([t == "revolute" for t in model.dof_types], dtype=bool)
        dof_names = model.dof_names
        # 可動範囲に 0 rad が含まれない関節でも初期値がリミット外にならないよう `[lower, upper]` へクランプする
        zero = np.clip(np.zeros(model.num_dofs), self._lower, self._upper)
        if keep is None:
            # 初回生成: 関節値 0 (mimic 連動解決済み) を初期姿勢とし、根リンクの現在の USD ワールド姿勢を `_base` に記録する
            self._q = model.resolve_mimic(zero)
            self._default_q = self._q.copy()
            root = model.root_link or ""
            if precomputed_base is not None:
                self._base = precomputed_base.copy()
            elif root in self._link_path_map:
                cache = UsdGeom.XformCache(Usd.TimeCode.Default())
                # USD の 4x4 行列から拡大縮小成分を分離し、純粋な剛体姿勢 (回転+並進) だけを `_base` として取り出す
                self._base = split_scale(
                    _np(cache.GetLocalToWorldTransform(self._stage.GetPrimAtPath(self._link_path_map[root])))
                )[0]
            else:
                self._base = np.eye(4)
            self._default_base = self._base.copy()
        else:
            # VariantSet 再構築時: 切り替え前後で共通して残っている関節の角度を `prim_path` (または関節名) キーで引き継ぐ
            old_q, old_default = keep
            dof_keys = [j.prim_path or j.name for j in model.dof_joints]
            self._q = model.resolve_mimic(
                np.clip(np.array([old_q.get(k, z) for k, z in zip(dof_keys, zero)]), self._lower, self._upper)
            )
            self._default_q = model.resolve_mimic(np.array([old_default.get(k, z) for k, z in zip(dof_keys, zero)]))
        self._last_requested_q: np.ndarray = self._q.copy()
        self._world = self._base @ model.forward_kinematics(self._q, resolve_mimic=False)
        self._world_dirty = False

        # 自動由来の衝突除外ペアだけを一旦クリアし、新モデルの隣接リンクと USD `FilteredPairsAPI` を再登録する
        # (ユーザーが `collision_filter.add_pair()` や `ignore_touching_pairs()` で追加した除外ルールは消さずに残す)
        for reason in _AUTO_FILTER_REASONS:
            self._filter.remove_by_reason(reason)
        for parent, child, joint_name in model.adjacent_link_pairs():
            self._filter.add_pair(parent, child, reason="mount" if joint_name.endswith("/mount") else "adjacent")
        if info is not None:
            # USD 側で明示的に「隣接だが衝突させる」と指定されていたペアは除外リストから外す
            for a, b in info.colliding_adjacent_pairs:
                self._filter.remove_pair(a, b)
            for a, b in info.filtered_pairs:
                self._filter.add_pair(a, b, reason="usd_filtered_pairs")

        # コライダー一覧キャッシュを無効化して世代番号を進め、次回干渉判定時に新構成で再スキャンさせる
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
        """`GeometricLayer.register()` / `update_entry()` へ渡す、このロボットの管理対象 prim パス辞書を作る。"""
        info = self._info
        return {
            "link_prim_paths": list(self._prim_paths),
            "articulation_root_paths": list(info.articulation_root_paths) if info is not None else [],
            "joint_prim_paths": list(info.joint_prim_paths) if info is not None else [],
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
        """既存の USD Articulation (`prim_path` または `UsdArticulationSource`) から `GeometricRobot` を構築する。"""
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
        # USD の関節・剛体階層を走査し、親子の向き正規化済みの `GeometricRobotModel` とメタ情報 `info` を抽出する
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
        """`GeometricRobotModel` から簡易カプセル・円柱形状のリンク prim 群をステージ上に生成して `GeometricRobot` を返す。"""
        from ..usd.builder import build_robot_prims

        link_paths = build_robot_prims(stage, model, prim_path, style=style, base_transform=base_transform)
        return cls(stage, model, link_paths, **kwargs)

    @classmethod
    def from_dh(cls, stage: Usd.Stage, params: DHParameters, prim_path: str, **kwargs) -> "GeometricRobot":
        """標準 Denavit-Hartenberg パラメータから簡易 prim 群を生成して `GeometricRobot` を構築する。"""
        return cls.from_model(stage, params.to_model(), prim_path, **kwargs)

    @classmethod
    def from_mdh(cls, stage: Usd.Stage, params: MDHParameters, prim_path: str, **kwargs) -> "GeometricRobot":
        """修正 Denavit-Hartenberg (Craig 方式) パラメータから簡易 prim 群を生成して `GeometricRobot` を構築する。"""
        return cls.from_model(stage, params.to_model(), prim_path, **kwargs)

    @classmethod
    def from_screw(cls, stage: Usd.Stage, params: ScrewParameters, prim_path: str, **kwargs) -> "GeometricRobot":
        """Product of Exponentials (スクリュー軸) パラメータから簡易 prim 群を生成して `GeometricRobot` を構築する。"""
        return cls.from_model(stage, params.to_model(), prim_path, **kwargs)

    @classmethod
    def from_urdf(cls, stage: Usd.Stage, source: UrdfSource | str, prim_path: str, **kwargs) -> "GeometricRobot":
        """URDF ファイルまたは XML 文字列から簡易 prim 群を生成して `GeometricRobot` を構築する。"""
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
        """指定軸名リストと内部 DOF 配列のインデックス対応をキャッシュする高速バインダー (`GeometricDofBinder`) を生成する。"""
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
        """関節値 (配列・`{軸名: 値}` 辞書・`dof_names` 部分指定) を更新し、順運動学とステージ書き込みを即座に実行する。"""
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
        """内部単位 (`rad` / `m`) へ換算済みの関節値 `values_rad` を対象軸 `idx` へ適用し、パイプラインへ流す。"""
        # 1. `limit_policy` ("clip" / "reject" / "warn" / "error" / "ignore") に従って可動範囲を適用する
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
        # 2. `with robot.batch_update():` の内側なら、ここでは順運動学を回さず「変更あり」の印だけ付けて抜ける
        if self._batch_depth > 0:
            self._batch_dirty = True
            return
        # 3. `PhysxMimicJointAPI` 等の従動軸 (`q_slave = multiplier * q_master + offset`) を解決する
        self._q = self._model.resolve_mimic(self._q)
        # 主軸だけを動かした結果として連動した従動軸の `_last_requested_q` も連動後の値へ揃えておく
        if len(self._independent_dof_indices) < self._model.num_dofs:
            touched = set(int(i) for i in idx.tolist())
            for d, js in enumerate(self._model.dof_joints):
                if js.mimic is not None and d not in touched:
                    self._last_requested_q[d] = self._q[d]
        # 4. 現在選択中のパイプライン (`cpu_fabric` / `gpu_fabric` / `usd_only`) で順運動学とステージ書き込みを実行する
        self._pipeline.push(self)

    def get_dof_positions(
        self,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
    ) -> np.ndarray:
        """対象軸 (`None` なら全 DOF) の現在の関節値配列を返す (`unit=None` 時は `self.angle_unit` に従う)。"""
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
        """現在の関節値を `{DOF名: 値}` の辞書で返す (`independent_only=True` なら mimic 従動軸を除外する)。"""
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
        """Isaac Sim 標準 `Articulation` 互換の別名メソッド (幾何モードでは `set_dof_positions` と同一)。"""
        self.set_dof_positions(positions, **kwargs)

    def get_dof_position_targets(self, **kwargs) -> np.ndarray:
        """Isaac Sim 標準 `Articulation` 互換の別名メソッド (`get_dof_positions` と同一)。"""
        return self.get_dof_positions(**kwargs)

    def get_dof_limits(
        self,
        *,
        dof_indices=None,
        dof_names: str | Sequence[str] | None = None,
        unit: AngleUnit | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        """対象軸の可動範囲 `(下限配列, 上限配列)` を返す。"""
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
        """実行時の可動範囲検査に使う上下限配列を上書きする (元の USD ファイル自体は書き換えない)。"""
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
        """可動範囲の上下限に到達または超過している全軸の `GeometricLimitViolation` 一覧を返す。"""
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
        """リミットに到達・超過している関節が駆動する `{子リンク名: "lower" | "upper"}` の辞書を返す。"""
        return {v.child_link: v.side for v in self.get_limit_violations(atol=atol, include_at_limit=include_at_limit)}

    def is_at_limit(self, *, atol: float = 1e-6, include_at_limit: bool = True) -> bool:
        """1 軸でも可動範囲端に到達または超過していれば `True` を返す。"""
        return bool(self.get_limit_violations(atol=atol, include_at_limit=include_at_limit))

    def describe_dict(self) -> dict[str, Any]:
        """ロボット全体の構成・設定・構成要素・全 DOF・VariantSet を JSON 互換の辞書として返す (`±inf` は `None` に変換)。"""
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
        """ロボット全体の構造情報を RFC 8259 準拠の整形済み JSON 文字列として返す。"""
        return json.dumps(self.describe_dict(), ensure_ascii=False, indent=indent, allow_nan=False)

    # ==========================================================================
    # 根リンク・各リンクの姿勢・ヤコビアン・既定状態・逆運動学
    # ==========================================================================

    def get_world_poses(self) -> tuple[np.ndarray, np.ndarray]:
        """根リンクのワールド姿勢 `(位置 (3,), 四元数 (w,x,y,z) (4,))` を返す。"""
        self._ensure_current()
        return self._base[:3, 3].copy(), tf.matrix_to_quat(self._base[:3, :3])

    def set_world_poses(self, positions=None, orientations=None) -> None:
        """根リンクのワールド位置 `(3,)`・四元数 `(w,x,y,z) (4,)` を更新し、ロボット全体を移動してステージへ反映する。"""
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
        """根リンク prim の「USD 階層上の親 prim」のスケール抜きワールド剛体変換行列 `(4, 4)` を返す。"""
        path = self._link_path_map.get(self._model.root_link or "")
        if path is None:
            return np.eye(4)
        parent = self._stage.GetPrimAtPath(path).GetParent()
        if parent.IsPseudoRoot():
            return np.eye(4)
        return split_scale(_np(UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(parent)))[0]

    def get_local_poses(self) -> tuple[np.ndarray, np.ndarray]:
        """根リンクの USD 親 prim 基準でのローカル姿勢 `(位置 (3,), 四元数 (w,x,y,z) (4,))` を返す。"""
        self._ensure_current()
        local = tf.invert(self._root_parent_world()) @ self._base
        return local[:3, 3].copy(), tf.matrix_to_quat(local[:3, :3])

    def set_local_poses(self, translations=None, orientations=None) -> None:
        """根リンクの USD 親 prim 基準でのローカル位置・四元数 `(w,x,y,z)` を設定し、ステージへ反映する。"""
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
        """`"gpu_fabric"` 使用時に遅延していた CPU `self._world` `(num_links, 4, 4)` を最新化する (View 管理中は View へ委譲)。"""
        if not self._world_dirty:
            return
        if self._world_sync_delegate is not None:
            self._world_sync_delegate()
            return
        self._pipeline.ensure_world(self)

    def get_link_world_matrices(self) -> np.ndarray:
        """全リンクの列ベクトル形式 4x4 ワールド変換行列 (`shape: (num_links, 4, 4)`) を返す。"""
        self._ensure_current()
        self._ensure_world()
        return self._world.copy()

    def get_link_world_poses(self, *, link_indices=None) -> tuple[np.ndarray, np.ndarray]:
        """対象リンクのワールド姿勢 `(位置 (K, 3), 四元数 (w,x,y,z) (K, 4))` を返す。"""
        self._ensure_current()
        self._ensure_world()
        world = self._world[as_indices(link_indices, self._model.num_links)]
        return world[:, :3, 3].copy(), tf.matrix_to_quat(world[:, :3, :3])

    def get_link_local_poses(self, *, link_indices=None) -> tuple[np.ndarray, np.ndarray]:
        """各リンクの「運動学上の親リンク基準」のローカル姿勢 `(位置 (K, 3), 四元数 (w,x,y,z) (K, 4))` を返す。"""
        self._ensure_current()
        self._ensure_world()
        idx = as_indices(link_indices, self._model.num_links)
        parent = self._world[self._parent_link_index[idx]]
        # 根リンクには親リンクが存在しないため、親行列を単位行列 (ワールド原点基準) に置き換える
        parent[self._is_root_link[idx]] = np.eye(4)
        local = tf.invert(parent) @ self._world[idx]
        return local[:, :3, 3], tf.matrix_to_quat(local[:, :3, :3])

    def get_jacobian_matrices(self) -> np.ndarray:
        """全リンクの空間ヤコビアン行列 `(num_links, 6, num_dofs)` (上 3 行=並進速度感度, 下 3 行=角速度感度, ワールド座標系) を返す。"""
        self._ensure_current()
        # `model.jacobian()` は根リンク基準座標系で返すため、現在のベース回転 `self._base[:3, :3]` を掛けてワールド座標系へ回す
        jac = self._model.jacobian(self._q)
        rot = self._base[:3, :3]
        out = np.empty_like(jac)
        out[:, :3, :] = np.einsum("ij,ljd->lid", rot, jac[:, :3, :])
        out[:, 3:, :] = np.einsum("ij,ljd->lid", rot, jac[:, 3:, :])
        return out

    def set_default_state(
        self, positions=None, orientations=None, dof_positions=None, *, unit: AngleUnit | None = None
    ) -> None:
        """`reset_to_default_state()` で戻る基準のベース位置・四元数・関節値配列を登録する。"""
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
        """登録されている基準状態 `(ベース位置 (3,), 四元数 (w,x,y,z) (4,), 全 DOF 関節値)` を返す。"""
        self._ensure_current()
        scale = self._unit_scale(np.arange(self._model.num_dofs), unit)
        q = self._default_q.copy() if scale is None else self._default_q / scale
        return self._default_base[:3, 3].copy(), tf.matrix_to_quat(self._default_base[:3, :3]), q

    def reset_to_default_state(self) -> None:
        """ベース姿勢と全関節値を基準状態 (`default_state`) へ戻し、ステージへ即座に反映する。"""
        self._ensure_current()
        self._base = self._default_base.copy()
        self._q = self._default_q.copy()
        self._last_requested_q = self._q.copy()
        self._pipeline.push(self)

    def get_kinematic_chain(
        self, base_link: str, tip_link: str, tip_offset: np.ndarray | None = None
    ) -> KinematicChain:
        """`base_link` から `tip_link` までの単一直列鎖 (`KinematicChain`) を抽出し、現在の `structure_version` 印を付けて返す。"""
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
        """`base_link` -> `tip_link` 間の逆運動学ソルバー (`"jacobian"` / `"ccd"` / `"ikpy"`) を生成する。"""
        return create_ik_solver(name, self.get_kinematic_chain(base_link, tip_link, tip_offset), config)

    def world_to_link_frame(self, link: str, position, orientation=None) -> tuple[np.ndarray, np.ndarray | None]:
        """ワールド座標系の目標位置 (と任意の四元数 `(w,x,y,z)`) を、指定 `link` のローカル座標系へ変換する。"""
        self._ensure_world()
        inv = tf.invert(self._world[self.model.get_link_index(link)])
        pos = inv[:3, :3] @ np.asarray(position, dtype=float).reshape(3) + inv[:3, 3]
        if orientation is None:
            return pos, None
        return pos, tf.matrix_to_quat(inv[:3, :3] @ tf.quat_to_matrix(np.asarray(orientation, dtype=float).reshape(4)))

    @profile_zone("GeometricRobot.solve_ik")
    def solve_ik(self, solver: IKSolver, target_position, target_orientation=None, *, apply: bool = True):
        """指定した `IKSolver` で目標ワールド姿勢に対する逆運動学を解き、`apply=True` かつ収束時にその角度へ動かす。"""
        self._ensure_current()
        src = solver.structure_source
        # VariantSet 切替でロボットが再構築된後に、再構築前の古い `KinematicChain` 由来のソルバーを使う事故を防ぐ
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
        # ソルバーは `base_link` 基準のローカル座標で目標を受け取るため、ワールド目標姿勢を `base_link` 座標系へ変換する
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
        """ロボット配下の現在選択されている Variant 一覧 `{prim_path: {variant_set: selected}}` を返す。"""
        return self._watcher.get_variants()

    def get_variant_choices(self) -> dict[str, dict[str, list[str]]]:
        """ロボット配下の選択可能な Variant 候補一覧 `{prim_path: {variant_set: [choices...]}}` を返す。"""
        return self._watcher.get_variant_choices()

    def set_variant(self, variant_set: str, variant: str, *, prim: str | None = None) -> None:
        """`Session Layer` 上で `VariantSet` を切り替え、関節・リンク構造が変わっていれば即座に再構築する。"""
        self.set_variants({(prim, variant_set): variant})

    @profile_zone("GeometricRobot.set_variants")
    def set_variants(
        self, selections: Mapping[tuple[str | None, str], str], *, _patterns: Sequence[str] | None = None
    ) -> None:
        """複数の `{(prim, variant_set): variant}` をまとめて切り替え、1 回の再構築で反映する。"""
        self._ensure_current()
        if self._watcher.apply_variant_selections(selections, patterns=_patterns):
            self._ensure_current(reason="set_variants")

    def add_structure_listener(self, callback: StructureListener) -> None:
        """構造再構築時に `(旧 DOF 名一覧, 新 DOF 名一覧)` を受け取るリスナーを登録する。"""
        self._watcher.listeners.append(callback)

    def remove_structure_listener(self, callback: StructureListener) -> None:
        """登録済みの構造変更リスナーを解除する。"""
        if callback in self._watcher.listeners:
            self._watcher.listeners.remove(callback)

    def _ensure_current(self, reason: str = "external") -> None:
        """USD 変更通知 (`maybe_changed`) が届いていた場合のみ構造指紋を比較し、本当に構造が変わっていれば再構築する。"""
        if not self._watcher.maybe_changed or self._source is None or self._closed:
            return
        self._watcher.maybe_changed = False
        signature = compute_structure_signature(self._stage, self.root_prim_paths)
        if signature != self._watcher.signature:
            self._rebuild(reason, signature)

    def rebuild(self) -> None:
        """USD ステージから Articulation を強制的に読み直して内部モデルと Sublayer 上書きを再構築する。"""
        self._watcher.require_source("rebuild")
        self._rebuild("manual", compute_structure_signature(self._stage, self.root_prim_paths))

    @profile_zone("GeometricRobot._rebuild")
    def _rebuild(self, _reason: str, signature: tuple) -> None:
        """VariantSet 切替等で変化した USD 階層を再読取し、既存関節の角度を引き継いだまま内部構造を差し替える。"""
        # View 配下にいたロボットが個別 Variant 切替で構造変化した場合、その時点で View は無効化されるため単体管理へ昇格する
        if self._view_managed:
            self._promote_to_standalone()
        t0 = time.perf_counter()
        old_names = list(self._model.dof_names)
        old_keys = [j.prim_path or j.name for j in self._model.dof_joints]
        # 切り替え後も残る関節の角度を保持するための `(現在値辞書, 既定値辞書)`
        keep = (dict(zip(old_keys, self._q.tolist())), dict(zip(old_keys, self._default_q.tolist())))
        # 1. USD ステージから新しい関節・リンク木を読み直す (`GeometricLayer` の上書きは無視して元定義を読む)
        model, info = read_articulation(self._stage, self._source)  # type: ignore[arg-type]
        for message in info.warnings:
            log_warn(message)
        t1 = time.perf_counter()
        # 2. 新しいモデルで内部配列と衝突フィルタを再構築し、残存関節の角度を復元する
        self._setup_structure(model, info.link_prim_paths, info, keep=keep)
        t2 = time.perf_counter()
        # 3. `GeometricLayer` 上で消えたリンクの over を掃除し、新しく現れたリンクへ物理無効化と姿勢 op を追加する
        counts = self._layer.update_entry(self._layer_token, **self._entry_kwargs())
        t3 = time.perf_counter()
        # 4. USD ライター・構造指紋・世代番号・Newton シーンの dirty 状態・パイプラインを更新する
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
        """外部指令信号 (例: グリッパ開度 `0..1` や差動機構の 2 モータ値) を内部 DOF 値へ変換する変換器を登録する。

        `when={(prim, variant_set): variant}` を渡すと、指定 Variant が選択されているときだけ自動で有効化される。
        """
        condition = None
        if when is not None:
            self._watcher.require_source("when=")
            condition = {
                (self._watcher.abs_prim_path(prim), variant_set): variant for (prim, variant_set), variant in when.items()
            }
        self._converters[name] = (converter, condition)
        self._active_converters = None

    def remove_command_converter(self, name: str) -> None:
        """登録済みのコマンド変換器 `name` を削除する。"""
        self._converters.pop(name, None)
        self._active_converters = None

    def active_command_converters(self) -> list[str]:
        """現在の Variant 状態で有効になっているコマンド変換器の名前一覧を返す。"""
        return [name for name, *_ in self._active()]

    def _active(self) -> list[tuple[str, GeometricCommandConverter, np.ndarray, np.ndarray]]:
        """現在の Variant 条件を満たす変換器だけを解決し、`(名前, 変換器, 出力先 DOF 番号配列, rad 換算係数)` をキャッシュして返す。"""
        self._ensure_current()
        if self._active_converters is None:
            variants = None
            active = []
            for name, (converter, condition) in self._converters.items():
                if condition:
                    if variants is None:
                        variants = self.get_variants()
                    # 条件に書かれた Variant のうち 1 つでも現在値と違えばこの変換器はスキップする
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
        """変換器入力名と直接の DOF 名が混在したコマンド辞書を一括解決し、1 回の順運動学更新でロボットへ適用する。"""
        used: set[str] = set()
        idx_parts, value_parts = [], []
        # 1. 有効な変換器の入力キーがすべて揃っているものを先に DOF 値へ変換する
        for _name, converter, idx, scale in self._active():
            if all(k in command for k in converter.input_names):
                x = np.fromiter((command[k] for k in converter.input_names), dtype=float, count=len(converter.input_names))
                idx_parts.append(idx)
                value_parts.append(converter.to_dof_positions(x) * scale)
                used.update(converter.input_names)
        # 2. 変換器で使われなかった残りのキーは、通常の DOF 名への直接指定として扱う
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
        # 複数の変換器や直接指定が同じ出力 DOF を奪い合っていないか検査する
        if len(np.unique(idx_all)) != len(idx_all):
            raise ValueError("同じ DOF に複数の変換(または変換と直接の値)から書こうとしている")
        self._set_positions_rad(np.concatenate(value_parts), idx_all)

    def read_command(self) -> dict[str, float]:
        """現在の関節値 `_q` から、逆変換 (`from_dof_positions`) を持つ有効変換器の入力指令値を逆算して辞書で返す。"""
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

    def clear_collider_cache(self) -> None:
        """コライダーパス一覧のキャッシュだけを破棄して世代番号を `+1` する (`GeometricScene` からの通知用)。"""
        self._colliders = None
        self._collider_version += 1

    def _invalidate_colliders(self) -> None:
        """コライダーキャッシュを破棄し、接続中の `GeometricScene` にも再構築フラグを立てる。"""
        self.clear_collider_cache()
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
        """`GeometricLayer` の直下にカスタムコライダー Sublayer を差し込み、コライダー構成を再読込する。"""
        return self._collider_sublayers.attach(layer_or_path, target=target)

    def set_collider_layer_enabled(
        self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, enabled: bool
    ) -> None:
        """取り付け済みカスタムコライダー Sublayer の有効・無効を USD の Mute / Unmute で切り替える。"""
        self._collider_sublayers.set_enabled(layer_or_path, enabled)

    def detach_collider_layer(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer | None = None) -> bool:
        """カスタムコライダー Sublayer を取り外す (`None` なら全件まとめて取り外す)。"""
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
        """指定スコープで 1 組でも干渉があれば `True` を返す。"""
        return bool(self.check_collisions(scope, **kwargs))

    def touching_pairs(self, *, clearance: float = 0.0) -> list[GeometricCollisionPair]:
        """`collision_filter` の除外をすべて無視した状態で、現在実際に接触・重なりがあるリンク組をすべて返す (診断用)。"""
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
        """`max_distance` [m] 以内に接近または貫通しているペア一覧を符号付き距離 `separation` の昇順で返す (0フレーム遅延)。"""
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
        # `samples == 0` (既定): 現在の初期姿勢で最初から重なっている非隣接リンクペア (例: CAD 原点でのハウジング接触) を一括除外する
        if samples == 0:
            added: list[tuple[str, str]] = []
            for pair in self.scene.check_within(self.link_set):
                self._filter.add_pair(pair.link_a, pair.link_b, reason=tag)
                added.append((pair.link_a, pair.link_b))
            return added

        # `samples > 0`: ステージ描画 (Fabric/USD) は一切動かさず、内部の `self._q` と Newton メモリ上だけで
        # ランダム姿勢を `samples` 回サンプリングし、`always_ratio` 以上の割合で常時接触する構造的重複ペアだけを除外登録する
        saved_q = self._q.copy()
        num_dofs = self._model.num_dofs
        rng = np.random.default_rng(seed)
        low = self._lower.copy()
        high = self._upper.copy()
        # 無限回転関節 (`-inf` / `+inf`) でも一様乱数が引けるよう `[-pi, pi]` (直動は `[-0.5, 0.5] m`) の有限区間へ置き換える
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
        """Newton 内部のコライダーワイヤーフレームと接触点を `DebugDraw` で描画する (デバッグ時のみ明示呼び出し)。"""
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
        """`draw_colliders()` で描画した `DebugDraw` 線分・点群をビューポートから消去する。"""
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
        """登録されている構成要素 (部位) の名前一覧。"""
        return list(self.model.components)

    @property
    def components(self) -> dict[str, GeometricRobotComponent]:
        """`{構成要素名: GeometricRobotComponent}` の辞書を返す。"""
        self._ensure_current()
        return dict(self._components)

    def get_component(self, name: str) -> GeometricRobotComponent:
        """名前 `name` の構成要素ハンドル (`GeometricRobotComponent`) を取得する。"""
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
        """Fabric のみに書き込まれていた最新姿勢を USD Sublayer へ明示的に書き出す (View 管理中は View 全体フラッシュへ委譲)。"""
        self._ensure_current()
        if self._flush_delegate is not None:
            return self._flush_delegate()
        return self._pipeline.flush_to_usd(self)

    def refresh(self) -> None:
        """ロボット外の親 Xform が移動・拡縮された後に、親 prim の変換キャッシュを読み直して姿勢を再適用する。"""
        self._ensure_current()
        if self._solver_cache is None:
            _ = self._solver
        else:
            self._solver_cache.refresh()
        self._pipeline.on_refresh(self)
        self._pipeline.push(self)

    def _on_layer_changed(self, applied: bool) -> None:
        """`GeometricLayer` の適用・解除通知を受け取り、ローカル姿勢ソルバーとパイプラインを同期させる。"""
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
        """Kit の毎フレーム更新ストリームを購読し、USD フラッシュ直後の Fabric 再送と遅延構造再構築を回す。"""
        if self._update_subscription is None:
            self._update_subscription = subscribe_kit_update(
                self._on_update, "myext.robot.geometric_newton_moreclean.update"
            )

    def _on_update(self, _event) -> None:
        """Kit の 1 フレーム更新ごとに呼ばれ、ステージ破棄検知・構造再構築・Fabric 巻き戻り防止再送を行う。"""
        if self._closed:
            return
        if self._prim_paths and not self._stage.GetPrimAtPath(self._prim_paths[0]).IsValid():
            self._update_subscription = None
            return
        if self._watcher.maybe_changed:
            self._ensure_current()
        self._pipeline.on_frame_update(self)

    def close(self, *, remove_layer: bool = True) -> None:
        """Sublayer・通知リスナー・パイプライン・自前生成した Newton シーンを解放して元の USD 状態へ戻す。"""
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
