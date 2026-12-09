"""順運動学 (FK) とステージ書き込み (Fabric / GPU Fabric / USD) の Strategy パイプライン群。

設計意図 (なぜ旧版の 5 つのフラグを 3 つの固定パイプラインクラスへ置き換えるか):
    旧版では `execution_mode`・`fk_backend`・`use_gpu_fabric_writer`・`write_target`・`collision_backend` が
    すべて個別フラグとして `GeometricRobot._push()` / `_on_update()` / `_ensure_world()` の中に散在していたため、
    1 つのメソッドを読むだけでも 4 種類のバックエンド分岐と USD->Fabric 1フレーム巻き戻り防止カウンタを
    同時に脳内で追う必要があった。

    本モジュールでは実運用で意味のある 3 つの経路だけを独立クラス (Strategy) として分離している:
        1. `"cpu_fabric"` (`CpuFabricPipeline` / `BatchCpuFabricPipeline`):
           CPU NumPy 順運動学 -> CPU `GeometricFabricWriter` 書き込み (単体・少数台の標準経路)。
        2. `"gpu_fabric"` (`GpuFabricPipeline` / `BatchGpuFabricPipeline`):
           Newton GPU `eval_fk` -> `GeometricGpuFabricWriter` 直接書き込み + 必要時のみの遅延 CPU 読み戻し。
        3. `"usd_only"` (`UsdOnlyPipeline` / `BatchUsdOnlyPipeline`):
           CPU NumPy 順運動学 -> `GeometricUsdWriter` 書き込み (Kit 外の純 USD テストや外部 USD 参照ツール向け)。

    これにより、各パイプラインクラスの `push()` はバックエンド判定の `if` 文を持たない一直線のコードになり、
    また `robot.set_pipeline("gpu_fabric")` のように後からパイプラインオブジェクトごと安全に差し替えることもできる。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Literal, get_args

import numpy as np

from ..usd.writer import GeometricFabricWriter, GeometricGpuFabricWriter, GeometricUsdWriter
from .dof_input_normalizer import log_warn

if TYPE_CHECKING:
    from .robot import GeometricRobot
    from .robot_view import GeometricRobotView

__all__ = [
    "PipelineKind",
    "SingleExecutionPipeline",
    "CpuFabricPipeline",
    "GpuFabricPipeline",
    "UsdOnlyPipeline",
    "BatchExecutionPipeline",
    "BatchCpuFabricPipeline",
    "BatchGpuFabricPipeline",
    "BatchUsdOnlyPipeline",
    "create_single_pipeline",
    "create_batch_pipeline",
]

PipelineKind = Literal["cpu_fabric", "gpu_fabric", "usd_only"]


# ==============================================================================
# 単体ロボット用パイプライン (SingleExecutionPipeline)
# ==============================================================================


class SingleExecutionPipeline(ABC):
    """単体 `GeometricRobot` の順運動学評価・ステージ書き込み・USD フラッシュ・再送同期を受け持つ抽象基底。"""

    kind: PipelineKind

    @property
    def pending_render_sync_frames(self) -> int:
        """USD 書き込み直後の Fabric 再送残りフレーム数 (`0` なら描画同期完了)。"""
        return 0

    @abstractmethod
    def push(self, robot: "GeometricRobot") -> None:
        """現在の `robot._q` (mimic 解決済み) と `robot._base` から順運動学を評価し、ステージへ反映する。"""

    @abstractmethod
    def ensure_world(self, robot: "GeometricRobot") -> None:
        """遅延していた `robot._world` `(num_links, 4, 4)` が未計算であれば最新化する。"""

    @abstractmethod
    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        """未反映の姿勢を USD Sublayer へ書き出す。実際に書き込んだら `True` を返す。"""

    @abstractmethod
    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        """`GeometricLayer` の適用・解除時に初期姿勢の確定やライター解放を行う。"""

    def on_refresh(self, robot: "GeometricRobot") -> None:
        """祖先 Xform 移動による `LocalPoseSolver.refresh()` 直後のフック。"""

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        """VariantSet 切替等によるロボット構造再構築時のフック。"""

    def on_frame_update(self, robot: "GeometricRobot") -> None:
        """Kit の毎フレーム更新時のフック (USD -> Fabric 遅延同期による 1 フレーム巻き戻り防止再送)。"""

    def close(self) -> None:
        """保持している Fabric / GPU リソースを解放する。"""


class UsdOnlyPipeline(SingleExecutionPipeline):
    """経路 3 (`"usd_only"`): CPU NumPy 順運動学 + USD Sublayer 直接書き込み (Fabric 非使用・再送タイマ不要)。"""

    kind: PipelineKind = "usd_only"

    def push(self, robot: "GeometricRobot") -> None:
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if not robot._layer.is_applied() or robot._closed or not robot._prim_paths:
            return
        robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])

    def ensure_world(self, robot: "GeometricRobot") -> None:
        if robot._world_dirty:
            robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
            robot._world_dirty = False

    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        # 毎回 USD Sublayer へ直接書き込んでいるため、追加フラッシュは不要
        return False

    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        if applied:
            self.push(robot)
        else:
            robot._usd_writer.close()

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        if robot._layer.is_applied() and robot._prim_paths:
            self.push(robot)


class CpuFabricPipeline(SingleExecutionPipeline):
    """経路 1 (`"cpu_fabric"`, 既定): CPU NumPy 順運動学 + CPU `GeometricFabricWriter` ローカル行列書き込み。"""

    kind: PipelineKind = "cpu_fabric"

    def __init__(self) -> None:
        self._fabric_writer: GeometricFabricWriter | None = None
        self._fabric_failed: bool = False
        self._usd_dirty: bool = False
        self._usd_sync_pending: bool = False
        self._repush_frames: int = 0

    @property
    def pending_render_sync_frames(self) -> int:
        return int(self._repush_frames)

    def _get_fabric(self, robot: "GeometricRobot") -> GeometricFabricWriter | None:
        if self._fabric_writer is None and not self._fabric_failed:
            try:
                self._fabric_writer = GeometricFabricWriter(robot._stage, robot._prim_paths)
            except Exception as exc:
                # Kit 外の独立ステージ (`usdrt` 非対応) で呼ばれた場合は警告を出して USD 書込へフォールバックする
                self._fabric_failed = True
                log_warn(f"Fabric に書けない環境のため USD Sublayer 書き込みへフォールバック: {exc}")
        return self._fabric_writer

    def push(self, robot: "GeometricRobot") -> None:
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if not robot._layer.is_applied() or robot._closed or not robot._prim_paths:
            return
        prim_world = robot._world[robot._prim_link_indices]
        fabric = self._get_fabric(robot)
        if self._usd_sync_pending or fabric is None:
            robot._usd_writer.write(robot._solver, prim_world)
            self._usd_dirty = False
        else:
            self._usd_dirty = True
        if fabric is not None:
            fabric.write(robot._solver, prim_world)

    def ensure_world(self, robot: "GeometricRobot") -> None:
        if robot._world_dirty:
            robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
            robot._world_dirty = False

    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        if not self._usd_dirty or not robot._layer.is_applied() or robot._closed:
            return False
        self.ensure_world(robot)
        robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])
        self._usd_dirty = False
        self._usd_sync_pending = True
        self._repush_frames = 2
        return True

    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        if not applied:
            robot._usd_writer.close()
            self._usd_dirty = False
            self._repush_frames = 0
            self._usd_sync_pending = False
            return
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if robot._prim_paths:
            prim_world = robot._world[robot._prim_link_indices]
            robot._usd_writer.write(robot._solver, prim_world)
            fabric = self._get_fabric(robot)
            if fabric is not None:
                fabric.write(robot._solver, prim_world)
        self._usd_dirty = False
        self._usd_sync_pending = True
        self._repush_frames = 3

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        if self._fabric_writer is not None:
            self._fabric_writer.close()
            self._fabric_writer = None
        if robot._layer.is_applied() and robot._prim_paths:
            self.on_layer_changed(robot, True)

    def on_frame_update(self, robot: "GeometricRobot") -> None:
        if self._repush_frames <= 0 or not robot._layer.is_applied():
            self._usd_sync_pending = False
            return
        self._usd_sync_pending = False
        self._repush_frames -= 1
        if robot._prim_paths:
            fabric = self._get_fabric(robot)
            if fabric is not None:
                try:
                    self.ensure_world(robot)
                    fabric.write(robot._solver, robot._world[robot._prim_link_indices])
                except Exception as exc:
                    self._repush_frames = 0
                    self._fabric_writer = None
                    log_warn(f"Fabric への再送に失敗した: {exc}")

    def close(self) -> None:
        if self._fabric_writer is not None:
            self._fabric_writer.close()
            self._fabric_writer = None


class GpuFabricPipeline(SingleExecutionPipeline):
    """経路 2 (`"gpu_fabric"`): Newton GPU 順運動学 + GPU 直接 Fabric 書き込み + 遅延 CPU 行列読み戻し。"""

    kind: PipelineKind = "gpu_fabric"

    def __init__(self) -> None:
        self._gpu_writer: GeometricGpuFabricWriter | None = None
        self._gpu_failed: bool = False
        self._cpu_fallback: CpuFabricPipeline | None = None
        self._usd_dirty: bool = False
        self._usd_sync_pending: bool = False
        self._repush_frames: int = 0

    @property
    def pending_render_sync_frames(self) -> int:
        if self._cpu_fallback is not None:
            return self._cpu_fallback.pending_render_sync_frames
        return int(self._repush_frames)

    def _get_gpu_writer(self, robot: "GeometricRobot") -> GeometricGpuFabricWriter | None:
        if self._gpu_failed or not robot._prim_paths:
            return None
        if self._gpu_writer is None:
            try:
                sc = robot.scene
                body_indices = sc.get_robot_body_indices(robot)[robot._prim_link_indices]
                self._gpu_writer = GeometricGpuFabricWriter(
                    robot._stage,
                    robot._prim_paths,
                    body_indices,
                    solver=robot._solver,
                    device=sc.device,
                )
            except Exception as exc:
                self._gpu_failed = True
                self._cpu_fallback = CpuFabricPipeline()
                log_warn(f"GPU Fabric 直接書き込みを使えない環境のため CpuFabricPipeline へフォールバック: {exc}")
                return None
        return self._gpu_writer

    def push(self, robot: "GeometricRobot") -> None:
        if self._cpu_fallback is not None:
            self._cpu_fallback.push(robot)
            return
        if not robot._layer.is_applied() or robot._closed or not robot._prim_paths:
            sc = robot.scene
            sc.eval_fk(robot, robot._q, base_matrix=robot._base, resolve_mimic=False, return_matrices=False)
            robot._world_dirty = True
            return
        gpu_writer = self._get_gpu_writer(robot)
        if gpu_writer is None and self._cpu_fallback is not None:
            self._cpu_fallback.push(robot)
            return
        sc = robot.scene
        sc.eval_fk(robot, robot._q, base_matrix=robot._base, resolve_mimic=False, return_matrices=False)
        robot._world_dirty = True
        if self._usd_sync_pending:
            self.ensure_world(robot)
            robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])
            self._usd_dirty = False
        else:
            self._usd_dirty = True
        if gpu_writer is not None:
            gpu_writer.write_body_q(sc.newton_state.body_q, int(sc.newton_model.body_count))

    def ensure_world(self, robot: "GeometricRobot") -> None:
        if not robot._world_dirty:
            return
        if self._cpu_fallback is not None:
            self._cpu_fallback.ensure_world(robot)
            return
        robot._world = robot.scene.read_robot_world_matrices(robot)
        robot._world_dirty = False

    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        if self._cpu_fallback is not None:
            return self._cpu_fallback.flush_to_usd(robot)
        if not self._usd_dirty or not robot._layer.is_applied() or robot._closed:
            return False
        self.ensure_world(robot)
        robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])
        self._usd_dirty = False
        self._usd_sync_pending = True
        self._repush_frames = 2
        return True

    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        if self._cpu_fallback is not None:
            self._cpu_fallback.on_layer_changed(robot, applied)
            return
        if not applied:
            robot._usd_writer.close()
            self._usd_dirty = False
            self._repush_frames = 0
            self._usd_sync_pending = False
            return
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if robot._prim_paths:
            robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])
        self._usd_dirty = False
        self._usd_sync_pending = True
        self._repush_frames = 3
        self.push(robot)

    def on_refresh(self, robot: "GeometricRobot") -> None:
        if self._gpu_writer is not None:
            self._gpu_writer.sync_from_solver(robot._solver)

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        if self._gpu_writer is not None:
            self._gpu_writer.close()
            self._gpu_writer = None
        if self._cpu_fallback is not None:
            self._cpu_fallback.on_rebuild(robot)
            return
        if robot._layer.is_applied() and robot._prim_paths:
            self.on_layer_changed(robot, True)

    def on_frame_update(self, robot: "GeometricRobot") -> None:
        if self._cpu_fallback is not None:
            self._cpu_fallback.on_frame_update(robot)
            return
        if self._repush_frames <= 0 or not robot._layer.is_applied():
            self._usd_sync_pending = False
            return
        self._usd_sync_pending = False
        self._repush_frames -= 1
        gpu_writer = self._get_gpu_writer(robot)
        if gpu_writer is not None:
            try:
                sc = robot.scene
                gpu_writer.write_body_q(sc.newton_state.body_q, int(sc.newton_model.body_count))
            except Exception as exc:
                self._repush_frames = 0
                self._gpu_writer = None
                log_warn(f"GPU Fabric への再送に失敗した: {exc}")

    def close(self) -> None:
        if self._gpu_writer is not None:
            self._gpu_writer.close()
            self._gpu_writer = None
        if self._cpu_fallback is not None:
            self._cpu_fallback.close()
            self._cpu_fallback = None


# ==============================================================================
# 複数台バッチ View 用パイプライン (BatchExecutionPipeline)
# ==============================================================================


class BatchExecutionPipeline(ABC):
    """複数台 `GeometricRobotView` 用の順運動学評価・一括書き込み・USD フラッシュを受け持つ抽象基底。"""

    kind: PipelineKind

    @abstractmethod
    def push(self, view: "GeometricRobotView") -> None:
        """全 N 台の `view._q`・`view._base` から順運動学を評価し、各単体ロボットとステージへ反映する。"""

    @abstractmethod
    def ensure_world(self, view: "GeometricRobotView") -> None:
        """遅延していた `view._world` `(N, num_links, 4, 4)` が未計算であれば最新化し、各ロボットへ共有する。"""

    @abstractmethod
    def flush_to_usd(self, view: "GeometricRobotView") -> bool:
        """未反映の全 N 台分の姿勢を USD Sublayer へ一括書き出しする。"""

    @abstractmethod
    def on_layer_changed(self, view: "GeometricRobotView", applied: bool) -> None:
        """共有 `GeometricLayer` 適用時のフック。"""

    def on_colliders_reloaded(self) -> None:
        """コライダー再読込時に GPU Fabric ライター等をリセットするフック。"""

    def on_frame_update(self, view: "GeometricRobotView") -> None:
        """Kit の毎フレーム更新時の再送フック。"""

    def close(self) -> None:
        """保持している Fabric / GPU リソースを解放する。"""


def _sync_robots_eager(view: "GeometricRobotView") -> None:
    for i, robot in enumerate(view._robots):
        robot._q, robot._base, robot._world = view._q[i], view._base[i], view._world[i]
        robot._world_dirty = False


class BatchUsdOnlyPipeline(BatchExecutionPipeline):
    """複数台用 経路 3 (`"usd_only"`): バッチ CPU NumPy 順運動学 + USD Sublayer 一括書き込み。"""

    kind: PipelineKind = "usd_only"

    def push(self, view: "GeometricRobotView") -> None:
        view._world = view._base[:, None] @ view._model.forward_kinematics(view._q, resolve_mimic=False)
        view._world_dirty = False
        _sync_robots_eager(view)
        if not view._layer.is_applied() or not view._prim_paths:
            return
        flat_world = view._world[:, view._prim_link_indices].reshape(-1, 4, 4)
        view._usd_writer.write(view._solver, flat_world)

    def ensure_world(self, view: "GeometricRobotView") -> None:
        if view._world_dirty:
            view._world = view._base[:, None] @ view._model.forward_kinematics(view._q, resolve_mimic=False)
            view._world_dirty = False
            _sync_robots_eager(view)

    def flush_to_usd(self, view: "GeometricRobotView") -> bool:
        return False

    def on_layer_changed(self, view: "GeometricRobotView", applied: bool) -> None:
        if applied:
            view._solver.refresh()
            self.push(view)


class BatchCpuFabricPipeline(BatchExecutionPipeline):
    """複数台用 経路 1 (`"cpu_fabric"`): バッチ CPU NumPy 順運動学 + CPU `GeometricFabricWriter` 一括書き込み。"""

    kind: PipelineKind = "cpu_fabric"

    def __init__(self) -> None:
        self._fabric_writer: GeometricFabricWriter | None = None
        self._fabric_failed: bool = False
        self._usd_dirty: bool = False
        self._usd_sync_pending: bool = True
        self._repush_frames: int = 3

    def _get_fabric(self, view: "GeometricRobotView") -> GeometricFabricWriter | None:
        if self._fabric_writer is None and not self._fabric_failed:
            try:
                self._fabric_writer = GeometricFabricWriter(view._robots[0].stage, view._prim_paths)
            except Exception as exc:
                self._fabric_failed = True
                log_warn(f"View で Fabric に書けないため USD Sublayer 書き込みへフォールバック: {exc}")
        return self._fabric_writer

    def push(self, view: "GeometricRobotView") -> None:
        view._world = view._base[:, None] @ view._model.forward_kinematics(view._q, resolve_mimic=False)
        view._world_dirty = False
        _sync_robots_eager(view)
        if not view._layer.is_applied() or not view._prim_paths:
            return
        flat_world = view._world[:, view._prim_link_indices].reshape(-1, 4, 4)
        fabric = self._get_fabric(view)
        if self._usd_sync_pending or fabric is None:
            view._usd_writer.write(view._solver, flat_world)
            self._usd_dirty = False
        else:
            self._usd_dirty = True
        if fabric is not None:
            fabric.write(view._solver, flat_world)

    def ensure_world(self, view: "GeometricRobotView") -> None:
        if view._world_dirty:
            view._world = view._base[:, None] @ view._model.forward_kinematics(view._q, resolve_mimic=False)
            view._world_dirty = False
            _sync_robots_eager(view)

    def flush_to_usd(self, view: "GeometricRobotView") -> bool:
        if not self._usd_dirty or not view._layer.is_applied():
            return False
        self.ensure_world(view)
        view._usd_writer.write(view._solver, view._world[:, view._prim_link_indices].reshape(-1, 4, 4))
        self._usd_dirty = False
        self._usd_sync_pending = True
        self._repush_frames = 2
        return True

    def on_layer_changed(self, view: "GeometricRobotView", applied: bool) -> None:
        if applied:
            view._solver.refresh()
            self._usd_sync_pending = True
            self._repush_frames = 3
            self.push(view)

    def on_frame_update(self, view: "GeometricRobotView") -> None:
        if self._repush_frames <= 0 or not view._layer.is_applied():
            self._usd_sync_pending = False
            return
        self._usd_sync_pending = False
        self._repush_frames -= 1
        fabric = self._get_fabric(view)
        if fabric is not None and view._prim_paths:
            try:
                self.ensure_world(view)
                fabric.write(view._solver, view._world[:, view._prim_link_indices].reshape(-1, 4, 4))
            except Exception as exc:
                self._repush_frames = 0
                self._fabric_writer = None
                log_warn(f"View の Fabric 再送に失敗した: {exc}")

    def close(self) -> None:
        if self._fabric_writer is not None:
            self._fabric_writer.close()
            self._fabric_writer = None


class BatchGpuFabricPipeline(BatchExecutionPipeline):
    """複数台用 経路 2 (`"gpu_fabric"`): Newton GPU バッチ順運動学 + GPU 直接 Fabric 書き込み + 遅延 CPU 読み戻し。"""

    kind: PipelineKind = "gpu_fabric"

    def __init__(self) -> None:
        self._gpu_writer: GeometricGpuFabricWriter | None = None
        self._gpu_failed: bool = False
        self._cpu_fallback: BatchCpuFabricPipeline | None = None
        self._usd_dirty: bool = False
        self._usd_sync_pending: bool = True
        self._repush_frames: int = 3

    def _get_gpu_writer(self, view: "GeometricRobotView") -> GeometricGpuFabricWriter | None:
        if self._gpu_failed or not view._prim_paths:
            return None
        if self._gpu_writer is None:
            try:
                ns = view.newton_scene
                self._gpu_writer = GeometricGpuFabricWriter(
                    view._robots[0].stage,
                    view._prim_paths,
                    ns.prim_body_indices,
                    solver=view._solver,
                    device=ns.device,
                )
            except Exception as exc:
                self._gpu_failed = True
                self._cpu_fallback = BatchCpuFabricPipeline()
                log_warn(f"View で GPU Fabric 直接書き込みを使えないため BatchCpuFabricPipeline へフォールバック: {exc}")
                return None
        return self._gpu_writer

    def push(self, view: "GeometricRobotView") -> None:
        if self._cpu_fallback is not None:
            self._cpu_fallback.push(view)
            return
        if not view._layer.is_applied() or not view._prim_paths:
            view.newton_scene.eval_fk_batch(view._q, view._base, resolve_mimic=False, return_matrices=False)
            view._world_dirty = True
            for i, robot in enumerate(view._robots):
                robot._q, robot._base = view._q[i], view._base[i]
                robot._world_dirty = True
            return
        gpu_writer = self._get_gpu_writer(view)
        if gpu_writer is None and self._cpu_fallback is not None:
            self._cpu_fallback.push(view)
            return
        ns = view.newton_scene
        ns.eval_fk_batch(view._q, view._base, resolve_mimic=False, return_matrices=False)
        view._world_dirty = True
        for i, robot in enumerate(view._robots):
            robot._q, robot._base = view._q[i], view._base[i]
            robot._world_dirty = True
        if self._usd_sync_pending:
            self.ensure_world(view)
            view._usd_writer.write(view._solver, view._world[:, view._prim_link_indices].reshape(-1, 4, 4))
            self._usd_dirty = False
        else:
            self._usd_dirty = True
        if gpu_writer is not None:
            gpu_writer.write_body_q(ns.newton_state.body_q, int(ns.newton_model.body_count))

    def ensure_world(self, view: "GeometricRobotView") -> None:
        if not view._world_dirty:
            return
        if self._cpu_fallback is not None:
            self._cpu_fallback.ensure_world(view)
            return
        view._world = view.newton_scene.read_world_matrices()
        view._world_dirty = False
        _sync_robots_eager(view)

    def flush_to_usd(self, view: "GeometricRobotView") -> bool:
        if self._cpu_fallback is not None:
            return self._cpu_fallback.flush_to_usd(view)
        if not self._usd_dirty or not view._layer.is_applied():
            return False
        self.ensure_world(view)
        view._usd_writer.write(view._solver, view._world[:, view._prim_link_indices].reshape(-1, 4, 4))
        self._usd_dirty = False
        self._usd_sync_pending = True
        self._repush_frames = 2
        return True

    def on_layer_changed(self, view: "GeometricRobotView", applied: bool) -> None:
        if self._cpu_fallback is not None:
            self._cpu_fallback.on_layer_changed(view, applied)
            return
        if applied:
            view._solver.refresh()
            if self._gpu_writer is not None:
                self._gpu_writer.sync_from_solver(view._solver)
            self._usd_sync_pending = True
            self._repush_frames = 3
            self.push(view)

    def on_colliders_reloaded(self) -> None:
        if self._gpu_writer is not None:
            self._gpu_writer.close()
            self._gpu_writer = None

    def on_frame_update(self, view: "GeometricRobotView") -> None:
        if self._cpu_fallback is not None:
            self._cpu_fallback.on_frame_update(view)
            return
        if self._repush_frames <= 0 or not view._layer.is_applied():
            self._usd_sync_pending = False
            return
        self._usd_sync_pending = False
        self._repush_frames -= 1
        gpu_writer = self._get_gpu_writer(view)
        if gpu_writer is not None:
            try:
                ns = view.newton_scene
                gpu_writer.write_body_q(ns.newton_state.body_q, int(ns.newton_model.body_count))
            except Exception as exc:
                self._repush_frames = 0
                self._gpu_writer = None
                log_warn(f"View の GPU Fabric 再送に失敗した: {exc}")

    def close(self) -> None:
        if self._gpu_writer is not None:
            self._gpu_writer.close()
            self._gpu_writer = None
        if self._cpu_fallback is not None:
            self._cpu_fallback.close()
            self._cpu_fallback = None


# ==============================================================================
# ファクトリ関数
# ==============================================================================


def create_single_pipeline(spec: PipelineKind | SingleExecutionPipeline | None) -> SingleExecutionPipeline:
    """パイプライン識別子または既存インスタンスから単体用 `SingleExecutionPipeline` を生成する。"""
    if isinstance(spec, SingleExecutionPipeline):
        return spec
    kind = "cpu_fabric" if spec is None else spec
    if kind not in get_args(PipelineKind):
        raise ValueError(f"pipeline は {get_args(PipelineKind)} のどれか: {kind!r}")
    if kind == "cpu_fabric":
        return CpuFabricPipeline()
    if kind == "gpu_fabric":
        return GpuFabricPipeline()
    return UsdOnlyPipeline()


def create_batch_pipeline(spec: PipelineKind | BatchExecutionPipeline | None) -> BatchExecutionPipeline:
    """パイプライン識別子または既存インスタンスから複数台用 `BatchExecutionPipeline` を生成する。"""
    if isinstance(spec, BatchExecutionPipeline):
        return spec
    kind = "cpu_fabric" if spec is None else spec
    if kind not in get_args(PipelineKind):
        raise ValueError(f"pipeline は {get_args(PipelineKind)} のどれか: {kind!r}")
    if kind == "cpu_fabric":
        return BatchCpuFabricPipeline()
    if kind == "gpu_fabric":
        return BatchGpuFabricPipeline()
    return BatchUsdOnlyPipeline()
