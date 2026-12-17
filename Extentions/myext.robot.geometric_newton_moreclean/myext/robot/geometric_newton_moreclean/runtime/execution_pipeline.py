"""順運動学 (FK) とステージ書き込み (Fabric / GPU Fabric / USD) の Strategy パイプライン群 (過剰防衛除去版)。

このモジュールの役割:
    関節角度の更新後に「どのデバイスで順運動学を評価し、どのステージ書き込み口へ反映するか」を実行する。
    `moreclean` 版では、読解を難しくしていた **「暗黙の多段自動フォールバック (`GpuFabric -> CpuFabric -> UsdWriter`)」**
    と **「フレーム再送時の `try ... except Exception:` 握りつぶし」** をすべて撤去している。
    指定されたパイプラインは、その名前どおりの単一経路だけを一直線に実行する (Kit 外の純 OpenUSD 環境では明示的に `"usd_only"` を使う)。

3 つのパイプライン:
    1. `"cpu_fabric"` (`CpuFabricPipeline` / `BatchCpuFabricPipeline`, 既定):
       CPU NumPy で順運動学 (`model.forward_kinematics`) を計算し、描画キャッシュ `Fabric` へ書き込む。
    2. `"gpu_fabric"` (`GpuFabricPipeline` / `BatchGpuFabricPipeline`):
       Newton GPU (`newton.eval_fk`) で順運動学を計算し、Warp カーネルで直接 `omni:fabric:localMatrix` へ書き込む。
       CPU の `_world` 行列は、読み取り API が呼ばれたときだけ `ensure_world()` で GPU から遅延読み戻しする。
    3. `"usd_only"` (`UsdOnlyPipeline` / `BatchUsdOnlyPipeline`):
       CPU NumPy で順運動学を計算し、`GeometricLayer` の USD Sublayer へ毎回直接書き込む (Kit 外の単体テスト用)。

`_FabricSyncTracker` が存在する理由 (これだけは防衛ではなく Kit の実機仕様に対する必須同期):
    Kit の描画同期 (Fabric Scene Delegate = FSD) は、USD Sublayer に値が書かれると「次の 1〜2 回の `app.update()`」で
    USD 上の値を Fabric へ遅れてコピーして上書きする。
    そのため `flush_to_usd()` や `layer.apply()` で USD を書いた直後に Fabric だけ新しい姿勢へ進めると、次の `app.update()` で
    古い USD 値に上書きされて 1 フレームだけ古い姿勢へ巻き戻ってしまう。
    `_FabricSyncTracker` はこの状態遷移を 1 箇所に集約し、全 4 つの Fabric 系パイプラインで共通利用する。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Literal, get_args

from ..usd.writer import GeometricFabricWriter, GeometricGpuFabricWriter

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


class _FabricSyncTracker:
    """USD Sublayer と Fabric 間の書き込みタイミング差による「1 フレーム姿勢巻き戻り」を防ぐ状態管理クラス。

    管理する 3 つの状態:
        - `usd_dirty`:
          Fabric 側だけ最新姿勢へ更新しており、USD Sublayer 側にはまだ書き出していない状態なら `True`。
        - `usd_sync_pending`:
          直前に USD Sublayer を書き換えたばかりで、まだ 1 回も `app.update()` が回っていない状態なら `True`。
          この間にさらに `push()` が呼ばれたら、USD 側も最新値に揃えておかないと次の `app.update()` で古い値に潰される。
        - `repush_frames`:
          USD 書き込み後の数フレーム間、`app.update()` のたびに最新姿勢を Fabric へ上書き再送する残り回数。
    """

    def __init__(self, *, initial_repush: int = 0) -> None:
        self.usd_dirty: bool = False
        self.usd_sync_pending: bool = initial_repush > 0
        self.repush_frames: int = int(initial_repush)

    def on_push(self) -> bool:
        """`push()` 呼び出し時に「今回のフレームは USD Sublayer にも同時書き込みすべきか」を判定して状態を更新する。"""
        if self.usd_sync_pending:
            self.usd_dirty = False
            return True
        self.usd_dirty = True
        return False

    def mark_usd_written(self, *, repush_frames: int) -> None:
        """USD Sublayer への書き込み完了を記録し、直後の `repush_frames` フレーム分の Fabric 再送を予約する。"""
        self.usd_dirty = False
        self.usd_sync_pending = True
        self.repush_frames = int(repush_frames)

    def consume_frame_repush(self, *, layer_applied: bool) -> bool:
        """`app.update()` 時に 1 フレーム分の再送予約を消費し、今フレーム Fabric へ再送すべきなら `True` を返す。"""
        if self.repush_frames <= 0 or not layer_applied:
            self.usd_sync_pending = False
            return False
        self.usd_sync_pending = False
        self.repush_frames -= 1
        return True

    def reset(self) -> None:
        """Sublayer 解除時にすべての未反映フラグと再送予約をクリアする。"""
        self.usd_dirty = False
        self.usd_sync_pending = False
        self.repush_frames = 0


# ==============================================================================
# 単体ロボット用パイプライン (SingleExecutionPipeline)
# ==============================================================================


class SingleExecutionPipeline(ABC):
    """単体 `GeometricRobot` の順運動学評価・ステージ書き込み・USD フラッシュ・再送同期を受け持つ抽象基底クラス。"""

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
        """遅延していた CPU の `robot._world` `(num_links, 4, 4)` が未計算であれば最新化する。"""

    @abstractmethod
    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        """Fabric のみに書かれて未反映だった姿勢を USD Sublayer へ書き出す。実際に書き込んだら `True` を返す。"""

    @abstractmethod
    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        """`GeometricLayer` の適用・解除時に初期姿勢の書き込みやライターキャッシュ解放を行う。"""

    def on_refresh(self, robot: "GeometricRobot") -> None:
        """ロボット外の親 Xform 移動による `LocalPoseSolver.refresh()` 直後のフック。"""

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        """VariantSet 切替等によるロボット構造再構築時のフック。"""

    def on_frame_update(self, robot: "GeometricRobot") -> None:
        """Kit の毎フレーム更新 (`app.update()`) 時の巻き戻り防止再送フック。"""

    def close(self) -> None:
        """保持している Fabric / GPU リソースを解放する。"""


class UsdOnlyPipeline(SingleExecutionPipeline):
    """経路 3 (`"usd_only"`): CPU NumPy 順運動学 + USD Sublayer 直接書き込み (Kit 外テスト・USD ツール連携向け)。"""

    kind: PipelineKind = "usd_only"

    def push(self, robot: "GeometricRobot") -> None:
        """CPU で全リンクのワールド行列を計算し、Sublayer 適用中なら直接 USD 属性へ書き込む。"""
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if not robot._layer.is_applied() or robot._closed or not robot._prim_paths:
            return
        robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])

    def ensure_world(self, robot: "GeometricRobot") -> None:
        """`_world_dirty` が立っている場合のみ CPU 順運動学で `robot._world` を最新化する。"""
        if robot._world_dirty:
            robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
            robot._world_dirty = False

    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        """毎回 USD Sublayer へ直接書き込んでいるため、追加フラッシュは常に不要 (`False`)。"""
        return False

    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        """Sublayer 適用時に現在姿勢を書き込み、解除時に `Sdf.AttributeSpec` キャッシュを閉じる。"""
        if applied:
            self.push(robot)
        else:
            robot._usd_writer.close()

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        """構造再構築後に新しいリンク prim 群へ現在姿勢を書き込む。"""
        if robot._layer.is_applied() and robot._prim_paths:
            self.push(robot)


class CpuFabricPipeline(SingleExecutionPipeline):
    """経路 1 (`"cpu_fabric"`, 既定): CPU NumPy 順運動学 + CPU `GeometricFabricWriter` ローカル行列書き込み。"""

    kind: PipelineKind = "cpu_fabric"

    def __init__(self) -> None:
        self._fabric_writer: GeometricFabricWriter | None = None
        self._sync = _FabricSyncTracker()

    @property
    def pending_render_sync_frames(self) -> int:
        return self._sync.repush_frames

    def _writer(self, robot: "GeometricRobot") -> GeometricFabricWriter:
        """`GeometricFabricWriter` を初回アクセス時に生成して返す (Kit 外で呼ばれた場合は暗黙降格せず例外を送出する)。"""
        if self._fabric_writer is None:
            self._fabric_writer = GeometricFabricWriter(robot._stage, robot._prim_paths)
        return self._fabric_writer

    def push(self, robot: "GeometricRobot") -> None:
        """CPU で順運動学を計算し、Fabric (および直前に USD 書込があった過渡フレームのみ USD) へ書き込む。"""
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if not robot._layer.is_applied() or robot._closed or not robot._prim_paths:
            return
        prim_world = robot._world[robot._prim_link_indices]
        if self._sync.on_push():
            robot._usd_writer.write(robot._solver, prim_world)
        self._writer(robot).write(robot._solver, prim_world)

    def ensure_world(self, robot: "GeometricRobot") -> None:
        """`_world_dirty` が立っている場合のみ CPU 順運動学で `robot._world` を最新化する。"""
        if robot._world_dirty:
            robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
            robot._world_dirty = False

    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        """未反映の姿勢を USD Sublayer へ書き出し、直後 2 フレームの Fabric 再送を予約する。"""
        if not self._sync.usd_dirty or not robot._layer.is_applied() or robot._closed:
            return False
        self.ensure_world(robot)
        robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])
        self._sync.mark_usd_written(repush_frames=2)
        return True

    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        """Sublayer 適用時に USD と Fabric の両方へ初期姿勢を書き込み、3 フレームの再送を予約する。"""
        if not applied:
            robot._usd_writer.close()
            self._sync.reset()
            return
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if robot._prim_paths:
            prim_world = robot._world[robot._prim_link_indices]
            robot._usd_writer.write(robot._solver, prim_world)
            self._writer(robot).write(robot._solver, prim_world)
        self._sync.mark_usd_written(repush_frames=3)

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        """構造再構築でリンク prim 一覧が変わったため、Fabric ライターを作り直して初期書き込みする。"""
        if self._fabric_writer is not None:
            self._fabric_writer.close()
            self._fabric_writer = None
        if robot._layer.is_applied() and robot._prim_paths:
            self.on_layer_changed(robot, True)

    def on_frame_update(self, robot: "GeometricRobot") -> None:
        """`app.update()` ごとに再送予約を消費し、FSD による古い USD 値の遅延上書きを最新姿勢で塗り直す。"""
        if not self._sync.consume_frame_repush(layer_applied=robot._layer.is_applied()):
            return
        if robot._prim_paths:
            self.ensure_world(robot)
            self._writer(robot).write(robot._solver, robot._world[robot._prim_link_indices])

    def close(self) -> None:
        """保持している `GeometricFabricWriter` を解放する。"""
        if self._fabric_writer is not None:
            self._fabric_writer.close()
            self._fabric_writer = None


class GpuFabricPipeline(SingleExecutionPipeline):
    """経路 2 (`"gpu_fabric"`): Newton GPU 順運動学 + GPU 直接 Fabric 書き込み + 遅延 CPU 行列読み戻し。"""

    kind: PipelineKind = "gpu_fabric"

    def __init__(self) -> None:
        self._gpu_writer: GeometricGpuFabricWriter | None = None
        self._sync = _FabricSyncTracker()

    @property
    def pending_render_sync_frames(self) -> int:
        return self._sync.repush_frames

    def _writer(self, robot: "GeometricRobot") -> GeometricGpuFabricWriter:
        """Newton body 番号と USD prim を結びつけた `GeometricGpuFabricWriter` を初回アクセス時に生成して返す。"""
        if self._gpu_writer is None:
            sc = robot.scene
            body_indices = sc.get_robot_body_indices(robot)[robot._prim_link_indices]
            self._gpu_writer = GeometricGpuFabricWriter(
                robot._stage,
                robot._prim_paths,
                body_indices,
                solver=robot._solver,
                device=sc.device,
            )
        return self._gpu_writer

    def push(self, robot: "GeometricRobot") -> None:
        """Newton GPU 上で順運動学を評価し、CPU を経由せず直接 Fabric の `localMatrix` を更新する。"""
        sc = robot.scene
        sc.eval_fk(robot, robot._q, base_matrix=robot._base, resolve_mimic=False, return_matrices=False)
        # 定常ループでは GPU -> CPU の行列コピーを行わず、必要になったときだけ `ensure_world()` で読み戻す
        robot._world_dirty = True
        if not robot._layer.is_applied() or robot._closed or not robot._prim_paths:
            return
        if self._sync.on_push():
            self.ensure_world(robot)
            robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])
        self._writer(robot).write_body_q(sc.newton_state.body_q, int(sc.newton_model.body_count))

    def ensure_world(self, robot: "GeometricRobot") -> None:
        """CPU 側で `robot._world` が参照された時点で、GPU の `newton_state.body_q` から 4x4 行列を読み戻す。"""
        if robot._world_dirty:
            robot._world = robot.scene.read_robot_world_matrices(robot)
            robot._world_dirty = False

    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        """必要なら GPU から `robot._world` を読み戻したうえで USD Sublayer へ書き出す。"""
        if not self._sync.usd_dirty or not robot._layer.is_applied() or robot._closed:
            return False
        self.ensure_world(robot)
        robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])
        self._sync.mark_usd_written(repush_frames=2)
        return True

    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        """Sublayer 適用時に初期姿勢を USD と GPU Fabric の両方へ書き込み、3 フレームの再送を予約する。"""
        if not applied:
            robot._usd_writer.close()
            self._sync.reset()
            return
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if robot._prim_paths:
            robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])
        self._sync.mark_usd_written(repush_frames=3)
        self.push(robot)

    def on_refresh(self, robot: "GeometricRobot") -> None:
        """親 Xform の移動・スケール変更後に GPU ライター側の親相対変換バッファを更新する。"""
        if self._gpu_writer is not None:
            self._gpu_writer.sync_from_solver(robot._solver)

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        """構造再構築時は Fabric タグ属性と Newton body 番号が変わるため、旧 GPU ライターを閉じて再初期化する。"""
        if self._gpu_writer is not None:
            self._gpu_writer.close()
            self._gpu_writer = None
        if robot._layer.is_applied() and robot._prim_paths:
            self.on_layer_changed(robot, True)

    def on_frame_update(self, robot: "GeometricRobot") -> None:
        """USD 書き込み直後の `app.update()` で FSD に上書きされた Fabric 姿勢を GPU から直接再送する。"""
        if not self._sync.consume_frame_repush(layer_applied=robot._layer.is_applied()):
            return
        if robot._prim_paths:
            sc = robot.scene
            self._writer(robot).write_body_q(sc.newton_state.body_q, int(sc.newton_model.body_count))

    def close(self) -> None:
        """GPU Fabric ライターと付与した Fabric タグ属性を解放する。"""
        if self._gpu_writer is not None:
            self._gpu_writer.close()
            self._gpu_writer = None


# ==============================================================================
# 複数台バッチ View 用パイプライン (BatchExecutionPipeline)
# ==============================================================================


class BatchExecutionPipeline(ABC):
    """複数台 `GeometricRobotView` (N 台一括) 用の順運動学評価・一括書き込み・USD フラッシュを受け持つ抽象基底クラス。"""

    kind: PipelineKind

    @abstractmethod
    def push(self, view: "GeometricRobotView") -> None:
        """全 N 台の `view._q`・`view._base` から順運動学を評価し、ステージへ一括反映する。"""

    @abstractmethod
    def ensure_world(self, view: "GeometricRobotView") -> None:
        """遅延していた `view._world` `(N, num_links, 4, 4)` が未計算であれば最新化し、各ロボットへスライスを共有する。"""

    @abstractmethod
    def flush_to_usd(self, view: "GeometricRobotView") -> bool:
        """未反映の全 N 台分の姿勢を単一の `Sdf.ChangeBlock` で USD Sublayer へ一括書き出しする。"""

    @abstractmethod
    def on_layer_changed(self, view: "GeometricRobotView", applied: bool) -> None:
        """共有 `GeometricLayer` 適用・解除時のフック。"""

    def on_colliders_reloaded(self) -> None:
        """`BatchedNewtonScene` 再構築時に GPU ライターをリセットするフック。"""

    def on_frame_update(self, view: "GeometricRobotView") -> None:
        """Kit の毎フレーム更新時の巻き戻り防止再送フック。"""

    def close(self) -> None:
        """保持している Fabric / GPU リソースを解放する。"""


def _sync_robots_eager(view: "GeometricRobotView") -> None:
    """View のバッチ配列 `(N, ...)` の各行ビューを配下の各 `GeometricRobot` へ共有し、単体参照時の再計算を省く。"""
    for i, robot in enumerate(view._robots):
        robot._q, robot._base, robot._world = view._q[i], view._base[i], view._world[i]
        robot._world_dirty = False


class BatchUsdOnlyPipeline(BatchExecutionPipeline):
    """複数台用 経路 3 (`"usd_only"`): バッチ CPU NumPy 順運動学 + USD Sublayer 一括書き込み。"""

    kind: PipelineKind = "usd_only"

    def push(self, view: "GeometricRobotView") -> None:
        """全 N 台の順運動学を CPU バッチ計算し、1 回の `Sdf.ChangeBlock` で全ロボットのリンクを USD へ書き込む。"""
        view._world = view._base[:, None] @ view._model.forward_kinematics(view._q, resolve_mimic=False)
        view._world_dirty = False
        _sync_robots_eager(view)
        if not view._layer.is_applied() or not view._prim_paths:
            return
        flat_world = view._world[:, view._prim_link_indices].reshape(-1, 4, 4)
        view._usd_writer.write(view._solver, flat_world)

    def ensure_world(self, view: "GeometricRobotView") -> None:
        """`_world_dirty` が立っている場合のみ CPU バッチ順運動学で `view._world` を最新化する。"""
        if view._world_dirty:
            view._world = view._base[:, None] @ view._model.forward_kinematics(view._q, resolve_mimic=False)
            view._world_dirty = False
            _sync_robots_eager(view)

    def flush_to_usd(self, view: "GeometricRobotView") -> bool:
        """毎回 USD Sublayer へ直接書き込み済みのため常に `False`。"""
        return False

    def on_layer_changed(self, view: "GeometricRobotView", applied: bool) -> None:
        """共有 Sublayer 適用時に親変換を更新して全台の初期姿勢を書き込む。"""
        if applied:
            view._solver.refresh()
            self.push(view)


class BatchCpuFabricPipeline(BatchExecutionPipeline):
    """複数台用 経路 1 (`"cpu_fabric"`): バッチ CPU NumPy 順運動学 + CPU `GeometricFabricWriter` 一括書き込み。"""

    kind: PipelineKind = "cpu_fabric"

    def __init__(self) -> None:
        self._fabric_writer: GeometricFabricWriter | None = None
        # View 構築直後の初回 `push()` で USD Sublayer と Fabric の初期姿勢を揃えるため `initial_repush=3` で開始する
        self._sync = _FabricSyncTracker(initial_repush=3)

    def _writer(self, view: "GeometricRobotView") -> GeometricFabricWriter:
        """全 N 台分のリンク prim パスを束ねた単一の `GeometricFabricWriter` を初回アクセス時に生成する。"""
        if self._fabric_writer is None:
            self._fabric_writer = GeometricFabricWriter(view._robots[0].stage, view._prim_paths)
        return self._fabric_writer

    def push(self, view: "GeometricRobotView") -> None:
        """全 N 台のワールド行列を CPU バッチ計算し、Fabric (および過渡同期フレームのみ USD) へ一括書き込みする。"""
        view._world = view._base[:, None] @ view._model.forward_kinematics(view._q, resolve_mimic=False)
        view._world_dirty = False
        _sync_robots_eager(view)
        if not view._layer.is_applied() or not view._prim_paths:
            return
        flat_world = view._world[:, view._prim_link_indices].reshape(-1, 4, 4)
        if self._sync.on_push():
            view._usd_writer.write(view._solver, flat_world)
        self._writer(view).write(view._solver, flat_world)

    def ensure_world(self, view: "GeometricRobotView") -> None:
        """`_world_dirty` が立っている場合のみ CPU バッチ順運動学で `view._world` を最新化する。"""
        if view._world_dirty:
            view._world = view._base[:, None] @ view._model.forward_kinematics(view._q, resolve_mimic=False)
            view._world_dirty = False
            _sync_robots_eager(view)

    def flush_to_usd(self, view: "GeometricRobotView") -> bool:
        """未反映の全 N 台分の姿勢を USD Sublayer へ一括書き出しし、2 フレームの再送を予約する。"""
        if not self._sync.usd_dirty or not view._layer.is_applied():
            return False
        self.ensure_world(view)
        view._usd_writer.write(view._solver, view._world[:, view._prim_link_indices].reshape(-1, 4, 4))
        self._sync.mark_usd_written(repush_frames=2)
        return True

    def on_layer_changed(self, view: "GeometricRobotView", applied: bool) -> None:
        """共有 Sublayer 適用時に USD と Fabric の両方へ全台の初期姿勢を書き込み、3 フレーム再送を予約する。"""
        if not applied:
            self._sync.reset()
            return
        view._solver.refresh()
        self._sync.mark_usd_written(repush_frames=3)
        self.push(view)

    def on_frame_update(self, view: "GeometricRobotView") -> None:
        """`app.update()` ごとに再送予約を消費し、FSD による古い USD 値の遅延上書きを塗り直す。"""
        if not self._sync.consume_frame_repush(layer_applied=view._layer.is_applied()):
            return
        if view._prim_paths:
            self.ensure_world(view)
            self._writer(view).write(view._solver, view._world[:, view._prim_link_indices].reshape(-1, 4, 4))

    def close(self) -> None:
        """保持している `GeometricFabricWriter` を解放する。"""
        if self._fabric_writer is not None:
            self._fabric_writer.close()
            self._fabric_writer = None


class BatchGpuFabricPipeline(BatchExecutionPipeline):
    """複数台用 経路 2 (`"gpu_fabric"`): Newton GPU バッチ順運動学 (`CUDA Graph`) + GPU 直接 Fabric 書き込み + 遅延 CPU 読み戻し。"""

    kind: PipelineKind = "gpu_fabric"

    def __init__(self) -> None:
        self._gpu_writer: GeometricGpuFabricWriter | None = None
        self._sync = _FabricSyncTracker(initial_repush=3)

    def _writer(self, view: "GeometricRobotView") -> GeometricGpuFabricWriter:
        """全 N 台分の通し Newton body 番号を束ねた単一の `GeometricGpuFabricWriter` を初回アクセス時に生成する。"""
        if self._gpu_writer is None:
            ns = view.newton_scene
            self._gpu_writer = GeometricGpuFabricWriter(
                view._robots[0].stage,
                view._prim_paths,
                ns.prim_body_indices,
                solver=view._solver,
                device=ns.device,
            )
        return self._gpu_writer

    def push(self, view: "GeometricRobotView") -> None:
        """全 N 台の GPU 順運動学を実行し、GPU から直接 Fabric を一括更新する (定常フレームの GPU->CPU 転送は 0 バイト)。"""
        ns = view.newton_scene
        ns.eval_fk_batch(view._q, view._base, resolve_mimic=False, return_matrices=False)
        view._world_dirty = True
        for i, robot in enumerate(view._robots):
            robot._q, robot._base = view._q[i], view._base[i]
            robot._world_dirty = True
        if not view._layer.is_applied() or not view._prim_paths:
            return
        if self._sync.on_push():
            self.ensure_world(view)
            view._usd_writer.write(view._solver, view._world[:, view._prim_link_indices].reshape(-1, 4, 4))
        self._writer(view).write_body_q(ns.newton_state.body_q, int(ns.newton_model.body_count))

    def ensure_world(self, view: "GeometricRobotView") -> None:
        """CPU 側で行列参照が要求された時点で、全 N 台分の `body_q` を一括で CPU `view._world` へ読み戻す。"""
        if view._world_dirty:
            view._world = view.newton_scene.read_world_matrices()
            view._world_dirty = False
            _sync_robots_eager(view)

    def flush_to_usd(self, view: "GeometricRobotView") -> bool:
        """必要なら GPU から `view._world` を読み戻したうえで USD Sublayer へ一括書き出しする。"""
        if not self._sync.usd_dirty or not view._layer.is_applied():
            return False
        self.ensure_world(view)
        view._usd_writer.write(view._solver, view._world[:, view._prim_link_indices].reshape(-1, 4, 4))
        self._sync.mark_usd_written(repush_frames=2)
        return True

    def on_layer_changed(self, view: "GeometricRobotView", applied: bool) -> None:
        """共有 Sublayer 適用時に親変換と GPU ライターを同期し、USD と GPU Fabric の両方へ初期姿勢を書き込む。"""
        if not applied:
            self._sync.reset()
            return
        view._solver.refresh()
        if self._gpu_writer is not None:
            self._gpu_writer.sync_from_solver(view._solver)
        self._sync.mark_usd_written(repush_frames=3)
        self.push(view)

    def on_colliders_reloaded(self) -> None:
        """`BatchedNewtonScene` の再構築で body 番号が変わるため、既存の GPU ライターを閉じて次回再生成させる。"""
        if self._gpu_writer is not None:
            self._gpu_writer.close()
            self._gpu_writer = None

    def on_frame_update(self, view: "GeometricRobotView") -> None:
        """USD 書き込み直後の `app.update()` で FSD に上書きされた Fabric 姿勢を GPU から直接再送する。"""
        if not self._sync.consume_frame_repush(layer_applied=view._layer.is_applied()):
            return
        if view._prim_paths:
            ns = view.newton_scene
            self._writer(view).write_body_q(ns.newton_state.body_q, int(ns.newton_model.body_count))

    def close(self) -> None:
        """GPU Fabric ライターと付与した Fabric タグ属性を解放する。"""
        if self._gpu_writer is not None:
            self._gpu_writer.close()
            self._gpu_writer = None


# ==============================================================================
# パイプライン生成ファクトリ関数
# ==============================================================================


def create_single_pipeline(spec: PipelineKind | SingleExecutionPipeline | None) -> SingleExecutionPipeline:
    """パイプライン識別子 (`"cpu_fabric"` / `"gpu_fabric"` / `"usd_only"`) または既存インスタンスから単体用パイプラインを返す。"""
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
    """パイプライン識別子 (`"cpu_fabric"` / `"gpu_fabric"` / `"usd_only"`) または既存インスタンスから複数台用パイプラインを返す。"""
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
