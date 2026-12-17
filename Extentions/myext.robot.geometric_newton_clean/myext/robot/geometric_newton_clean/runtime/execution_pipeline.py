"""順運動学 (FK) とステージ書き込み (Fabric / GPU Fabric / USD) の Strategy パイプライン群。

このモジュールの役割:
    `GeometricRobot.set_dof_positions()` や `GeometricRobotView.set_dof_positions()` で関節値が更新された後に、
    「どのデバイス (CPU NumPy / Newton GPU) で各リンクの 4x4 ワールド行列を計算し、
    どの書き込み口 (Fabric CPU / Fabric GPU 直接 / USD Sublayer) へ反映するか」を専任で実行するモジュール。

3 つのパイプラインと選び方:
    1. `"cpu_fabric"` (`CpuFabricPipeline` / `BatchCpuFabricPipeline`, 既定):
       CPU NumPy で順運動学 (`model.forward_kinematics`) を計算し、描画キャッシュ `Fabric` へ書き込む。
       USD を毎フレーム書き換えないため高速で、単体〜十数台の制御に向く。
    2. `"gpu_fabric"` (`GpuFabricPipeline` / `BatchGpuFabricPipeline`):
       Newton の GPU カーネル (`newton.eval_fk`) で順運動学を計算し、CPU へ行列を戻さず Warp GPU カーネルから直接
       `omni:fabric:localMatrix` へ書き込む。多軸ロボットや数十〜千台のバッチ駆動で最速になる。
       CPU 側の `robot._world` 配列は必要になったとき (`get_link_world_matrices()` 等) だけ `ensure_world()` で遅延読み戻しする。
    3. `"usd_only"` (`UsdOnlyPipeline` / `BatchUsdOnlyPipeline`):
       CPU NumPy で順運動学を計算し、`GeometricLayer` の USD Sublayer へ毎回直接書き込む。
       Kit を起動しない純 OpenUSD 単体テスト (`tests_pure`) や、USD 属性を直接読む外部ツールとの連携に使う。

なぜ Fabric 系パイプラインに `_usd_dirty` / `_usd_sync_pending` / `_repush_frames` の 3 変数があるのか (重要背景):
    Kit の描画エンジン (Fabric Scene Delegate = FSD) は、USD レイヤーに書き込みが起きると「次の 1〜2 回の `app.update()`」で
    USD 上の値を Fabric 側へ遅延コピーして上書きする仕組みを持っている。
    そのため、たとえば:
        1. `flush_to_usd()` や `layer.apply()` で姿勢 A を USD Sublayer に書き込む
        2. 直後に `set_dof_positions()` で姿勢 B を Fabric だけに書き込む (USD には姿勢 A が残っている)
        3. `app.update()` を呼ぶ
    という順序で動かすと、FSD が「さっき USD に書かれた古い姿勢 A」を Fabric に遅れてコピーしてしまい、
    画面上のロボットが 1 フレームだけ古い姿勢 A に巻き戻る (約 1.3 m 飛ぶちらつきが起きる)。

    これを `0.000000 m` に抑え込むため、Fabric 系パイプラインでは次の 3 つの状態フラグを管理している:
        - `_usd_dirty`:
          「Fabric だけを更新して、まだ USD Sublayer には書き出していない最新姿勢がある」ことを表すフラグ。
          `flush_to_usd()` はこのフラグが `True` のときだけ実際に USD 書き込みを実行する。
        - `_usd_sync_pending`:
          「直前に USD Sublayer を書き換えたばかりで、まだ 1 回も `app.update()` が回っていない」ことを表すフラグ。
          この間にさらに `set_dof_positions()` が呼ばれた場合は、USD 側が古い値のままだと次の `app.update()` で
          巻き戻されるため、そのフレームに限って USD Sublayer 側も最新姿勢で一緒に更新する。
        - `_repush_frames`:
          USD 書き込み後の 2〜3 回の `app.update()` (`on_frame_update`) において、FSD の遅延コピーが走った直後に
          もう一度最新の姿勢を Fabric へ上書き再送するための残りフレーム数カウンタ。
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
    """単体 `GeometricRobot` の順運動学評価・ステージ書き込み・USD フラッシュ・再送同期を受け持つ抽象基底クラス。"""

    kind: PipelineKind

    @property
    def pending_render_sync_frames(self) -> int:
        """USD 書き込み直後の Fabric 再送残りフレーム数 (`0` なら描画キャッシュの同期が完了している)。"""
        return 0

    @abstractmethod
    def push(self, robot: "GeometricRobot") -> None:
        """現在の `robot._q` (mimic 解決済み) と `robot._base` から順運動学を評価し、ステージへ姿勢を書き込む。"""

    @abstractmethod
    def ensure_world(self, robot: "GeometricRobot") -> None:
        """遅延評価になっていた CPU 側の `robot._world` `(num_links, 4, 4)` が未更新であれば最新化する。"""

    @abstractmethod
    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        """Fabric のみに書かれて未反映だった姿勢を USD Sublayer へ書き出す。実際に書き込んだら `True` を返す。"""

    @abstractmethod
    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        """`GeometricLayer` が適用 (`applied=True`) または解除 (`applied=False`) された直後の初期書き込み・解放を行う。"""

    def on_refresh(self, robot: "GeometricRobot") -> None:
        """ロボット外の親 Xform 移動に伴い `LocalPoseSolver.refresh()` が呼ばれた直後の同期フック。"""

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        """VariantSet 切替等によりロボットのリンク・関節構造が再構築された直後のフック。"""

    def on_frame_update(self, robot: "GeometricRobot") -> None:
        """Kit の毎フレーム更新イベント (`app.update()`) で呼ばれるフック (USD->Fabric 巻き戻り防止の再送用)。"""

    def close(self) -> None:
        """パイプラインが保持している Fabric / GPU ライター等のリソースを解放する。"""


class UsdOnlyPipeline(SingleExecutionPipeline):
    """経路 3 (`"usd_only"`): CPU NumPy 順運動学 + USD Sublayer 直接書き込み。

    特徴:
        Fabric を一切使わず毎回 USD Sublayer の `xformOp:transform:geometric` を直接書き換えるため、
        Kit を起動しない純 Python + OpenUSD 環境でもそのまま動作し、再送カウンタも不要な最小構成である。
    """

    kind: PipelineKind = "usd_only"

    def push(self, robot: "GeometricRobot") -> None:
        """CPU で全リンクのワールド行列を計算し、`GeometricLayer` 適用中なら USD Sublayer へ直接書き込む。"""
        # `robot._q` は呼び出し元 (`_set_positions_rad` / `batch_update`) で既に `resolve_mimic` 済みのため二重計算しない
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if not robot._layer.is_applied() or robot._closed or not robot._prim_paths:
            return
        # モデル上の全リンクには USD prim を持たない仮想フレームも含まれ得るため、`_prim_link_indices` で抽出して渡す
        robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])

    def ensure_world(self, robot: "GeometricRobot") -> None:
        """`robot._world_dirty` が立っている場合のみ CPU 順運動学で `robot._world` を再計算する。"""
        if robot._world_dirty:
            robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
            robot._world_dirty = False

    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        """`push()` のたびに毎回 USD Sublayer へ書き込み済みのため、追加フラッシュは常に不要 (`False`)。"""
        return False

    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        """Sublayer 適用時に現在姿勢を書き込み、解除時に `Sdf.AttributeSpec` キャッシュを破棄する。"""
        if applied:
            self.push(robot)
        else:
            robot._usd_writer.close()

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        """構造再構築後に新しいリンク prim 群へ現在の姿勢を書き込む。"""
        if robot._layer.is_applied() and robot._prim_paths:
            self.push(robot)


class CpuFabricPipeline(SingleExecutionPipeline):
    """経路 1 (`"cpu_fabric"`, 既定): CPU NumPy 順運動学 + CPU `GeometricFabricWriter` ローカル行列書き込み。

    特徴:
        通常フレームでは `GeometricFabricWriter` 経由で Fabric のみを更新し、USD 書込コストをゼロにする。
        `usdrt` が存在しない Kit 外ステージで誤って選ばれた場合のみ、警告を出して USD 書込へフォールバックする。
    """

    kind: PipelineKind = "cpu_fabric"

    def __init__(self) -> None:
        self._fabric_writer: GeometricFabricWriter | None = None
        # Kit 外環境などで `GeometricFabricWriter` の初期化に失敗した後は再試行しないためのフラグ
        self._fabric_failed: bool = False
        # Fabric 側だけ進み、USD Sublayer 側がまだ古い姿勢のまま残っていることを示すフラグ
        self._usd_dirty: bool = False
        # 直前に USD Sublayer を書き換えたばかりで、次の `app.update()` の FSD 同期を待っている状態フラグ
        self._usd_sync_pending: bool = False
        # `app.update()` ごとに Fabric へ最新姿勢を上書き再送する残りフレーム数
        self._repush_frames: int = 0

    @property
    def pending_render_sync_frames(self) -> int:
        return int(self._repush_frames)

    def _get_fabric(self, robot: "GeometricRobot") -> GeometricFabricWriter | None:
        """`GeometricFabricWriter` を初回呼び出し時に遅延生成して返す (失敗環境では `None`)。"""
        if self._fabric_writer is None and not self._fabric_failed:
            try:
                self._fabric_writer = GeometricFabricWriter(robot._stage, robot._prim_paths)
            except Exception as exc:
                # Kit 外の独立ステージ (`usdrt` 非対応) で呼ばれた場合は警告を出して USD 書込へフォールバックする
                self._fabric_failed = True
                log_warn(f"Fabric に書けない環境のため USD Sublayer 書き込みへフォールバック: {exc}")
        return self._fabric_writer

    def push(self, robot: "GeometricRobot") -> None:
        """CPU で順運動学を計算し、Fabric (および必要な過渡フレームのみ USD Sublayer) へ書き込む。"""
        robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
        robot._world_dirty = False
        if not robot._layer.is_applied() or robot._closed or not robot._prim_paths:
            return
        prim_world = robot._world[robot._prim_link_indices]
        fabric = self._get_fabric(robot)
        # 直前に `flush_to_usd()` 等で USD を触った同一フレーム内 (`_usd_sync_pending=True`) は、
        # 次の `app.update()` で古い USD 値が Fabric にコピーされて巻き戻るのを防ぐため USD も最新値に揃える
        if self._usd_sync_pending or fabric is None:
            robot._usd_writer.write(robot._solver, prim_world)
            self._usd_dirty = False
        else:
            # 通常フレームは USD を一切触らず、「USD は未反映」という印だけ残す
            self._usd_dirty = True
        if fabric is not None:
            fabric.write(robot._solver, prim_world)

    def ensure_world(self, robot: "GeometricRobot") -> None:
        """`CpuFabricPipeline` では `push()` で常に `_world` を即時計算するが、外部変更時用に最新化を保証する。"""
        if robot._world_dirty:
            robot._world = robot._base @ robot._model.forward_kinematics(robot._q, resolve_mimic=False)
            robot._world_dirty = False

    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        """未反映の最新姿勢を USD Sublayer へ書き出し、直後 2 フレームの巻き戻り防止再送を予約する。"""
        if not self._usd_dirty or not robot._layer.is_applied() or robot._closed:
            return False
        self.ensure_world(robot)
        robot._usd_writer.write(robot._solver, robot._world[robot._prim_link_indices])
        self._usd_dirty = False
        self._usd_sync_pending = True
        self._repush_frames = 2
        return True

    def on_layer_changed(self, robot: "GeometricRobot", applied: bool) -> None:
        """`GeometricLayer` 適用時は USD と Fabric の両方に初期姿勢を書き込み、3 フレーム再送を予約する。"""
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
        """Variant 切替等で対象 prim パス一覧が変わったため、旧 Fabric ライターを破棄して新構成で初期書き込みする。"""
        if self._fabric_writer is not None:
            self._fabric_writer.close()
            self._fabric_writer = None
        if robot._layer.is_applied() and robot._prim_paths:
            self.on_layer_changed(robot, True)

    def on_frame_update(self, robot: "GeometricRobot") -> None:
        """`app.update()` 時に予約フレーム数が残っていれば、FSD の遅延同期後に最新姿勢を Fabric へ再書き込みする。"""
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
        """保持している `GeometricFabricWriter` を解放する。"""
        if self._fabric_writer is not None:
            self._fabric_writer.close()
            self._fabric_writer = None


class GpuFabricPipeline(SingleExecutionPipeline):
    """経路 2 (`"gpu_fabric"`): Newton GPU 順運動学 + GPU 直接 Fabric 書き込み + 遅延 CPU 行列読み戻し。

    データの流れ (なぜ定常フレームで GPU -> CPU 転送が 0 バイトになるのか):
        1. `push()` で `robot.scene.eval_fk(..., return_matrices=False)` を呼び、GPU 上の `newton_state.body_q`
           だけを更新する (`robot._world` はまだ更新せず `robot._world_dirty = True` の印だけ付ける)。
        2. 続けて `GeometricGpuFabricWriter.write_body_q()` が Warp GPU カーネルを起動し、`newton_state.body_q` から
           直接 Fabric の `omni:fabric:localMatrix` へ書き込み、`IFabricHierarchy` でワールド姿勢を伝播する。
        3. ユーザーが `get_link_world_matrices()` や `flush_to_usd()` を呼んだときだけ `ensure_world()` が走り、
           その時点で初めて GPU から CPU の `robot._world` へ読み戻す。
    """

    kind: PipelineKind = "gpu_fabric"

    def __init__(self) -> None:
        self._gpu_writer: GeometricGpuFabricWriter | None = None
        self._gpu_failed: bool = False
        # CUDA 非対応環境や Kit 外ステージで呼ばれた場合のフォールバック先パイプライン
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
        """Newton body 番号と USD prim を対応づけた `GeometricGpuFabricWriter` を遅延生成する。"""
        if self._gpu_failed or not robot._prim_paths:
            return None
        if self._gpu_writer is None:
            try:
                sc = robot.scene
                # `model.links` 順の Newton body 番号配列から、USD prim を持つリンクの番号だけを抜き出して渡す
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
        """Newton GPU 上で順運動学を評価し、GPU から直接 Fabric の `localMatrix` を更新する。"""
        if self._cpu_fallback is not None:
            self._cpu_fallback.push(robot)
            return
        if not robot._layer.is_applied() or robot._closed or not robot._prim_paths:
            # Sublayer 未適用中でも、直後の Newton 干渉判定が最新姿勢を参照できるよう `eval_fk` だけは実行する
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
        # CPU 側の `robot._world` は未更新であることを記録し、定常ループでの DtoH コピーを省略する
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
        """CPU 側でリンク姿勢行列が必要になった時点で、GPU の `newton_state.body_q` から `robot._world` を読み戻す。"""
        if not robot._world_dirty:
            return
        if self._cpu_fallback is not None:
            self._cpu_fallback.ensure_world(robot)
            return
        robot._world = robot.scene.read_robot_world_matrices(robot)
        robot._world_dirty = False

    def flush_to_usd(self, robot: "GeometricRobot") -> bool:
        """必要なら GPU から `robot._world` を読み戻したうえで USD Sublayer へ書き出す。"""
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
        """`GeometricLayer` 適用時に初期姿勢を USD Sublayer と GPU Fabric の両方へ同期し、再送を予約する。"""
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
        """親 Xform の姿勢・スケールが変わった際に、GPU ライター内の親相対変換バッファを再転送する。"""
        if self._gpu_writer is not None:
            self._gpu_writer.sync_from_solver(robot._solver)

    def on_rebuild(self, robot: "GeometricRobot") -> None:
        """構造再構築時は prim に付けた Fabric タグ属性と body 番号対応が変わるため、旧 GPU ライターを破棄して再初期化する。"""
        if self._gpu_writer is not None:
            self._gpu_writer.close()
            self._gpu_writer = None
        if self._cpu_fallback is not None:
            self._cpu_fallback.on_rebuild(robot)
            return
        if robot._layer.is_applied() and robot._prim_paths:
            self.on_layer_changed(robot, True)

    def on_frame_update(self, robot: "GeometricRobot") -> None:
        """USD 書き込み直後の `app.update()` で FSD に上書きされた Fabric 姿勢を GPU から再送して巻き戻りを防ぐ。"""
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
        """GPU Fabric ライター (および付与した Fabric タグ属性) とフォールバック先を解放する。"""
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
    """複数台 `GeometricRobotView` (N 台一括) 用の順運動学評価・一括書き込み・USD フラッシュを受け持つ抽象基底クラス。"""

    kind: PipelineKind

    @abstractmethod
    def push(self, view: "GeometricRobotView") -> None:
        """全 N 台の `view._q` `(N, D)` と `view._base` `(N, 4, 4)` から順運動学を評価し、ステージへ一括反映する。"""

    @abstractmethod
    def ensure_world(self, view: "GeometricRobotView") -> None:
        """遅延していた `view._world` `(N, L, 4, 4)` が未計算であれば最新化し、各単体ロボットへスライスを共有する。"""

    @abstractmethod
    def flush_to_usd(self, view: "GeometricRobotView") -> bool:
        """未反映の全 N 台分の姿勢を単一の `Sdf.ChangeBlock` で USD Sublayer へ一括書き出しする。"""

    @abstractmethod
    def on_layer_changed(self, view: "GeometricRobotView", applied: bool) -> None:
        """共有 `GeometricLayer` が適用・解除されたときのフック。"""

    def on_colliders_reloaded(self) -> None:
        """`BatchedNewtonScene` が再構築されて body 番号配列が新しくなった際に GPU ライターをリセットするフック。"""

    def on_frame_update(self, view: "GeometricRobotView") -> None:
        """Kit の毎フレーム更新時の再送フック。"""

    def close(self) -> None:
        """保持している Fabric / GPU リソースを解放する。"""


def _sync_robots_eager(view: "GeometricRobotView") -> None:
    """View 側で計算済みのバッチ配列 `(N, ...)` の各行ビューを、配下の各 `GeometricRobot` インスタンスへ共有する。

    これにより `view.set_dof_positions(...)` の直後に `view.robots[i].get_link_world_poses()` を呼んでも、
    単体側の再計算なしで即座に i 台目の最新姿勢を参照できる。
    """
    for i, robot in enumerate(view._robots):
        robot._q, robot._base, robot._world = view._q[i], view._base[i], view._world[i]
        robot._world_dirty = False


class BatchUsdOnlyPipeline(BatchExecutionPipeline):
    """複数台用 経路 3 (`"usd_only"`): バッチ CPU NumPy 順運動学 + USD Sublayer 一括書き込み。"""

    kind: PipelineKind = "usd_only"

    def push(self, view: "GeometricRobotView") -> None:
        """全 N 台の順運動学を NumPy バッチ積で一括計算し、全ロボットのリンクを 1 回の `Sdf.ChangeBlock` で USD へ書く。"""
        # `view._base[:, None]` `(N, 1, 4, 4)` と FK 結果 `(N, L, 4, 4)` をブロードキャスト行列積で合成する
        view._world = view._base[:, None] @ view._model.forward_kinematics(view._q, resolve_mimic=False)
        view._world_dirty = False
        _sync_robots_eager(view)
        if not view._layer.is_applied() or not view._prim_paths:
            return
        # `(N, K_prim, 4, 4)` を `(N * K_prim, 4, 4)` に平坦化し、`view._prim_paths` の並びと 1 対 1 に対応させて一括書込する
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
        # View 生成直後の初回 `push()` で USD Sublayer の初期姿勢と Fabric の初期姿勢を一致させるため `True` / `3` で始める
        self._usd_sync_pending: bool = True
        self._repush_frames: int = 3

    def _get_fabric(self, view: "GeometricRobotView") -> GeometricFabricWriter | None:
        """全 N 台分のリンク prim パスを束ねた単一の `GeometricFabricWriter` を遅延生成する。"""
        if self._fabric_writer is None and not self._fabric_failed:
            try:
                self._fabric_writer = GeometricFabricWriter(view._robots[0].stage, view._prim_paths)
            except Exception as exc:
                self._fabric_failed = True
                log_warn(f"View で Fabric に書けないため USD Sublayer 書き込みへフォールバック: {exc}")
        return self._fabric_writer

    def push(self, view: "GeometricRobotView") -> None:
        """全 N 台のワールド行列を CPU バッチ計算し、Fabric (および過渡同期フレームのみ USD) へ一括書き込みする。"""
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
    """複数台用 経路 2 (`"gpu_fabric"`): Newton GPU バッチ順運動学 (`CUDA Graph`) + GPU 直接 Fabric 書き込み + 遅延 CPU 読み戻し。

    大台数 (例: 6 軸 256〜1,000 台) で高速になる理由:
        - `BatchedNewtonScene.eval_fk_batch(..., return_matrices=False)` が録画済み `CUDA Graph` 1 発で全 N 台の
          `newton_state.body_q` を GPU 上で更新する。
        - `GeometricGpuFabricWriter` が全 `N * K_prim` 個のリンクの `omni:fabric:localMatrix` を 1 つの Warp カーネルで
          直接更新し、`512` prim 以上では `IFabricHierarchy.update_world_xforms_gpu()` でワールド座標伝播まで GPU 完結させる。
        - 定常フレームでは CPU 側の `view._world` を計算・転送せず (`_world_dirty = True` のみ)、GPU -> CPU 転送を 0 バイトに保つ。
    """

    kind: PipelineKind = "gpu_fabric"

    def __init__(self) -> None:
        self._gpu_writer: GeometricGpuFabricWriter | None = None
        self._gpu_failed: bool = False
        self._cpu_fallback: BatchCpuFabricPipeline | None = None
        self._usd_dirty: bool = False
        self._usd_sync_pending: bool = True
        self._repush_frames: int = 3

    def _get_gpu_writer(self, view: "GeometricRobotView") -> GeometricGpuFabricWriter | None:
        """`BatchedNewtonScene.prim_body_indices` (全 N 台分の通し body 番号) を束ねた GPU Fabric ライターを遅延生成する。"""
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
        """全 N 台の GPU 順運動学を実行し、GPU から直接 Fabric を更新する (各単体ロボットへは `_world_dirty=True` を伝播)。"""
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
        # 各単体ロボット側にも最新の `_q` / `_base` ビューを渡しつつ、`_world` 読み取り時には View 側の `_ensure_world` を呼ばせる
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
        """CPU 側で行列参照が要求されたときだけ、全 N 台分の `body_q` を一括で CPU `view._world` へ読み戻す。"""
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
# パイプライン生成ファクトリ関数
# ==============================================================================


def create_single_pipeline(spec: PipelineKind | SingleExecutionPipeline | None) -> SingleExecutionPipeline:
    """パイプライン名文字列 (`"cpu_fabric"` / `"gpu_fabric"` / `"usd_only"`) または既存インスタンスから単体用パイプラインを返す。"""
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
    """パイプライン名文字列 (`"cpu_fabric"` / `"gpu_fabric"` / `"usd_only"`) または既存インスタンスから複数台 View 用パイプラインを返す。"""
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
