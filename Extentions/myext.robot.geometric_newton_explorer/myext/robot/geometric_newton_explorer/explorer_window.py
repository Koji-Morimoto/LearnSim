"""`GeometricRobot` と `GeometricRobotView` の全主要操作を 6 つの機能別タブで体験する GUI ウィンドウ。

タブ構成:
  - タブ ① [① 接続 & Layer]:
      任意の `.usd` / `.usda` / `.usdc` ファイル読み込み (ファイルピッカー付き)、体験ステージ 1 クリック生成、
      `GeometricRobot.from_articulation` オプション、`GeometricLayer` 非破壊切替
  - タブ ② [② 部位・関節 & Variant]:
      部位 (`Component`) 選択、関節角度スライダー、Mimic 自動追従・リミット監視、`VariantSet` 構成切替
  - タブ ③ [③ 干渉 & 自己干渉 Filter]:
      0 フレーム遅延の干渉・クリアランス判定、**現在姿勢の自己干渉ペアを一括 Filter 登録 / 個別解除**、コライダー描画
  - タブ ④ [④ 6DoF 即時 IK (位置+姿勢)]:
      **位置 (X / Y / Z [m]) と 姿勢 (Roll / Pitch / Yaw [deg] & 四元数 wxyz)**、および 3D Viewport 上の
      RGB ターゲット座標枠の移動 (`W`)・回転 (`E`) を**ボタン押下なしで即座に**関節へ反映するリアルタイム IK
  - タブ ⑤ [⑤ バッチ駆動 (View)]:
      `GeometricRobotView` + `BatchedNewtonScene` による複数台 (上限なし・`+N` / `-N` 差分増減対応) の一括 FK・
      GPU 直接 Fabric 書込・multi-world 一括干渉判定・実測レイテンシ計測、および単体 `with robot.batch_update():` の体験
  - タブ ⑥ [⑥ JSON・URDF & 履歴]:
      `robot.describe(indent=2)`、`collision_filter.to_json()`、`model_to_urdf()`、実行コード履歴の全文閲覧
  - 下段フッター (全タブ共通):
      直前の GUI 操作に対応する `myext.robot.geometric_newton` の Python API コード (Ctrl+C でコピー可能)
"""

from __future__ import annotations

import asyncio
import contextlib
import math
import os
from pathlib import Path
import time
from typing import Any, Callable, Iterator

import numpy as np
import omni.kit.app
import omni.ui as ui
import omni.usd
from pxr import Gf, UsdGeom

from myext.robot.geometric_newton import transforms as tf

from .robot_session_controller import (
    AUTO_REASONS,
    CollisionQueryMode,
    CollisionTargetMode,
    ConnectConfig,
    DofRowInfo,
    RobotSessionController,
)
from .stage_sample_builder import (
    _find_isaac_root,
    build_dual_arm_variant_sample_stage,
    build_multi_robot_batch_sample_stage,
    build_ur10e_obstacle_sample_stage,
    compute_auto_grid_dims,
    ensure_ik_target_frame,
    load_custom_usd_robot_stage,
    normalize_usd_asset_path,
    prepare_mdh_sample_stage,
    resize_multi_robot_batch_sample_stage,
    scan_stage_robot_roots,
)

WINDOW_TITLE = "MyExt - Geometric Robot Explorer (Newton)"
IK_TARGET_PRIM_PATH = "/World/_GeometricExplorerIkTarget"

TAB_CONNECT = 0
TAB_JOINTS = 1
TAB_COLLISION = 2
TAB_IK = 3
TAB_BATCH = 4
TAB_JSON_CODE = 5

TAB_TITLES: tuple[str, ...] = (
    "① 接続 & Layer",
    "② 部位・関節 & Variant",
    "③ 干渉 & 自己干渉 Filter",
    "④ 6DoF 即時 IK (位置+姿勢)",
    "⑤ バッチ駆動 (View)",
    "⑥ JSON・URDF & 履歴",
)

# ABGR カラーパレット
COLOR_TEXT = 0xFFEAECEF
COLOR_MUTED = 0xFFA5B0BD
COLOR_HEAD = 0xFFFFC870
COLOR_ACCENT = 0xFF66D9FF
COLOR_OK = 0xFF78DF95
COLOR_WARN = 0xFF55B8FF
COLOR_ERR = 0xFF6868FF
COLOR_CARD_BG = 0xFF23272E
COLOR_FILTER_CARD_BG = 0xFF2B3226
COLOR_CODE_BG = 0xFF1A1D22

_COLLISION_MODES = ("none", "static", "kinematic")
_WRITE_TARGETS = ("fabric", "usd", "both")
_EXEC_MODES = ("safe", "gpu_batch")
_ANGLE_UNITS = ("deg", "rad")
_LIMIT_POLICIES = ("clip", "reject", "warn", "ignore")

_TARGET_MODES: tuple[tuple[CollisionTargetMode, str], ...] = (
    ("robot", "robot 全体"),
    ("component", "選択中の Component"),
    ("between_components", "2 部位間 (check_between)"),
)
_SCOPES: tuple[tuple[str, str], ...] = (
    ("within", "within (自己干渉のみ)"),
    ("environment", "environment (環境障害物のみ)"),
    ("all", "all (自己干渉 + 環境)"),
)
_QUERY_MODES: tuple[tuple[CollisionQueryMode, str], ...] = (
    ("check_collisions", "check_collisions (接触判定)"),
    ("compute_clearances", "compute_clearances (距離計測)"),
    ("touching_pairs", "touching_pairs (Filter 無視診断)"),
)

_ORIENTATION_MODES: tuple[tuple[str, str], ...] = (
    ("full", "full (位置 + 姿勢 6 自由度)"),
    ("none", "none (位置のみ 3 自由度)"),
)

_BATCH_ASSETS: tuple[tuple[str, str], ...] = (
    ("ur10e", "サンプル: UR10e (6 軸マニピュレータ)"),
    ("dual_arm", "サンプル: 双腕 + VariantSet ツール"),
    ("custom_usd", "任意の USD / USDA ファイル指定"),
)
_BATCH_ASSET_CUSTOM_IDX = 2
_BATCH_EXEC_MODES: tuple[tuple[str, str], ...] = (
    ("gpu_batch", "gpu_batch (Newton GPU FK + GPU直接Fabric)"),
    ("safe", "safe (NumPy FK + 通常Fabric)"),
)
_BATCH_SUBSETS: tuple[tuple[str, str], ...] = (
    ("all", "全台一括 (indices=None)"),
    ("even", "偶数番ロボットのみ (indices=[0,2,...])"),
    ("odd", "奇数番ロボットのみ (indices=[1,3,...])"),
)
_BATCH_QUERY_MODES: tuple[tuple[str, str], ...] = (
    ("check_collisions_batch", "check_collisions_batch (一括接触判定)"),
    ("compute_clearances_batch", "compute_clearances_batch (一括距離計測)"),
)


def _build_window_style() -> dict[str, Any]:
    return {
        "Label": {"color": COLOR_TEXT, "font_size": 13},
        "Label::title": {"color": COLOR_HEAD, "font_size": 14},
        "Label::sub": {"color": COLOR_ACCENT, "font_size": 13},
        "Label::muted": {"color": COLOR_MUTED, "font_size": 12},
        "Label::ok": {"color": COLOR_OK, "font_size": 13},
        "Label::warn": {"color": COLOR_WARN, "font_size": 13},
        "Label::err": {"color": COLOR_ERR, "font_size": 13},
        "Button": {"font_size": 12, "padding": 4},
        "Button::primary_filter": {
            "background_color": 0xFF2D5A36,
            "color": 0xFFFFFFFF,
            "font_size": 13,
            "border_radius": 4,
            "padding": 6,
        },
        "Button::primary_filter:hovered": {
            "background_color": 0xFF3B7847,
            "color": 0xFFFFFFFF,
        },
        "Button::accent_btn": {
            "background_color": 0xFF5A4224,
            "color": 0xFFFFFFFF,
            "font_size": 12,
            "border_radius": 4,
            "padding": 5,
        },
        "Button::tab_active": {
            "background_color": 0xFF5E4726,
            "color": COLOR_HEAD,
            "font_size": 12,
            "border_radius": 4,
            "padding": 5,
        },
        "Button::tab_idle": {
            "background_color": 0xFF2A2E35,
            "color": COLOR_MUTED,
            "font_size": 12,
            "border_radius": 4,
            "padding": 5,
        },
        "ComboBox": {"font_size": 12},
        "StringField": {"font_size": 12, "background_color": COLOR_CODE_BG, "color": COLOR_TEXT},
        "IntField": {"font_size": 12},
        "FloatField": {"font_size": 12},
        "Rectangle::card": {
            "background_color": COLOR_CARD_BG,
            "border_radius": 6,
            "border_width": 1,
            "border_color": 0xFF363C46,
        },
        "Rectangle::filter_card": {
            "background_color": COLOR_FILTER_CARD_BG,
            "border_radius": 6,
            "border_width": 1,
            "border_color": 0xFF4E7A56,
        },
    }


@contextlib.contextmanager
def _card_padding(spacing: int = 6, pad: int = 10) -> Iterator[None]:
    """子孫ウィジェットへ margin が継承されるのを防ぎ、カード外周だけに余白を入れるコンテキスト。"""
    with ui.HStack(spacing=0):
        ui.Spacer(width=pad)
        with ui.VStack(spacing=0):
            ui.Spacer(height=pad)
            with ui.VStack(spacing=spacing):
                yield
            ui.Spacer(height=pad)
        ui.Spacer(width=pad)


class GeometricRobotExplorerWindow:
    """`myext.robot.geometric_newton` の対話学習・操作用 6 タブ構成メインウィンドウ。"""

    def __init__(
        self,
        controller: RobotSessionController,
        *,
        auto_check_on_dof: bool = True,
        auto_draw_colliders: bool = True,
    ) -> None:
        self._ctrl = controller
        self._destroyed = False
        self._syncing_ui = False
        self._syncing_ik = False
        self._syncing_batch = False
        self._active_tab: int = TAB_CONNECT

        # ① 接続設定モデル
        self._prim_path_model = ui.SimpleStringModel("/World/DualArm")
        self._col_mode_idx: int = 0
        self._write_target_idx: int = 0
        self._exec_mode_idx: int = 0
        self._angle_unit_idx: int = 0
        self._limit_policy_idx: int = 0
        self._merge_variants_model = ui.SimpleBoolModel(False)
        self._convex_meshes_model = ui.SimpleBoolModel(True)
        # 単体・バッチ共通の任意 USD / USDA アセットパスモデル
        self._custom_usd_path_model = ui.SimpleStringModel("")
        self._single_new_stage_model = ui.SimpleBoolModel(True)
        self._file_picker_dialog: Any = None

        # ③ 干渉・フィルタ設定モデル
        self._target_mode_idx: int = 0
        self._scope_idx: int = 2  # "all"
        self._query_mode_idx: int = 0
        self._auto_check_model = ui.SimpleBoolModel(auto_check_on_dof)
        self._auto_draw_model = ui.SimpleBoolModel(auto_draw_colliders)
        self._show_auto_filters_model = ui.SimpleBoolModel(False)
        self._show_physics_variants_model = ui.SimpleBoolModel(False)
        self._threshold_model = ui.SimpleFloatModel(0.0)

        # ④ 6DoF リアルタイム IK モデル (位置 X/Y/Z + 姿勢 Roll/Pitch/Yaw)
        self._realtime_ik_model = ui.SimpleBoolModel(True)
        self._ik_best_effort_model = ui.SimpleBoolModel(True)
        self._ik_ori_mode_idx: int = 0  # 0 = "full" (位置+姿勢 6DoF), 1 = "none" (位置のみ)
        self._ik_solver_name: str = "jacobian"
        self._ik_ori_weight_model = ui.SimpleFloatModel(1.0)
        self._ik_x_model = ui.SimpleFloatModel(0.28)
        self._ik_y_model = ui.SimpleFloatModel(0.18)
        self._ik_z_model = ui.SimpleFloatModel(0.50)
        self._ik_roll_model = ui.SimpleFloatModel(0.0)
        self._ik_pitch_model = ui.SimpleFloatModel(0.0)
        self._ik_yaw_model = ui.SimpleFloatModel(0.0)
        self._ik_active_mask_by_dof: dict[str, bool] = {}
        self._last_target_pose: tuple[tuple[float, float, float], tuple[float, float, float, float]] | None = None
        self._last_ik_status_text: str = (
            "位置 (X/Y/Z) または姿勢 (Roll/Pitch/Yaw) スライダー、もしくは Viewport の 3 軸ターゲットを動かすと即座に反映されます。"
        )

        # ⑤ バッチ駆動 (`GeometricRobotView`) モデル (台数上限なし・間隔 [m] 自由指定・+N/-N 差分増減対応)
        self._batch_count_model = ui.SimpleIntModel(12)
        self._batch_step_model = ui.SimpleIntModel(100)
        self._batch_spacing_model = ui.SimpleFloatModel(1.50)
        self._batch_auto_frame_camera_model = ui.SimpleBoolModel(True)
        self._active_batch_options: tuple[str, str, str, str, bool, bool] | None = None
        self._last_batch_load_text: str = "未構築 (台数を指定して構築するか、「+ N 台」ボタンで増設できます)"
        self._batch_asset_idx: int = 0  # UR10e
        self._batch_exec_idx: int = 0  # gpu_batch
        self._batch_cuda_graph_model = ui.SimpleBoolModel(True)
        self._batch_subset_idx: int = 0  # all
        self._batch_scope_idx: int = 2  # all
        self._batch_query_idx: int = 0  # check_collisions_batch
        self._batch_threshold_model = ui.SimpleFloatModel(0.0)
        self._batch_auto_check_model = ui.SimpleBoolModel(True)
        self._batch_animate_model = ui.SimpleBoolModel(False)
        self._batch_phase_model = ui.SimpleFloatModel(0.0)
        self._batch_j0_model = ui.SimpleFloatModel(0.0)
        self._batch_j1_model = ui.SimpleFloatModel(-45.0)
        self._batch_j2_model = ui.SimpleFloatModel(50.0)
        self._batch_amp_model = ui.SimpleFloatModel(35.0)
        self._last_batch_bench_text: str = "ベンチマーク未実行 (「40 反復ウォームアップ実測」を押すと中央値 ms を計測します)"

        # ⑥ コード・JSON 表示モデル
        self._code_text_model = ui.SimpleStringModel(self._ctrl.latest_code)
        self._inspector_text_model = ui.SimpleStringModel(
            "# 上のボタンで robot.describe()・collision_filter.to_json()・model_to_urdf()・実行コード履歴を表示できます。"
        )

        # 選択状態
        self._stage_roots: list[str] = []
        self._selected_component: str = ""
        self._between_comp_a: str = ""
        self._between_comp_b: str = ""
        self._ik_base_link: str = ""
        self._ik_tip_link: str = ""

        # アクティブタブ内のウィジェット参照
        self._style = _build_window_style()
        self._status_label: ui.Label | None = None
        self._tab_bar_frame: ui.Frame | None = None
        self._tab_body_frame: ui.Frame | None = None
        self._root_combo_frame: ui.Frame | None = None
        self._comp_combo_frame: ui.Frame | None = None
        self._variants_frame: ui.Frame | None = None
        self._limit_violation_label: ui.Label | None = None
        self._joints_collision_badge: ui.Label | None = None
        self._dofs_frame: ui.Frame | None = None
        self._dof_slider_models: dict[int, tuple[ui.SimpleFloatModel, ui.Label | None]] = {}
        self._between_frame: ui.Frame | None = None
        self._pairs_summary_label: ui.Label | None = None
        self._pairs_list_frame: ui.Frame | None = None
        self._filter_summary_label: ui.Label | None = None
        self._filter_list_frame: ui.Frame | None = None
        self._ik_quat_label: ui.Label | None = None
        self._ik_result_label: ui.Label | None = None
        self._ik_collision_label: ui.Label | None = None
        self._batch_grid_preview_label: ui.Label | None = None
        self._batch_asset_combo: ui.ComboBox | None = None
        self._batch_load_status_label: ui.Label | None = None
        self._batch_summary_label: ui.Label | None = None
        self._batch_bench_label: ui.Label | None = None
        self._batch_hits_frame: ui.Frame | None = None

        self._global_subs: list[Any] = []
        self._tab_subs: list[Any] = []

        self._window: ui.Window | None = ui.Window(
            WINDOW_TITLE,
            width=980,
            height=790,
            visible=True,
        )
        self._setup_global_subscriptions()
        self._build_shell_ui()
        self.rescan_stage_roots(auto_select=True)

    # ==========================================================================
    # ライフサイクル・イベント購読
    # ==========================================================================

    @property
    def active_tab(self) -> int:
        return self._active_tab

    @property
    def visible(self) -> bool:
        return bool(self._window is not None and self._window.visible)

    @visible.setter
    def visible(self, value: bool) -> None:
        if self._window is not None:
            self._window.visible = bool(value)

    def set_visibility_changed_fn(self, fn: Callable[[bool], None] | None) -> None:
        if self._window is not None:
            self._window.set_visibility_changed_fn(fn)

    def destroy(self) -> None:
        if self._destroyed:
            return
        self._destroyed = True
        self._batch_animate_model.as_bool = False
        self._tab_subs.clear()
        self._global_subs.clear()
        self._dof_slider_models.clear()
        if self._file_picker_dialog is not None:
            try:
                self._file_picker_dialog.destroy()
            except Exception:
                pass
            self._file_picker_dialog = None
        if self._window is not None:
            self._window.set_visibility_changed_fn(None)
            self._window.visible = False
            self._window.destroy()
            self._window = None

    def _defer(self, fn: Callable[[], None]) -> None:
        """ボタン自身の親 Frame を再構築する処理を次フレームへ遅延し、コールバック中の破棄クラッシュを防ぐ。"""

        async def _run() -> None:
            await omni.kit.app.get_app().next_update_async()
            if not self._destroyed:
                fn()

        asyncio.ensure_future(_run())

    def _setup_global_subscriptions(self) -> None:
        self._global_subs.append(
            self._convex_meshes_model.subscribe_value_changed_fn(lambda m: self._on_convex_toggled(m.as_bool))
        )
        self._global_subs.append(
            self._auto_draw_model.subscribe_value_changed_fn(lambda m: self._on_auto_draw_toggled(m.as_bool))
        )
        self._global_subs.append(
            self._show_auto_filters_model.subscribe_value_changed_fn(lambda _m: self._defer(self._refresh_filter_list))
        )
        self._global_subs.append(
            self._show_physics_variants_model.subscribe_value_changed_fn(
                lambda _m: self._defer(self._rebuild_variants_section)
            )
        )
        # リアルタイム 6DoF IK: 位置 (X/Y/Z) または姿勢 (Roll/Pitch/Yaw)・重みが動いた瞬間にボタン押下なしで solve_ik
        for ik_model in (
            self._ik_x_model,
            self._ik_y_model,
            self._ik_z_model,
            self._ik_roll_model,
            self._ik_pitch_model,
            self._ik_yaw_model,
            self._ik_ori_weight_model,
        ):
            self._global_subs.append(
                ik_model.subscribe_value_changed_fn(lambda _m: self._on_ik_slider_changed())
            )
        # バッチ View リアルタイム一括スライダー: 位相や角度が動いた瞬間に全 N 台を一括更新
        for batch_model in (
            self._batch_phase_model,
            self._batch_j0_model,
            self._batch_j1_model,
            self._batch_j2_model,
            self._batch_amp_model,
        ):
            self._global_subs.append(
                batch_model.subscribe_value_changed_fn(lambda _m: self._on_batch_wave_slider_changed())
            )
        # フレーム更新監視: (1) 3D Viewport での IK ターゲット移動・回転追従 / (2) バッチ View 連続アニメーション
        app = omni.kit.app.get_app()
        self._global_subs.append(
            app.get_update_event_stream().create_subscription_to_pop(
                self._on_app_update_tick,
                name="myext.robot.geometric_newton_explorer.frame_watch",
            )
        )

    # ==========================================================================
    # 外枠シェル (上段ステータス + 6 タブバー + タブ本体 + 下段コードフッター)
    # ==========================================================================

    def _build_shell_ui(self) -> None:
        if self._window is None:
            return
        with self._window.frame:
            with ui.VStack(spacing=6, style=self._style):
                with ui.ZStack(height=0):
                    ui.Rectangle(name="card")
                    with _card_padding(spacing=4, pad=8):
                        self._status_label = ui.Label(
                            "未接続: 「① 接続 & Layer」タブまたは「⑤ バッチ駆動 (View)」タブでステージを構築してください。",
                            name="sub",
                            word_wrap=True,
                            height=0,
                        )
                        self._tab_bar_frame = ui.Frame(height=30)

                self._tab_body_frame = ui.Frame(height=ui.Fraction(1))

                with ui.ZStack(height=86):
                    ui.Rectangle(name="card")
                    with _card_padding(spacing=3, pad=6):
                        with ui.HStack(spacing=8, height=18):
                            ui.Label(
                                "直前の操作で実行された Python API コード (選択して Ctrl+C でコピー可能):",
                                name="title",
                                width=0,
                            )
                            ui.Spacer()
                            ui.Button(
                                "⑥ コード履歴タブを開く",
                                width=165,
                                clicked_fn=lambda: self.switch_tab(TAB_JSON_CODE, show_history=True),
                            )
                        ui.StringField(model=self._code_text_model, multiline=True, height=52)

        self._rebuild_tab_bar()
        self._rebuild_active_tab_body()

    def switch_tab(self, tab_index: int, *, show_history: bool = False) -> None:
        """表示中の機能タブを切り替える。"""
        tab_index = max(0, min(len(TAB_TITLES) - 1, int(tab_index)))
        self._active_tab = tab_index
        if show_history:
            self._inspector_text_model.as_string = self._ctrl.code_history_text
        self._defer(self._rebuild_tabs_now)

    def _rebuild_tabs_now(self) -> None:
        self._rebuild_tab_bar()
        self._rebuild_active_tab_body()

    def _rebuild_tab_bar(self) -> None:
        if self._tab_bar_frame is None:
            return
        self._tab_bar_frame.clear()
        with self._tab_bar_frame:
            with ui.HStack(spacing=4, height=28):
                for idx, title in enumerate(TAB_TITLES):
                    btn_style = "tab_active" if idx == self._active_tab else "tab_idle"
                    ui.Button(title, name=btn_style, clicked_fn=lambda i=idx: self.switch_tab(i))

    def _clear_tab_widget_refs(self) -> None:
        self._tab_subs.clear()
        self._dof_slider_models.clear()
        self._root_combo_frame = None
        self._comp_combo_frame = None
        self._variants_frame = None
        self._limit_violation_label = None
        self._joints_collision_badge = None
        self._dofs_frame = None
        self._between_frame = None
        self._pairs_summary_label = None
        self._pairs_list_frame = None
        self._filter_summary_label = None
        self._filter_list_frame = None
        self._ik_quat_label = None
        self._ik_result_label = None
        self._ik_collision_label = None
        self._batch_grid_preview_label = None
        self._batch_asset_combo = None
        self._batch_load_status_label = None
        self._batch_summary_label = None
        self._batch_bench_label = None
        self._batch_hits_frame = None

    def _rebuild_active_tab_body(self) -> None:
        if self._tab_body_frame is None:
            return
        self._clear_tab_widget_refs()
        self._tab_body_frame.clear()
        with self._tab_body_frame:
            with ui.ScrollingFrame(
                horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
            ):
                if self._active_tab == TAB_CONNECT:
                    self._build_tab_connect_and_layer()
                elif self._active_tab == TAB_JOINTS:
                    self._build_tab_joints_and_variants()
                elif self._active_tab == TAB_COLLISION:
                    self._build_tab_collision_and_filter()
                elif self._active_tab == TAB_IK:
                    self._build_tab_realtime_ik()
                elif self._active_tab == TAB_BATCH:
                    self._build_tab_batch_view()
                else:
                    self._build_tab_json_and_code_history()

    # ==========================================================================
    # タブ ①: ステージ & 接続・GeometricLayer
    # ==========================================================================

    def _build_tab_connect_and_layer(self) -> None:
        with ui.VStack(spacing=10):
            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=8, pad=12):
                    ui.Label("1. 任意の USD / USDA ロボット読み込み & 1 クリック体験サンプル", name="title", height=0)
                    ui.Label(
                        "手元の .usd / .usda / .usdc ファイルを指定して読み込むか、同梱サンプルを選んで GeometricRobot をすぐ接続できます"
                        " (ここで指定した USD パスは「⑤ バッチ駆動 (View)」タブの複数台構築にもそのまま引き継がれます)。",
                        name="muted",
                        word_wrap=True,
                        height=0,
                    )
                    with ui.HStack(spacing=8, height=26):
                        ui.Label("USD / USDA パス:", width=112)
                        ui.StringField(model=self._custom_usd_path_model, height=24)
                        ui.Button(
                            "参照...",
                            width=78,
                            clicked_fn=lambda: self._open_usd_file_picker(for_batch=False),
                        )
                        ui.Button(
                            "この USD を読み込んで接続",
                            name="primary_filter",
                            width=205,
                            clicked_fn=lambda: self._defer(self.load_custom_usd_single),
                        )
                    with ui.HStack(spacing=8, height=22):
                        ui.CheckBox(model=self._single_new_stage_model, width=18)
                        ui.Label(
                            "新規ステージを作成して床・環境障害物・IK ターゲットも自動配置する (OFF で現在のステージへ追加)",
                            name="muted",
                            width=0,
                        )

                    ui.Separator(height=4)
                    with ui.HStack(spacing=8, height=30):
                        ui.Button(
                            "サンプル 1: 双腕 + VariantSet ツール + 障害物",
                            name="accent_btn",
                            clicked_fn=lambda: self._defer(self.load_dual_arm_sample),
                        )
                        ui.Button(
                            "サンプル 2: UR10e (6 軸) + 環境障害物",
                            clicked_fn=lambda: self._defer(self.load_ur10e_sample),
                        )
                        ui.Button(
                            "サンプル 3: MDH 6 軸ロボット生成 (USD 不要)",
                            clicked_fn=lambda: self._defer(self.load_mdh_sample),
                        )

            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=8, pad=12):
                    ui.Label("2. ステージ上のロボット Prim と from_articulation オプション", name="title", height=0)
                    with ui.HStack(spacing=8, height=26):
                        ui.Label("接続対象 Prim:", width=110)
                        self._root_combo_frame = ui.Frame(width=220, height=24)
                        ui.StringField(model=self._prim_path_model, height=24)
                        ui.Button(
                            "ステージを再スキャン",
                            width=150,
                            clicked_fn=lambda: self.rescan_stage_roots(auto_select=False),
                        )

                    with ui.HStack(spacing=12, height=26):
                        ui.Label("collision_mode:", width=110, name="muted")
                        col_cb = ui.ComboBox(self._col_mode_idx, *_COLLISION_MODES, width=120)
                        self._tab_subs.append(
                            col_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: setattr(self, "_col_mode_idx", m.get_item_value_model().as_int)
                            )
                        )
                        ui.Label("write_target:", width=95, name="muted")
                        wt_cb = ui.ComboBox(self._write_target_idx, *_WRITE_TARGETS, width=110)
                        self._tab_subs.append(
                            wt_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: setattr(self, "_write_target_idx", m.get_item_value_model().as_int)
                            )
                        )
                        ui.Label("execution_mode:", width=115, name="muted")
                        ex_cb = ui.ComboBox(self._exec_mode_idx, *_EXEC_MODES, width=120)
                        self._tab_subs.append(
                            ex_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: setattr(self, "_exec_mode_idx", m.get_item_value_model().as_int)
                            )
                        )
                        ui.Spacer()

                    with ui.HStack(spacing=10, height=24):
                        ui.CheckBox(model=self._convex_meshes_model, width=18)
                        ui.Label("convex_meshes (メッシュを凸包化して高速・安定判定)", width=340)
                        ui.CheckBox(model=self._merge_variants_model, width=18)
                        ui.Label("merge_variant_components (VariantSet ツールを親アームの部位へ統合)", width=0)

                    with ui.HStack(spacing=10, height=32):
                        ui.Button(
                            "この設定で接続 / 再構築 (from_articulation)",
                            name="accent_btn",
                            width=300,
                            clicked_fn=lambda: self._defer(self.connect_current_prim),
                        )
                        ui.Button(
                            "初期姿勢へ戻す (reset_to_default_state)",
                            width=250,
                            clicked_fn=self._on_reset_default,
                        )
                        ui.Button(
                            "接続を閉じて復元 (close)",
                            width=180,
                            clicked_fn=lambda: self._defer(self._on_close_robot),
                        )
                        ui.Spacer()

            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=8, pad=12):
                    ui.Label("3. GeometricLayer (元 USD 非破壊の幾何モード切替) と USD 書き戻し", name="title", height=0)
                    ui.Label(
                        "元の USD ファイルを書き換えず、Session Layer 上の一時 Sublayer で PhysX 剛体・関節を上書きします。"
                        "「Layer 解除」を押すといつでも元の PhysX Articulation へ無傷で戻せます。",
                        name="muted",
                        word_wrap=True,
                        height=0,
                    )
                    with ui.HStack(spacing=10, height=30):
                        ui.Button(
                            "GeometricLayer を適用 (幾何モード有効化)",
                            clicked_fn=lambda: self._on_toggle_layer(True),
                        )
                        ui.Button(
                            "GeometricLayer を解除 (元の PhysX へ戻す)",
                            clicked_fn=lambda: self._on_toggle_layer(False),
                        )
                        ui.Button(
                            "現在姿勢を USD 属性へ書き出す (flush_to_usd)",
                            clicked_fn=self._on_flush_to_usd,
                        )

        self._populate_root_combo()

    # ==========================================================================
    # タブ ②: 部位 (Component)・関節操作 & VariantSet
    # ==========================================================================

    def _build_tab_joints_and_variants(self) -> None:
        with ui.VStack(spacing=8):
            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=6, pad=10):
                    with ui.HStack(spacing=10, height=26):
                        ui.Label("操作対象の部位 (Component):", name="title", width=200)
                        self._comp_combo_frame = ui.Frame(height=24)
                        ui.Label("角度単位:", name="muted", width=65)
                        unit_cb = ui.ComboBox(self._angle_unit_idx, *_ANGLE_UNITS, width=75)
                        self._tab_subs.append(
                            unit_cb.model.subscribe_item_changed_fn(lambda m, _i: self._on_unit_changed(m))
                        )
                        ui.Label("リミット:", name="muted", width=62)
                        lim_cb = ui.ComboBox(self._limit_policy_idx, *_LIMIT_POLICIES, width=90)
                        self._tab_subs.append(
                            lim_cb.model.subscribe_item_changed_fn(lambda m, _i: self._on_limit_policy_changed(m))
                        )

                    with ui.HStack(spacing=8, height=28):
                        ui.Button("全軸を 0 に戻す", clicked_fn=self._on_zero_pose)
                        ui.Button("可動範囲内でランダム姿勢", clicked_fn=self._on_random_pose)
                        ui.Button(
                            "自己干渉が起きる姿勢を探す",
                            name="accent_btn",
                            clicked_fn=self._on_find_self_collision_pose,
                        )
                        ui.Button(
                            "clip_length=True 固定長配列実験",
                            clicked_fn=self._on_demo_clip_length,
                        )

                    with ui.HStack(spacing=10, height=22):
                        ui.CheckBox(model=self._auto_check_model, width=18)
                        ui.Label("関節操作時に干渉件数を自動更新", width=220)
                        ui.CheckBox(model=self._auto_draw_model, width=18)
                        ui.Label("コライダー枠線を自動描画 (水色=通常 / 赤=干渉)", width=0)

            self._variants_frame = ui.Frame(height=0)

            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=6, pad=10):
                    with ui.HStack(spacing=12, height=22):
                        self._limit_violation_label = ui.Label(
                            "可動範囲リミット状態: 到達・超過リンクなし",
                            name="ok",
                            width=0,
                        )
                        ui.Spacer()
                        self._joints_collision_badge = ui.Label("", name="sub", width=0)
                        ui.Button(
                            "③ 干渉 & Filter タブへ",
                            width=165,
                            clicked_fn=lambda: self.switch_tab(TAB_COLLISION),
                        )
                    self._dofs_frame = ui.Frame(height=0)

        self._rebuild_component_combo()
        self._rebuild_variants_section()
        self._rebuild_dof_sliders()
        self._refresh_joints_collision_badge()

    # ==========================================================================
    # タブ ③: 干渉判定 & ★現在姿勢の自己干渉 Filter
    # ==========================================================================

    def _build_tab_collision_and_filter(self) -> None:
        with ui.VStack(spacing=8):
            with ui.ZStack(height=0):
                ui.Rectangle(name="filter_card")
                with _card_padding(spacing=6, pad=10):
                    ui.Label(
                        "★ 自己干渉フィルタ (robot.collision_filter / robot.ignore_touching_pairs)",
                        name="title",
                        height=0,
                    )
                    ui.Label(
                        "現在の関節角度でロボット自身のリンク同士に起きている干渉ペアを一括で Filter 登録し、"
                        "以後の干渉チェックと Newton Broad Phase 判定から除外します。",
                        name="muted",
                        word_wrap=True,
                        height=0,
                    )
                    ui.Button(
                        "★ 現在の関節角度で起きている自己干渉ペアをすべて Filter に追加",
                        name="primary_filter",
                        height=34,
                        clicked_fn=lambda: self._defer(self._on_filter_current_self_collisions),
                    )
                    with ui.HStack(spacing=8, height=28):
                        ui.Button(
                            "テスト用: 自己干渉ポーズを探す",
                            name="accent_btn",
                            clicked_fn=self._on_find_self_collision_pose,
                        )
                        ui.Button(
                            "32 姿勢で常時接触ペアのみ自動 Filter",
                            clicked_fn=lambda: self._defer(self._on_filter_sampled_always_touching),
                        )
                        ui.Button(
                            "追加した Filter をすべて解除",
                            clicked_fn=lambda: self._defer(self._on_clear_user_filters),
                        )

            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=6, pad=10):
                    with ui.HStack(spacing=10, height=26):
                        ui.Label("判定の主体:", width=88, name="muted")
                        t_cb = ui.ComboBox(self._target_mode_idx, *[lbl for _, lbl in _TARGET_MODES])
                        self._tab_subs.append(
                            t_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: self._on_target_mode_combo_changed(m.get_item_value_model().as_int)
                            )
                        )
                        ui.Label("判定範囲 (scope):", width=118, name="muted")
                        s_cb = ui.ComboBox(self._scope_idx, *[lbl for _, lbl in _SCOPES])
                        self._tab_subs.append(
                            s_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: self._on_scope_combo_changed(m.get_item_value_model().as_int)
                            )
                        )

                    self._between_frame = ui.Frame(height=0)
                    self._rebuild_between_components_bar()

                    with ui.HStack(spacing=10, height=26):
                        ui.Label("呼び出す API:", width=88, name="muted")
                        q_cb = ui.ComboBox(self._query_mode_idx, *[lbl for _, lbl in _QUERY_MODES])
                        self._tab_subs.append(
                            q_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: self._on_query_mode_combo_changed(m.get_item_value_model().as_int)
                            )
                        )
                        ui.Label("しきい値 [m]:", width=92, name="muted")
                        ui.FloatField(model=self._threshold_model, width=78, height=22)
                        ui.Button("今すぐ判定", name="accent_btn", width=110, clicked_fn=self.run_collision_query)

                    with ui.HStack(spacing=10, height=24):
                        ui.CheckBox(model=self._auto_draw_model, width=18)
                        ui.Label("コライダー枠線を Viewport に自動描画 (水色=通常 / 赤=干渉 / 橙=近接点)", width=0)
                        ui.Spacer()
                        ui.Button("枠線を描画", width=95, clicked_fn=self._on_draw_colliders_clicked)
                        ui.Button("枠線を消去", width=95, clicked_fn=self._on_clear_draw_clicked)

            with ui.HStack(spacing=8, height=260):
                with ui.ZStack(width=ui.Percent(50), height=260):
                    ui.Rectangle(name="card")
                    with _card_padding(spacing=5, pad=10):
                        self._pairs_summary_label = ui.Label("判定結果: 未実行", name="sub", height=20, elided_text=True)
                        with ui.ScrollingFrame(
                            height=ui.Fraction(1),
                            horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                            vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                        ):
                            self._pairs_list_frame = ui.Frame()

                with ui.ZStack(width=ui.Percent(50), height=260):
                    ui.Rectangle(name="card")
                    with _card_padding(spacing=5, pad=10):
                        with ui.HStack(spacing=6, height=20):
                            self._filter_summary_label = ui.Label(
                                "登録済み collision_filter",
                                name="sub",
                                elided_text=True,
                            )
                            ui.CheckBox(model=self._show_auto_filters_model, width=16)
                            ui.Label("自動除外も表示", name="muted", width=96)
                        with ui.ScrollingFrame(
                            height=ui.Fraction(1),
                            horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                            vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                        ):
                            self._filter_list_frame = ui.Frame()

        self._refresh_pairs_list()
        self._refresh_filter_list()

    # ==========================================================================
    # タブ ④: 6DoF リアルタイム逆運動学 (位置 X/Y/Z + 姿勢 Roll/Pitch/Yaw & 四元数)
    # ==========================================================================

    def _ensure_default_ik_links(self, *, sync_slider_to_tip: bool = False) -> None:
        robot = self._ctrl.robot
        if robot is None or not robot.link_names:
            return
        link_names = robot.link_names
        if self._ik_base_link not in link_names:
            self._ik_base_link = link_names[0]
        if self._ik_tip_link not in link_names or self._ik_tip_link == self._ik_base_link:
            preferred_tip = link_names[-1]
            if "arm1" in robot.components:
                arm1_links = robot.get_component("arm1").link_names
                if arm1_links:
                    preferred_tip = arm1_links[-1]
            self._ik_tip_link = preferred_tip
        if sync_slider_to_tip:
            self._sync_ik_sliders_from_current_tip()

    def _sync_ik_sliders_from_current_tip(self) -> None:
        robot = self._ctrl.robot
        if robot is None or self._ik_tip_link not in robot.links:
            return
        xyz, rpy_deg, quat_wxyz = self._ctrl.get_link_world_xyz_rpy_deg(self._ik_tip_link)
        self._syncing_ik = True
        try:
            self._ik_x_model.as_float = xyz[0]
            self._ik_y_model.as_float = xyz[1]
            self._ik_z_model.as_float = xyz[2]
            self._ik_roll_model.as_float = rpy_deg[0]
            self._ik_pitch_model.as_float = rpy_deg[1]
            self._ik_yaw_model.as_float = rpy_deg[2]
        finally:
            self._syncing_ik = False
        ensure_ik_target_frame(robot.stage, IK_TARGET_PRIM_PATH, position=xyz, quat_wxyz=quat_wxyz)
        self._last_target_pose = (xyz, quat_wxyz)
        self._update_ik_quat_display(quat_wxyz)

    def _update_ik_quat_display(self, quat_wxyz: tuple[float, float, float, float] | None = None) -> None:
        if self._ik_quat_label is None:
            return
        if quat_wxyz is None:
            rpy = (self._ik_roll_model.as_float, self._ik_pitch_model.as_float, self._ik_yaw_model.as_float)
            quat_wxyz = self._ctrl.rpy_deg_to_quat_wxyz(rpy)
        self._ik_quat_label.text = (
            f"変換後の目標四元数 (w, x, y, z): ({quat_wxyz[0]:+.4f}, {quat_wxyz[1]:+.4f}, {quat_wxyz[2]:+.4f}, {quat_wxyz[3]:+.4f})"
        )

    def _current_ik_orientation_mode(self) -> str:
        return _ORIENTATION_MODES[self._ik_ori_mode_idx][0]

    def _build_tab_realtime_ik(self) -> None:
        robot = self._ctrl.robot
        self._ensure_default_ik_links(sync_slider_to_tip=(self._last_target_pose is None))
        link_names = robot.link_names if robot is not None else []
        ori_enabled = self._current_ik_orientation_mode() == "full"

        with ui.VStack(spacing=8):
            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=6, pad=10):
                    ui.Label("6 自由度リアルタイム逆運動学 (位置 X/Y/Z + 姿勢 Roll/Pitch/Yaw)", name="title", height=0)
                    ui.Label(
                        "位置・姿勢スライダーを動かすか、3D Viewport 上の 3 軸ターゲット (/World/_GeometricExplorerIkTarget: 赤=X / 緑=Y / 青=Z) を"
                        "移動ギズモ (W) または回転ギズモ (E) でドラッグすると、ボタンを押さずに即座に関節角度へ反映されます。",
                        name="muted",
                        word_wrap=True,
                        height=0,
                    )
                    if not link_names:
                        ui.Label("先に「① 接続 & Layer」タブで単体ロボットを接続してください (6 軸姿勢追従には UR10e または MDH 6 軸が最適です)。", name="warn")
                        return

                    with ui.HStack(spacing=10, height=24):
                        ui.CheckBox(model=self._realtime_ik_model, width=18)
                        ui.Label("目標変更を即座に関節へ反映 (リアルタイム IK)", name="ok", width=290)
                        ui.CheckBox(model=self._ik_best_effort_model, width=18)
                        ui.Label("到達範囲外・自由度不足時も最小二乗の最良近似姿勢を追従表示", width=0)

                    solvers = self._ctrl.list_ik_solvers()
                    if self._ik_solver_name not in solvers:
                        self._ik_solver_name = solvers[0]
                    s_idx = solvers.index(self._ik_solver_name)
                    base_idx = link_names.index(self._ik_base_link)
                    tip_idx = link_names.index(self._ik_tip_link)

                    with ui.HStack(spacing=10, height=25):
                        ui.Label("base_link:", width=72, name="muted")
                        base_cb = ui.ComboBox(base_idx, *link_names)
                        self._tab_subs.append(
                            base_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: self._on_ik_chain_link_changed(
                                    base_link=link_names[m.get_item_value_model().as_int],
                                    tip_link=None,
                                )
                            )
                        )
                        ui.Label("tip_link:", width=62, name="muted")
                        tip_cb = ui.ComboBox(tip_idx, *link_names)
                        self._tab_subs.append(
                            tip_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: self._on_ik_chain_link_changed(
                                    base_link=None,
                                    tip_link=link_names[m.get_item_value_model().as_int],
                                )
                            )
                        )
                        ui.Label("ソルバ:", width=50, name="muted")
                        sol_cb = ui.ComboBox(s_idx, *solvers, width=105)
                        self._tab_subs.append(
                            sol_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: self._on_ik_solver_name_changed(solvers[m.get_item_value_model().as_int])
                            )
                        )

                    with ui.HStack(spacing=10, height=25):
                        ui.Label("姿勢モード (orientation_mode):", width=195, name="muted")
                        om_cb = ui.ComboBox(self._ik_ori_mode_idx, *[lbl for _, lbl in _ORIENTATION_MODES])
                        self._tab_subs.append(
                            om_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: self._on_ik_ori_mode_changed(m.get_item_value_model().as_int)
                            )
                        )
                        ui.Label("姿勢重み (weight):", width=118, name="muted")
                        ui.FloatField(model=self._ik_ori_weight_model, width=72, enabled=ori_enabled)

                    # 可動軸マスク (active_dof_mask) チェックボックス列
                    chain_dofs = self._ctrl.get_ik_chain_dof_names(self._ik_base_link, self._ik_tip_link)
                    if chain_dofs:
                        with ui.HStack(spacing=8, height=22):
                            ui.Label(f"可動軸マスク ({len(chain_dofs)} 軸):", name="muted", width=130)
                            for dname in chain_dofs[:8]:
                                cur_on = self._ik_active_mask_by_dof.get(dname, True)
                                cb_model = ui.SimpleBoolModel(cur_on)
                                ui.CheckBox(model=cb_model, width=16)
                                ui.Label(dname, width=0)
                                self._tab_subs.append(
                                    cb_model.subscribe_value_changed_fn(
                                        lambda m, dn=dname: self._on_ik_dof_mask_toggled(dn, m.as_bool)
                                    )
                                )
                            ui.Spacer()

            # 目標位置 (左 50%) と 目標姿勢 (右 50%) の 2 カラムカード
            with ui.HStack(spacing=8, height=168):
                with ui.ZStack(width=ui.Percent(48), height=168):
                    ui.Rectangle(name="card")
                    with _card_padding(spacing=8, pad=10):
                        ui.Label("目標位置 (ワールド座標 [m])", name="sub", height=18)
                        for axis_lbl, model, lo, hi in (
                            ("X [m]:", self._ik_x_model, -1.10, 1.10),
                            ("Y [m]:", self._ik_y_model, -1.10, 1.10),
                            ("Z [m]:", self._ik_z_model, -0.10, 1.40),
                        ):
                            with ui.HStack(spacing=6, height=24):
                                ui.Label(axis_lbl, width=52)
                                ui.FloatSlider(model=model, min=lo, max=hi)
                                ui.FloatField(model=model, width=68)

                with ui.ZStack(width=ui.Percent(52), height=168):
                    ui.Rectangle(name="card")
                    with _card_padding(spacing=6, pad=10):
                        hdr = (
                            "目標姿勢 (固定軸 RPY [deg] -> 四元数 wxyz)"
                            if ori_enabled
                            else "目標姿勢 (orientation_mode='none' のため無視中)"
                        )
                        ui.Label(hdr, name="sub" if ori_enabled else "muted", height=18)
                        for axis_lbl, model in (
                            ("Roll (X) [deg]:", self._ik_roll_model),
                            ("Pitch (Y) [deg]:", self._ik_pitch_model),
                            ("Yaw (Z) [deg]:", self._ik_yaw_model),
                        ):
                            with ui.HStack(spacing=6, height=24):
                                ui.Label(axis_lbl, width=96, name="" if ori_enabled else "muted")
                                ui.FloatSlider(model=model, min=-180.0, max=180.0, enabled=ori_enabled)
                                ui.FloatField(model=model, width=68, enabled=ori_enabled)
                        self._ik_quat_label = ui.Label("", name="muted", height=18, elided_text=True)
                        self._update_ik_quat_display()

            # 補助アクションボタン + 収束・誤差ステータス
            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=6, pad=10):
                    with ui.HStack(spacing=8, height=28):
                        ui.Button(
                            "現在の手先位置・姿勢へスライダーを合わせる",
                            clicked_fn=self._on_read_current_tip_pose,
                        )
                        ui.Button(
                            "Viewport で 3 軸ターゲットを選択 (W:移動 / E:回転)",
                            clicked_fn=self._on_select_ik_target_in_viewport,
                        )
                        ui.Button(
                            "大域リスタート探索 (局所解脱出)",
                            name="accent_btn",
                            clicked_fn=lambda: self._apply_realtime_ik_now(update_sphere=True, num_restarts=12),
                        )
                        ui.Button("初期姿勢へ戻す", clicked_fn=self._on_reset_default)

                    self._ik_result_label = ui.Label(self._last_ik_status_text, name="sub", word_wrap=True, height=0)
                    self._ik_collision_label = ui.Label(
                        f"現在姿勢の干渉状態: {self._ctrl.last_query_summary}",
                        name="muted",
                        word_wrap=True,
                        height=0,
                    )

    # ==========================================================================
    # タブ ⑤: バッチ駆動 (`GeometricRobotView` / `BatchedNewtonScene` / `batch_update`)
    # ==========================================================================

    def _build_tab_batch_view(self) -> None:
        view = self._ctrl.view
        has_view = view is not None

        with ui.VStack(spacing=8):
            # 1. N 台バッチステージ構築カード
            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=6, pad=10):
                    ui.Label(
                        "1. 複数台バッチ GeometricRobotView + BatchedNewtonScene (GPU 一括 FK・一括干渉判定)",
                        name="title",
                        height=0,
                    )
                    ui.Label(
                        "同一構造のロボット N 台を 1 枚の (N, num_dofs) 配列で一括駆動します。execution_mode='gpu_batch' では "
                        "Newton GPU FK の結果を CPU へ戻さず GPU 上で直接 Fabric へ書き込み、multi-world で一括干渉判定します。",
                        name="muted",
                        word_wrap=True,
                        height=0,
                    )
                    with ui.HStack(spacing=8, height=25):
                        ui.Label("台数 (自由入力):", width=102, name="muted")
                        ui.IntField(model=self._batch_count_model, width=72, height=22)
                        ui.Label("間隔 [m]:", width=62, name="muted")
                        ui.FloatField(model=self._batch_spacing_model, width=72, height=22)
                        self._batch_grid_preview_label = ui.Label("", name="sub", elided_text=True)
                        self._update_batch_grid_preview_label()
                        self._tab_subs.append(
                            self._batch_count_model.subscribe_value_changed_fn(
                                lambda _m: self._update_batch_grid_preview_label()
                            )
                        )
                        self._tab_subs.append(
                            self._batch_spacing_model.subscribe_value_changed_fn(
                                lambda _m: self._update_batch_grid_preview_label()
                            )
                        )

                    # 現在の台数から +N / -N する差分スケーリング操作行 (既存 USD Prim と Sublayer を維持して高速増減)
                    cur_count_txt = f"現在 {len(view)} 台" if has_view else "現在 未構築"
                    with ui.HStack(spacing=8, height=28):
                        ui.Label(f"増減幅 N ({cur_count_txt}):", width=156, name="sub" if has_view else "muted")
                        ui.IntField(model=self._batch_step_model, width=68, height=24)
                        ui.Button(
                            "- N 台 (差分削減)",
                            width=132,
                            enabled=(has_view and len(view) > 1),  # type: ignore[arg-type]
                            clicked_fn=lambda: self._defer(
                                lambda: self.adjust_batch_view_count(-max(1, int(self._batch_step_model.as_int)))
                            ),
                        )
                        ui.Button(
                            "+ N 台 (差分増設)",
                            name="primary_filter",
                            width=132,
                            clicked_fn=lambda: self._defer(
                                lambda: self.adjust_batch_view_count(+max(1, int(self._batch_step_model.as_int)))
                            ),
                        )
                        ui.Button(
                            "入力した台数・間隔へ差分反映" if has_view else "指定した台数・間隔で新規構築",
                            name="accent_btn" if has_view else "primary_filter",
                            clicked_fn=lambda: self._defer(lambda: self.load_batch_view_sample(prefer_incremental=True)),
                        )

                    with ui.HStack(spacing=8, height=25):
                        ui.Label("ロボット種別:", width=102, name="muted")
                        ast_cb = ui.ComboBox(self._batch_asset_idx, *[lbl for _, lbl in _BATCH_ASSETS], width=245)
                        self._batch_asset_combo = ast_cb
                        self._tab_subs.append(
                            ast_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: setattr(self, "_batch_asset_idx", m.get_item_value_model().as_int)
                            )
                        )
                        ui.Label("実行モード:", width=78, name="muted")
                        bex_cb = ui.ComboBox(self._batch_exec_idx, *[lbl for _, lbl in _BATCH_EXEC_MODES])
                        self._tab_subs.append(
                            bex_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: setattr(self, "_batch_exec_idx", m.get_item_value_model().as_int)
                            )
                        )

                    # 任意の .usd / .usda アセット指定行 (パスを入力または「参照...」すると自動で「任意の USD / USDA」種別に切り替わる)
                    with ui.HStack(spacing=8, height=25):
                        ui.Label("USD / USDA パス:", width=102, name="sub" if self._batch_asset_idx == _BATCH_ASSET_CUSTOM_IDX else "muted")
                        batch_path_field = ui.StringField(model=self._custom_usd_path_model, height=23)
                        self._tab_subs.append(
                            batch_path_field.model.subscribe_value_changed_fn(
                                lambda m: self._on_batch_custom_path_edited(m.as_string)
                            )
                        )
                        ui.Button(
                            "参照...",
                            width=78,
                            clicked_fn=lambda: self._open_usd_file_picker(for_batch=True),
                        )

                    with ui.HStack(spacing=10, height=28):
                        ui.CheckBox(model=self._batch_cuda_graph_model, width=18)
                        ui.Label("use_cuda_graph", width=115)
                        ui.CheckBox(model=self._batch_auto_frame_camera_model, width=18)
                        ui.Label("台数変更時にカメラ俯瞰を自動調整", width=215)
                        ui.Spacer()
                        ui.Button(
                            "新規ステージで再構築",
                            width=155,
                            clicked_fn=lambda: self._defer(lambda: self.load_batch_view_sample(prefer_incremental=False)),
                        )
                        ui.Button(
                            "View を閉じる",
                            width=105,
                            enabled=has_view,
                            clicked_fn=lambda: self._defer(self._on_close_batch_view),
                        )

                    self._batch_load_status_label = ui.Label(
                        self._last_batch_load_text,
                        name="ok" if has_view else "muted",
                        elided_text=True,
                        height=18,
                    )

            # 2. 一括姿勢スライダー & アニメーションカード
            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=6, pad=10):
                    with ui.HStack(spacing=10, height=24):
                        ui.Label("2. 一括姿勢駆動 (view.set_dof_positions — Python ループなし)", name="sub", width=0)
                        ui.Spacer()
                        ui.CheckBox(model=self._batch_animate_model, width=18, enabled=has_view)
                        ui.Label("毎フレーム連続ウェーブ再生", name="ok" if has_view else "muted", width=180)
                        ui.CheckBox(model=self._batch_auto_check_model, width=18, enabled=has_view)
                        ui.Label("移動時に一括干渉判定も自動実行", name="muted", width=210)

                    with ui.HStack(spacing=8, height=25):
                        ui.Label("書き込み対象 indices:", width=140, name="muted")
                        sub_cb = ui.ComboBox(self._batch_subset_idx, *[lbl for _, lbl in _BATCH_SUBSETS], enabled=has_view)
                        self._tab_subs.append(
                            sub_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: setattr(self, "_batch_subset_idx", m.get_item_value_model().as_int)
                            )
                        )
                        ui.Button("全台 0 姿勢へ", enabled=has_view, clicked_fn=self._on_batch_all_zero)
                        ui.Button(
                            "偶数=安全 / 奇数=干渉姿勢 を一括投入",
                            name="accent_btn",
                            enabled=has_view,
                            clicked_fn=self._on_batch_mixed_collision_pose,
                        )

                    for s_lbl, s_model, lo, hi in (
                        ("台ごとの位相差ウェーブ [deg]:", self._batch_phase_model, -180.0, 180.0),
                        ("第 1 回転軸 基準角 [deg]:", self._batch_j0_model, -160.0, 160.0),
                        ("第 2 回転軸 基準角 [deg]:", self._batch_j1_model, -150.0, 150.0),
                        ("第 3 回転軸 基準角 [deg]:", self._batch_j2_model, -160.0, 160.0),
                        ("ウェーブ振幅 [deg]:", self._batch_amp_model, 0.0, 90.0),
                    ):
                        with ui.HStack(spacing=8, height=22):
                            ui.Label(s_lbl, width=185, name="" if has_view else "muted")
                            ui.FloatSlider(model=s_model, min=lo, max=hi, enabled=has_view)
                            ui.FloatField(model=s_model, width=68, enabled=has_view)

            # 3. バッチ干渉判定 & 実測ベンチマークカード
            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=6, pad=10):
                    with ui.HStack(spacing=8, height=25):
                        ui.Label("3. 一括干渉判定:", name="sub", width=115)
                        bsc_cb = ui.ComboBox(self._batch_scope_idx, *[lbl for _, lbl in _SCOPES], enabled=has_view)
                        self._tab_subs.append(
                            bsc_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: (
                                    setattr(self, "_batch_scope_idx", m.get_item_value_model().as_int),
                                    self.run_batch_collision_query(),
                                )
                            )
                        )
                        bqm_cb = ui.ComboBox(self._batch_query_idx, *[lbl for _, lbl in _BATCH_QUERY_MODES], enabled=has_view)
                        self._tab_subs.append(
                            bqm_cb.model.subscribe_item_changed_fn(
                                lambda m, _i: self._on_batch_query_mode_changed(m.get_item_value_model().as_int)
                            )
                        )
                        ui.Label("距離[m]:", width=55, name="muted")
                        ui.FloatField(model=self._batch_threshold_model, width=62, enabled=has_view)
                        ui.Button("一括判定", name="accent_btn", width=85, enabled=has_view, clicked_fn=self.run_batch_collision_query)

                    with ui.HStack(spacing=10, height=26):
                        ui.Button(
                            "40 反復ウォームアップ実測",
                            name="accent_btn",
                            width=210,
                            enabled=has_view,
                            clicked_fn=self._on_run_batch_benchmark,
                        )
                        self._batch_bench_label = ui.Label(
                            self._last_batch_bench_text,
                            name="ok" if has_view else "muted",
                            word_wrap=True,
                        )

                    self._batch_summary_label = ui.Label(self._ctrl.last_view_summary, name="sub", height=18)
                    with ui.ScrollingFrame(
                        height=115,
                        horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                        vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                    ):
                        self._batch_hits_frame = ui.Frame()

            # 4. 単体ロボット内の複数部位バッチ更新 (`with robot.batch_update():`)
            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=5, pad=10):
                    with ui.HStack(spacing=10, height=26):
                        ui.Label(
                            "4. 単体ロボットの複数部位まとめ更新 (with robot.batch_update():)",
                            name="sub",
                            width=0,
                        )
                        ui.Spacer()
                        ui.Button(
                            "単体ロボットで batch_update() を試す",
                            enabled=(self._ctrl.robot is not None),
                            clicked_fn=self._on_demo_single_batch_update,
                        )

        self._refresh_batch_hits_list()

    # ==========================================================================
    # タブ ⑥: 構造 JSON・URDF XML & Python コード履歴
    # ==========================================================================

    def _build_tab_json_and_code_history(self) -> None:
        with ui.ZStack(height=0):
            ui.Rectangle(name="card")
            with _card_padding(spacing=8, pad=12):
                with ui.HStack(spacing=8, height=30):
                    ui.Button(
                        "robot.describe(indent=2) 構造 JSON",
                        name="accent_btn",
                        clicked_fn=self._on_show_describe_json,
                    )
                    ui.Button(
                        "collision_filter.to_json()",
                        clicked_fn=self._on_show_filter_json,
                    )
                    ui.Button(
                        "model_to_urdf(robot.model) URDF XML",
                        clicked_fn=self._on_show_urdf_xml,
                    )
                    ui.Button(
                        "実行された Python API コード履歴",
                        clicked_fn=self._on_show_code_history_in_tab,
                    )
                ui.StringField(model=self._inspector_text_model, multiline=True, height=480)

    # ==========================================================================
    # 公開操作メソッド (サンプル読込・接続・バッチ View 構築)
    # ==========================================================================

    def rescan_stage_roots(self, *, auto_select: bool = False) -> list[str]:
        stage = omni.usd.get_context().get_stage()
        self._stage_roots = scan_stage_robot_roots(stage)
        if auto_select and self._stage_roots:
            self._prim_path_model.as_string = self._stage_roots[0]
        self._populate_root_combo()
        return list(self._stage_roots)

    def _populate_root_combo(self) -> None:
        if self._root_combo_frame is None:
            return
        self._root_combo_frame.clear()
        with self._root_combo_frame:
            # 1,000 台以上のステージで ComboBox の項目生成が重くならないよう先頭 120 件までに制限する (任意のパスは隣欄へ直接入力可)
            capped_roots = self._stage_roots[:120]
            items = capped_roots if capped_roots else ["(検出なし)"]
            cur = self._prim_path_model.as_string
            if cur and cur in self._stage_roots and cur not in items:
                items = [cur, *items[:119]]
            idx = items.index(cur) if cur in items else 0
            cb = ui.ComboBox(idx, *items)
            if capped_roots:
                self._tab_subs.append(
                    cb.model.subscribe_item_changed_fn(
                        lambda m, _i, shown=list(items): setattr(
                            self._prim_path_model,
                            "as_string",
                            shown[m.get_item_value_model().as_int],
                        )
                    )
                )

    def _on_batch_custom_path_edited(self, new_text: str) -> None:
        """タブ ⑤ で USD パス欄へ文字列が入力されたら、ロボット種別を自動的に「任意の USD / USDA ファイル指定」へ切り替える。"""
        if new_text.strip() and self._batch_asset_idx != _BATCH_ASSET_CUSTOM_IDX:
            self._batch_asset_idx = _BATCH_ASSET_CUSTOM_IDX
            if self._batch_asset_combo is not None:
                try:
                    self._batch_asset_combo.model.get_item_value_model().as_int = _BATCH_ASSET_CUSTOM_IDX
                except Exception:
                    pass

    def _open_usd_file_picker(self, *, for_batch: bool) -> None:
        """Kit 標準の `FilePickerDialog` を開き、`.usd` / `.usda` / `.usdc` / `.usdz` アセットを選択する。"""
        try:
            ext_mgr = omni.kit.app.get_app().get_extension_manager()
            if not ext_mgr.is_extension_enabled("omni.kit.window.filepicker"):
                ext_mgr.set_extension_enabled_immediate("omni.kit.window.filepicker", True)
            from omni.kit.window.filepicker import FilePickerDialog
        except Exception as exc:
            if self._status_label is not None:
                self._status_label.text = f"ファイルピッカーを起動できませんでした (パス欄へ直接入力してください): {exc}"
            return

        if self._file_picker_dialog is not None:
            try:
                self._file_picker_dialog.destroy()
            except Exception:
                pass
            self._file_picker_dialog = None

        def _usd_filter(item: Any) -> bool:
            if not item or getattr(item, "is_folder", False):
                return True
            lower = str(getattr(item, "path", "")).lower()
            return lower.endswith((".usd", ".usda", ".usdc", ".usdz"))

        def _on_apply(filename: str, dirname: str) -> None:
            if self._file_picker_dialog is not None:
                self._file_picker_dialog.hide()
            if not filename:
                return
            full = os.path.join(dirname, filename).replace("\\", "/") if dirname else filename.replace("\\", "/")
            self._custom_usd_path_model.as_string = full
            self._batch_asset_idx = _BATCH_ASSET_CUSTOM_IDX
            if for_batch:
                if self._status_label is not None:
                    self._status_label.text = f"バッチ用 USD を選択しました: {full} (「新規構築」または「+ N 台」で配置できます)"
                self._defer(self._rebuild_active_tab_body)
            else:
                self._defer(self.load_custom_usd_single)

        cur_raw = self._custom_usd_path_model.as_string.strip().strip('"').strip("'")
        start_dir = ""
        if cur_raw and "://" not in cur_raw:
            cp = Path(cur_raw)
            if cp.is_dir():
                start_dir = cp.as_posix()
            elif cp.parent.exists():
                start_dir = cp.parent.as_posix()
        if not start_dir:
            ext_user_dir = _find_isaac_root() / "extsUser" / "Extentions"
            start_dir = (ext_user_dir if ext_user_dir.exists() else _find_isaac_root()).as_posix()

        title = "バッチ駆動するロボット USD / USDA を選択" if for_batch else "単体接続するロボット USD / USDA を選択"
        apply_lbl = "この USD を選択" if for_batch else "選択して読み込む"
        self._file_picker_dialog = FilePickerDialog(
            title,
            apply_button_label=apply_lbl,
            click_apply_handler=_on_apply,
            item_filter_fn=_usd_filter,
        )
        self._file_picker_dialog.show(start_dir)

    def load_custom_usd_single(self, usd_path: str | None = None) -> None:
        """任意の `.usd` / `.usda` / `.usdc` ファイルを単体ステージへ読み込み、`GeometricRobot.from_articulation` で接続する。"""
        raw = usd_path if usd_path is not None else self._custom_usd_path_model.as_string
        try:
            norm_path = normalize_usd_asset_path(raw)
        except Exception as exc:
            if self._status_label is not None:
                self._status_label.text = f"USD 読込エラー: {exc}"
            return

        self._custom_usd_path_model.as_string = norm_path
        # 単体で読み込んだカスタム USD をそのままタブ ⑤ のバッチ駆動でもすぐ試せるよう種別を連動させる
        self._batch_asset_idx = _BATCH_ASSET_CUSTOM_IDX
        self._batch_animate_model.as_bool = False
        new_stage = self._single_new_stage_model.as_bool
        self._ctrl.close_robot(remove_layer=not new_stage)

        ctx = omni.usd.get_context()
        try:
            stage, robot_path = load_custom_usd_robot_stage(
                ctx,
                norm_path,
                new_stage=new_stage,
                with_obstacle=True,
            )
        except Exception as exc:
            if self._status_label is not None:
                self._status_label.text = f"USD ステージ構築エラー: {exc}"
            return

        self._ik_base_link = ""
        self._ik_tip_link = ""
        self._ik_active_mask_by_dof.clear()
        self._last_target_pose = None
        roots = self.rescan_stage_roots(auto_select=False)
        # 参照先コンテナ直下にサブロートがある場合も含め、接続対象 Prim パスを決定する
        target_prim = robot_path
        if robot_path not in roots:
            sub_matches = [r for r in roots if r.startswith(robot_path + "/")]
            if len(sub_matches) == 1:
                target_prim = sub_matches[0]
        self._prim_path_model.as_string = target_prim
        self._populate_root_combo()
        self.connect_current_prim()

        # ロボットの実寸バウンディングボックス全体が見える俯瞰位置へカメラを自動配置する
        if new_stage and stage is not None:
            try:
                from isaacsim.core.utils.viewports import set_camera_view

                prim = stage.GetPrimAtPath(robot_path)
                purposes = [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy]
                aligned = UsdGeom.BBoxCache(0.0, purposes).ComputeWorldBound(prim).ComputeAlignedRange()
                if not aligned.IsEmpty():
                    bmin, bmax = aligned.GetMin(), aligned.GetMax()
                    center = 0.5 * (bmin + bmax)
                    diag = max(0.9, float((bmax - bmin).GetLength()))
                    set_camera_view(
                        eye=np.array([center[0] + diag * 1.15, center[1] - diag * 1.15, center[2] + diag * 0.72], dtype=float),
                        target=np.array([float(center[0]), float(center[1]), float(center[2])], dtype=float),
                        camera_prim_path="/OmniverseKit_Persp",
                    )
            except Exception:
                pass

    def load_dual_arm_sample(self) -> None:
        self._batch_animate_model.as_bool = False
        self._ctrl.close_robot(remove_layer=False)
        ctx = omni.usd.get_context()
        _stage, robot_path = build_dual_arm_variant_sample_stage(ctx)
        self._prim_path_model.as_string = robot_path
        self._ik_base_link = ""
        self._ik_tip_link = ""
        self._ik_active_mask_by_dof.clear()
        self._last_target_pose = None
        self.rescan_stage_roots(auto_select=False)
        self.connect_current_prim()

    def load_ur10e_sample(self) -> None:
        self._batch_animate_model.as_bool = False
        self._ctrl.close_robot(remove_layer=False)
        ctx = omni.usd.get_context()
        _stage, robot_path = build_ur10e_obstacle_sample_stage(ctx)
        self._prim_path_model.as_string = robot_path
        self._ik_base_link = ""
        self._ik_tip_link = ""
        self._ik_active_mask_by_dof.clear()
        self._last_target_pose = None
        self.rescan_stage_roots(auto_select=False)
        self.connect_current_prim()

    def load_mdh_sample(self) -> None:
        self._batch_animate_model.as_bool = False
        self._ctrl.close_robot(remove_layer=False)
        ctx = omni.usd.get_context()
        stage, robot_path = prepare_mdh_sample_stage(ctx)
        self._prim_path_model.as_string = robot_path
        self._ik_base_link = ""
        self._ik_tip_link = ""
        self._ik_active_mask_by_dof.clear()
        self._last_target_pose = None
        cfg = self._read_connect_config_from_ui()
        self._ctrl.connect_mdh_sample(stage, robot_path, cfg)
        self.rescan_stage_roots(auto_select=False)
        self._refresh_all_after_structure_change(sync_ik_tip=True)

    def _update_batch_grid_preview_label(self) -> None:
        if self._batch_grid_preview_label is None:
            return
        n = max(1, int(self._batch_count_model.as_int))
        sp = max(0.05, float(self._batch_spacing_model.as_float))
        cols, rows = compute_auto_grid_dims(n)
        w_m = (cols - 1) * sp
        h_m = (rows - 1) * sp
        self._batch_grid_preview_label.text = (
            f"-> 自動配置: {cols} 列 × {rows} 行 (原点中心 {w_m:.1f} m × {h_m:.1f} m)"
        )

    def adjust_batch_view_count(self, delta: int) -> None:
        """現在の接続台数 (未接続時は入力欄の台数) から `+delta` / `-delta` 台だけ差分増減する。"""
        if self._ctrl.view is not None:
            target = max(1, len(self._ctrl.view) + int(delta))
            self._batch_count_model.as_int = target
            self.load_batch_view_sample(prefer_incremental=True)
        else:
            base = max(1, int(self._batch_count_model.as_int))
            target = max(1, base + int(delta)) if delta > 0 else base
            self._batch_count_model.as_int = target
            self.load_batch_view_sample(prefer_incremental=False)

    def load_batch_view_sample(self, *, prefer_incremental: bool = False) -> None:
        """タブ ⑤: 任意の台数・間隔 [m] でグリッドを構築、または既存ステージ上で `+N` / `-N` 差分更新する。"""
        was_animating = self._batch_animate_model.as_bool
        self._batch_animate_model.as_bool = False
        count = max(1, int(self._batch_count_model.as_int))
        spacing = max(0.05, float(self._batch_spacing_model.as_float))
        if self._batch_count_model.as_int != count:
            self._batch_count_model.as_int = count
        if abs(self._batch_spacing_model.as_float - spacing) > 1e-6:
            self._batch_spacing_model.as_float = spacing
        asset_kind = _BATCH_ASSETS[self._batch_asset_idx][0]
        custom_posix = ""
        if asset_kind == "custom_usd":
            try:
                custom_posix = normalize_usd_asset_path(self._custom_usd_path_model.as_string)
                self._custom_usd_path_model.as_string = custom_posix
            except Exception as exc:
                err_msg = f"カスタム USD 指定エラー: {exc}"
                self._last_batch_load_text = err_msg
                if self._batch_load_status_label is not None:
                    self._batch_load_status_label.text = err_msg
                if self._status_label is not None:
                    self._status_label.text = err_msg
                if was_animating and self._ctrl.view is not None:
                    self._batch_animate_model.as_bool = True
                return

        exec_mode = _BATCH_EXEC_MODES[self._batch_exec_idx][0]
        write_target = _WRITE_TARGETS[self._write_target_idx]
        convex_meshes = self._convex_meshes_model.as_bool
        use_cuda_graph = self._batch_cuda_graph_model.as_bool
        desired_opts = (asset_kind, custom_posix, exec_mode, write_target, convex_meshes, use_cuda_graph)

        ctx = omni.usd.get_context()
        cur_stage = ctx.get_stage()
        can_reuse = (
            prefer_incremental
            and self._ctrl.view is not None
            and cur_stage is not None
            and self._active_batch_options == desired_opts
            and bool(self._ctrl.view_paths)
            and cur_stage.GetPrimAtPath(self._ctrl.view_paths[0]).IsValid()
        )

        try:
            if can_reuse and cur_stage is not None:
                old_n = len(self._ctrl.view)  # type: ignore[arg-type]
                t0 = time.perf_counter()
                paths = resize_multi_robot_batch_sample_stage(
                    cur_stage,
                    self._ctrl.view_paths,
                    count=count,
                    spacing=spacing,
                    asset_kind=asset_kind,
                    custom_usd_path=custom_posix or None,
                )
                t_stage_ms = (time.perf_counter() - t0) * 1e3
                self._ctrl.resize_robot_view(paths)
                t_view_ms = self._ctrl.last_view_load_ms
                delta = count - old_n
                delta_tag = f"+{delta}" if delta > 0 else (str(delta) if delta < 0 else "再整列")
                self._last_batch_load_text = (
                    f"現在 {count} 台 稼働中 | 差分更新 ({old_n} -> {count} 台 [{delta_tag}]): "
                    f"ステージ {t_stage_ms/1e3:.2f} 秒 + View {t_view_ms/1e3:.2f} 秒 (計 {(t_stage_ms + t_view_ms)/1e3:.2f} 秒)"
                )
            else:
                self._ctrl.close_robot(remove_layer=False)
                t0 = time.perf_counter()
                stage, paths = build_multi_robot_batch_sample_stage(
                    ctx,
                    count=count,
                    spacing=spacing,
                    asset_kind=asset_kind,
                    custom_usd_path=custom_posix or None,
                )
                t_stage_ms = (time.perf_counter() - t0) * 1e3
                asset_tag = f"custom:{custom_posix}" if asset_kind == "custom_usd" else asset_kind
                self._ctrl.connect_robot_view(
                    stage,
                    paths,
                    asset_kind=asset_tag,
                    execution_mode=exec_mode,  # type: ignore[arg-type]
                    write_target=write_target,  # type: ignore[arg-type]
                    convex_meshes=convex_meshes,
                    use_cuda_graph=use_cuda_graph,
                )
                t_view_ms = self._ctrl.last_view_load_ms
                self._active_batch_options = desired_opts
                self._last_batch_load_text = (
                    f"現在 {count} 台 稼働中 | 新規構築 ({count} 台): "
                    f"ステージ {t_stage_ms/1e3:.2f} 秒 + View {t_view_ms/1e3:.2f} 秒 (計 {(t_stage_ms + t_view_ms)/1e3:.2f} 秒)"
                )
        except Exception as exc:
            err_msg = f"バッチ View 構築エラー: {exc}"
            self._last_batch_load_text = err_msg
            if self._batch_load_status_label is not None:
                self._batch_load_status_label.text = err_msg
            if self._status_label is not None:
                self._status_label.text = err_msg
            return

        # 初回新規構築時、または自動俯瞰が ON のときは原点中心グリッド全体が収まる位置へカメラを合わせる
        if (not can_reuse) or self._batch_auto_frame_camera_model.as_bool:
            try:
                from isaacsim.core.utils.viewports import set_camera_view

                cols, rows = compute_auto_grid_dims(count)
                span = max(1.8, max(cols - 1, rows - 1) * spacing + 1.4)
                set_camera_view(
                    eye=np.array([span * 0.78, -span * 0.92, span * 0.68], dtype=float),
                    target=np.array([0.0, 0.0, 0.30], dtype=float),
                    camera_prim_path="/OmniverseKit_Persp",
                )
            except Exception:
                pass

        self._ctrl.set_view_wave_pose(
            phase_deg=self._batch_phase_model.as_float,
            j0_deg=self._batch_j0_model.as_float,
            j1_deg=self._batch_j1_model.as_float,
            j2_deg=self._batch_j2_model.as_float,
            wave_amp_deg=self._batch_amp_model.as_float,
            record_code=False,
        )
        self.run_batch_collision_query(record_code=False)
        # 60,000+ Prim の全ステージ走査 (`scan_stage_robot_roots`) を省き、既知の `paths` を直接反映する
        self._stage_roots = list(paths)
        self._populate_root_combo()
        if was_animating:
            self._batch_animate_model.as_bool = True
        self._update_status_bar()
        self._rebuild_active_tab_body()
        self._sync_code_box()

    def connect_current_prim(self) -> None:
        self._batch_animate_model.as_bool = False
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        prim_path = self._prim_path_model.as_string.strip()
        if not prim_path or not stage.GetPrimAtPath(prim_path).IsValid():
            if self._status_label is not None:
                self._status_label.text = f"エラー: Prim {prim_path!r} がステージ上に存在しません。"
            return
        cfg = self._read_connect_config_from_ui()
        try:
            self._ctrl.connect_articulation(stage, prim_path, cfg)
        except Exception as exc:
            if self._status_label is not None:
                self._status_label.text = f"接続エラー: {exc}"
            return
        self._refresh_all_after_structure_change(sync_ik_tip=True)

    def _read_connect_config_from_ui(self) -> ConnectConfig:
        return ConnectConfig(
            collision_mode=_COLLISION_MODES[self._col_mode_idx],  # type: ignore[arg-type]
            write_target=_WRITE_TARGETS[self._write_target_idx],  # type: ignore[arg-type]
            execution_mode=_EXEC_MODES[self._exec_mode_idx],  # type: ignore[arg-type]
            angle_unit=_ANGLE_UNITS[self._angle_unit_idx],  # type: ignore[arg-type]
            limit_policy=_LIMIT_POLICIES[self._limit_policy_idx],  # type: ignore[arg-type]
            convex_meshes=self._convex_meshes_model.as_bool,
            auto_components=True,
            merge_variant_components=self._merge_variants_model.as_bool,
        )

    # ==========================================================================
    # 構造変更・タブ横断の状態同期
    # ==========================================================================

    def _sync_code_box(self) -> None:
        self._code_text_model.as_string = self._ctrl.latest_code

    def _refresh_all_after_structure_change(self, *, sync_ik_tip: bool = False) -> None:
        robot = self._ctrl.robot
        if robot is None:
            self._last_target_pose = None
            self._update_status_bar()
            self._rebuild_active_tab_body()
            self._sync_code_box()
            return

        comp_names = robot.component_names
        if self._selected_component and self._selected_component not in comp_names:
            self._selected_component = ""
        if len(comp_names) >= 2:
            if self._between_comp_a not in comp_names:
                self._between_comp_a = comp_names[0]
            if self._between_comp_b not in comp_names or self._between_comp_b == self._between_comp_a:
                self._between_comp_b = comp_names[1]
        elif comp_names:
            self._between_comp_a = comp_names[0]
            self._between_comp_b = comp_names[0]

        self._ensure_default_ik_links(sync_slider_to_tip=sync_ik_tip)
        self._update_status_bar()
        self.run_collision_query(record_code=False)
        self._rebuild_active_tab_body()
        self._sync_code_box()

    def _update_status_bar(self) -> None:
        if self._status_label is None:
            return
        view = self._ctrl.view
        if view is not None:
            self._status_label.text = (
                f"バッチ View 接続中: {len(view)} 台 × {view.num_dofs} DOFs ({view.num_links} Links)  |  "
                f"execution_mode={view.execution_mode!r} (fk={view.fk_backend!r}, gpu_fabric={view.use_gpu_fabric_writer})  |  "
                f"Layer: {'適用中' if view.layer.is_applied() else '解除中'}"
            )
            return
        robot = self._ctrl.robot
        if robot is None:
            self._status_label.text = (
                "未接続: 「① 接続 & Layer」タブまたは「⑤ バッチ駆動 (View)」タブからステージを構築・接続してください。"
            )
            return
        layer_state = "適用中 (幾何モード)" if robot.layer.is_applied() else "解除中 (元の PhysX Articulation)"
        self._status_label.text = (
            f"単体接続中: {self._ctrl.prim_path}  |  DOFs: {robot.num_dofs} (独立 {len(robot.independent_dof_indices)})  |  "
            f"Links: {robot.num_links}  |  Components: {robot.component_names}  |  "
            f"structure_version: {robot.structure_version}  |  GeometricLayer: {layer_state}"
        )

    # ==========================================================================
    # タブ ② 内部更新 (部位・VariantSet・関節スライダー)
    # ==========================================================================

    def _rebuild_component_combo(self) -> None:
        if self._comp_combo_frame is None:
            return
        self._comp_combo_frame.clear()
        robot = self._ctrl.robot
        comp_names = robot.component_names if robot is not None else []
        items = ["[全軸 (robot 全体)]"] + [f"{c} ({robot.get_component(c).num_dofs} 軸)" for c in comp_names]  # type: ignore[union-attr]
        raw_keys = [""] + comp_names
        idx = raw_keys.index(self._selected_component) if self._selected_component in raw_keys else 0
        with self._comp_combo_frame:
            cb = ui.ComboBox(idx, *items)
            self._tab_subs.append(
                cb.model.subscribe_item_changed_fn(
                    lambda m, _i: self._defer(lambda: self._on_component_selected(raw_keys[m.get_item_value_model().as_int]))
                )
            )

    def _on_component_selected(self, comp_name: str) -> None:
        self._selected_component = comp_name
        self._rebuild_dof_sliders()
        if self._current_target_mode() == "component":
            self.run_collision_query()

    def _rebuild_variants_section(self) -> None:
        if self._variants_frame is None:
            return
        self._variants_frame.clear()
        all_entries = self._ctrl.get_variant_entries()
        if not all_entries:
            return
        show_phys = self._show_physics_variants_model.as_bool
        visible_entries = [e for e in all_entries if show_phys or e[1] != "Physics"]
        has_hidden_phys = any(e[1] == "Physics" for e in all_entries)
        root_prefix = self._ctrl.prim_path.rstrip("/")
        with self._variants_frame:
            with ui.ZStack(height=0):
                ui.Rectangle(name="card")
                with _card_padding(spacing=5, pad=10):
                    with ui.HStack(spacing=8, height=22):
                        ui.Label("VariantSet 構成切替 (切り替えると軸数・Component・コライダーを自動再構築)", name="sub", width=0)
                        ui.Spacer()
                        if has_hidden_phys:
                            ui.CheckBox(model=self._show_physics_variants_model, width=18)
                            ui.Label("内部 Physics VariantSet も表示", name="muted", width=210)
                    for prim_path, vset_name, cur_val, choices in visible_entries:
                        if not choices:
                            continue
                        short_prim = prim_path[len(root_prefix):] if prim_path.startswith(root_prefix) else prim_path
                        short_prim = short_prim or "/"
                        cur_idx = choices.index(cur_val) if cur_val in choices else 0
                        with ui.HStack(spacing=10, height=24):
                            ui.Label(f"{short_prim}  [{vset_name}]:", name="muted", width=240)
                            cb = ui.ComboBox(cur_idx, *choices)
                            self._tab_subs.append(
                                cb.model.subscribe_item_changed_fn(
                                    lambda m, _i, pp=prim_path, vs=vset_name, ch=choices: self._defer(
                                        lambda: self._on_variant_changed(pp, vs, ch[m.get_item_value_model().as_int])
                                    )
                                )
                            )

    def _on_variant_changed(self, prim_path: str, variant_set: str, new_variant: str) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.switch_variant(prim_path, variant_set, new_variant)
        self._refresh_all_after_structure_change(sync_ik_tip=True)

    def _rebuild_dof_sliders(self) -> None:
        if self._dofs_frame is None:
            return
        self._dofs_frame.clear()
        self._dof_slider_models.clear()
        rows = self._ctrl.get_dof_rows(self._selected_component or None)
        with self._dofs_frame:
            if not rows:
                ui.Label("接続中の単体ロボットに可動軸 (DOF) がありません。", name="muted")
                return
            with ui.VStack(spacing=5, height=0):
                for row in rows:
                    self._build_single_dof_row(row)
        self._refresh_limit_violation_banner()

    def _build_single_dof_row(self, row: DofRowInfo) -> None:
        model = ui.SimpleFloatModel(row.value)
        with ui.VStack(spacing=2, height=0):
            with ui.HStack(spacing=8, height=24):
                prefix = f"[{row.dof_index:02d}] {row.dof_name}"
                lbl_style = "warn" if row.violation_side else ("muted" if not row.is_independent else "")
                name_lbl = ui.Label(prefix, name=lbl_style, width=170)
                ui.FloatSlider(
                    model=model,
                    min=row.lower,
                    max=row.upper,
                    enabled=row.is_independent,
                )
                ui.FloatField(model=model, width=82, enabled=row.is_independent)
                ui.Label(row.unit_label, name="muted", width=34)
            if row.mimic_summary:
                ui.Label(f"      -> 自動追従 ({row.mimic_summary})", name="muted", height=16)
        self._dof_slider_models[row.dof_index] = (model, name_lbl)
        if row.is_independent:
            self._tab_subs.append(
                model.subscribe_value_changed_fn(
                    lambda m, idx=row.dof_index: self._on_dof_slider_changed(idx, m.as_float)
                )
            )

    def _sync_dof_slider_values_from_robot(self) -> None:
        if not self._dof_slider_models:
            return
        rows = self._ctrl.get_dof_rows(self._selected_component or None)
        self._syncing_ui = True
        try:
            for row in rows:
                entry = self._dof_slider_models.get(row.dof_index)
                if entry is None:
                    continue
                model, _lbl = entry
                if abs(model.as_float - row.value) > 1e-7:
                    model.as_float = row.value
        finally:
            self._syncing_ui = False
        self._refresh_limit_violation_banner()
        self._refresh_joints_collision_badge()

    def _refresh_limit_violation_banner(self) -> None:
        if self._limit_violation_label is None or self._ctrl.robot is None:
            return
        vlinks = self._ctrl.robot.get_limit_violation_links(include_at_limit=True)
        if not vlinks:
            self._limit_violation_label.text = "可動範囲リミット状態: 到達・超過リンクなし"
        else:
            items = ", ".join(f"{lk} ({side})" for lk, side in list(vlinks.items())[:5])
            self._limit_violation_label.text = f"リミット到達・超過子リンク ({len(vlinks)} 件): {items}"

    def _refresh_joints_collision_badge(self) -> None:
        if self._joints_collision_badge is None:
            return
        self._joints_collision_badge.text = self._ctrl.last_query_summary

    # ==========================================================================
    # 単体関節・設定イベントハンドラ
    # ==========================================================================

    def _on_dof_slider_changed(self, dof_index: int, value: float) -> None:
        if self._syncing_ui or self._ctrl.robot is None:
            return
        self._ctrl.set_single_dof(dof_index, value, component_name=self._selected_component or None)
        self._sync_dof_slider_values_from_robot()
        if self._auto_check_model.as_bool:
            self.run_collision_query(record_code=False)
        elif self._auto_draw_model.as_bool:
            self._ctrl.robot.draw_colliders()
        self._refresh_joints_collision_badge()
        self._sync_code_box()

    def _on_toggle_layer(self, apply: bool) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.set_geometric_layer_applied(apply)
        self._update_status_bar()
        self._sync_code_box()

    def _on_flush_to_usd(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.flush_to_usd()
        self._sync_code_box()

    def _on_reset_default(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.reset_to_default_state()
        self._sync_dof_slider_values_from_robot()
        self._sync_ik_sliders_from_current_tip()
        if self._auto_check_model.as_bool:
            self.run_collision_query(record_code=False)
        self._refresh_joints_collision_badge()
        self._sync_code_box()

    def _on_close_robot(self) -> None:
        self._batch_animate_model.as_bool = False
        self._ctrl.close_robot(remove_layer=True)
        self._refresh_all_after_structure_change()

    def _on_convex_toggled(self, convex: bool) -> None:
        if self._ctrl.robot is not None:
            self._ctrl.set_convex_meshes(convex)
            self.run_collision_query(record_code=False)
            self._sync_code_box()
        elif self._ctrl.view is not None:
            self._ctrl.view.convex_meshes = bool(convex)
            self.run_batch_collision_query(record_code=False)

    def _on_unit_changed(self, combo_model) -> None:
        self._angle_unit_idx = combo_model.get_item_value_model().as_int
        if self._ctrl.robot is None:
            return
        unit = _ANGLE_UNITS[self._angle_unit_idx]
        self._ctrl.set_angle_unit(unit)  # type: ignore[arg-type]
        self._defer(self._rebuild_dof_sliders)
        self._sync_code_box()

    def _on_limit_policy_changed(self, combo_model) -> None:
        self._limit_policy_idx = combo_model.get_item_value_model().as_int
        if self._ctrl.robot is None:
            return
        pol = _LIMIT_POLICIES[self._limit_policy_idx]
        self._ctrl.set_limit_policy(pol)  # type: ignore[arg-type]
        self._sync_code_box()

    def _on_zero_pose(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.set_all_zero(self._selected_component or None)
        self._sync_dof_slider_values_from_robot()
        self._sync_ik_sliders_from_current_tip()
        if self._auto_check_model.as_bool:
            self.run_collision_query(record_code=False)
        self._refresh_joints_collision_badge()
        self._sync_code_box()

    def _on_random_pose(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.set_random_pose(self._selected_component or None)
        self._sync_dof_slider_values_from_robot()
        self._sync_ik_sliders_from_current_tip()
        if self._auto_check_model.as_bool:
            self.run_collision_query(record_code=False)
        self._refresh_joints_collision_badge()
        self._sync_code_box()

    def _on_find_self_collision_pose(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.find_and_apply_self_colliding_pose()
        self._sync_dof_slider_values_from_robot()
        self._sync_ik_sliders_from_current_tip()
        self.run_collision_query(record_code=False)
        self._refresh_joints_collision_badge()
        self._sync_code_box()

    def _on_demo_clip_length(self) -> None:
        robot = self._ctrl.robot
        if robot is None:
            return
        comp_name = self._selected_component or (
            robot.component_names[1]
            if len(robot.component_names) > 1
            else (robot.component_names[0] if robot.component_names else "")
        )
        if not comp_name:
            return
        sample_vec = (
            [20.0, -30.0, 25.0, 0.015, -0.015, 0.02]
            if robot.angle_unit == "deg"
            else [0.35, -0.52, 0.44, 0.015, -0.015, 0.02]
        )
        self._ctrl.demo_clip_length_array(comp_name, sample_vec)
        self._sync_dof_slider_values_from_robot()
        if self._auto_check_model.as_bool:
            self.run_collision_query(record_code=False)
        self._refresh_joints_collision_badge()
        self._sync_code_box()

    # ==========================================================================
    # タブ ③: 干渉判定・自己干渉フィルタ処理
    # ==========================================================================

    def _current_target_mode(self) -> CollisionTargetMode:
        return _TARGET_MODES[self._target_mode_idx][0]

    def _current_scope(self) -> str:
        return _SCOPES[self._scope_idx][0]

    def _current_query_mode(self) -> CollisionQueryMode:
        return _QUERY_MODES[self._query_mode_idx][0]

    def set_scope_mode(self, scope: str) -> None:
        for idx, (key, _lbl) in enumerate(_SCOPES):
            if key == scope:
                self._scope_idx = idx
                break
        self.run_collision_query()
        if self._active_tab == TAB_COLLISION:
            self._defer(self._rebuild_active_tab_body)

    def _on_target_mode_combo_changed(self, new_idx: int) -> None:
        self._target_mode_idx = new_idx
        self._defer(self._on_query_params_changed)

    def _on_scope_combo_changed(self, new_idx: int) -> None:
        self._scope_idx = new_idx
        self.run_collision_query()

    def _on_query_mode_combo_changed(self, new_idx: int) -> None:
        self._query_mode_idx = new_idx
        if self._current_query_mode() == "compute_clearances" and self._threshold_model.as_float <= 0.0:
            self._threshold_model.as_float = 0.05
        self.run_collision_query()

    def _on_query_params_changed(self) -> None:
        self._rebuild_between_components_bar()
        self.run_collision_query()

    def _rebuild_between_components_bar(self) -> None:
        if self._between_frame is None:
            return
        self._between_frame.clear()
        if self._current_target_mode() != "between_components" or self._ctrl.robot is None:
            return
        comps = self._ctrl.robot.component_names
        if not comps:
            return
        ia = comps.index(self._between_comp_a) if self._between_comp_a in comps else 0
        ib = comps.index(self._between_comp_b) if self._between_comp_b in comps else min(1, len(comps) - 1)
        with self._between_frame:
            with ui.HStack(spacing=8, height=26):
                ui.Label("比較する 2 部位:", width=115, name="muted")
                cba = ui.ComboBox(ia, *comps)
                ui.Label("↔", width=22)
                cbb = ui.ComboBox(ib, *comps)
                self._tab_subs.append(
                    cba.model.subscribe_item_changed_fn(
                        lambda m, _i: (
                            setattr(self, "_between_comp_a", comps[m.get_item_value_model().as_int]),
                            self.run_collision_query(),
                        )
                    )
                )
                self._tab_subs.append(
                    cbb.model.subscribe_item_changed_fn(
                        lambda m, _i: (
                            setattr(self, "_between_comp_b", comps[m.get_item_value_model().as_int]),
                            self.run_collision_query(),
                        )
                    )
                )

    def run_collision_query(self, *, record_code: bool = True) -> list:
        robot = self._ctrl.robot
        if robot is None:
            self._refresh_pairs_list()
            return []
        tmode = self._current_target_mode()
        comp_a = self._selected_component or (robot.component_names[0] if robot.component_names else None)
        if tmode == "between_components":
            comp_a = self._between_comp_a
        pairs = self._ctrl.evaluate_collisions(
            target_mode=tmode,
            comp_a=comp_a,
            comp_b=self._between_comp_b,
            scope=self._current_scope(),  # type: ignore[arg-type]
            query_mode=self._current_query_mode(),
            threshold_m=self._threshold_model.as_float,
            draw_colliders=self._auto_draw_model.as_bool,
            record_code=record_code,
        )
        if record_code:
            self._sync_code_box()
        self._refresh_pairs_list()
        self._refresh_joints_collision_badge()
        if self._ik_collision_label is not None:
            self._ik_collision_label.text = f"現在姿勢の干渉状態: {self._ctrl.last_query_summary}"
        return pairs

    def _on_filter_current_self_collisions(self) -> None:
        if self._ctrl.robot is None:
            return
        added = self._ctrl.filter_current_self_collisions()
        self.run_collision_query(record_code=False)
        self._refresh_filter_list()
        if self._pairs_summary_label is not None:
            self._pairs_summary_label.text = (
                f"★ 現在姿勢の自己干渉 {len(added)} 組を Filter に追加 -> 再判定: {self._ctrl.last_query_summary}"
            )
        self._sync_code_box()

    def _on_filter_sampled_always_touching(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.filter_always_touching_by_sampling(samples=32)
        self.run_collision_query(record_code=False)
        self._refresh_filter_list()
        self._sync_code_box()

    def _on_clear_user_filters(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.clear_all_user_filters()
        self.run_collision_query(record_code=False)
        self._refresh_filter_list()
        self._sync_code_box()

    def _on_add_single_pair_filter(self, link_a: str, link_b: str) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.add_filter_pair(link_a, link_b)
        self.run_collision_query(record_code=False)
        self._refresh_filter_list()
        self._sync_code_box()

    def _on_remove_single_pair_filter(self, link_a: str, link_b: str) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.remove_filter_pair(link_a, link_b)
        self.run_collision_query(record_code=False)
        self._refresh_filter_list()
        self._sync_code_box()

    def _on_auto_draw_toggled(self, enabled: bool) -> None:
        if self._ctrl.robot is None:
            return
        if enabled:
            self._ctrl.draw_colliders_now()
        else:
            self._ctrl.clear_collider_draw()
        self._sync_code_box()

    def _on_draw_colliders_clicked(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.draw_colliders_now()
        self._sync_code_box()

    def _on_clear_draw_clicked(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.clear_collider_draw()
        self._sync_code_box()

    def _refresh_pairs_list(self) -> None:
        if self._pairs_summary_label is not None:
            self._pairs_summary_label.text = self._ctrl.last_query_summary
        if self._pairs_list_frame is None:
            return
        self._pairs_list_frame.clear()
        robot = self._ctrl.robot
        pairs = self._ctrl.last_pairs
        with self._pairs_list_frame:
            if robot is None:
                ui.Label("単体ロボット未接続", name="muted")
                return
            if not pairs:
                ui.Label("検出された干渉・近接ペアはありません (0 件)。", name="ok")
                return
            flt = robot.collision_filter
            with ui.VStack(spacing=4, height=0):
                for p in pairs[:40]:
                    sep_mm = (p.separation * 1000.0) if p.separation is not None else None
                    is_pen = sep_mm is None or sep_mm <= 0.0
                    kind_jp = {"within_component": "部位内", "between_components": "部位間", "environment": "環境"}.get(
                        p.kind, p.kind
                    )
                    sep_txt = f"{sep_mm:+.1f} mm" if sep_mm is not None else "接触"
                    comp_txt = ""
                    if p.component_a or p.component_b:
                        ca = p.component_a or "-"
                        cb_name = p.component_b or "環境"
                        comp_txt = f" ({ca})" if ca == cb_name else f" ({ca}↔{cb_name})"
                    target_b = p.link_b if p.link_b is not None else p.path_b
                    with ui.HStack(spacing=6, height=24):
                        ui.Label(
                            f"[{kind_jp}] {p.link_a} ↔ {target_b}{comp_txt}",
                            name="err" if is_pen else "warn",
                            width=0,
                        )
                        ui.Spacer()
                        ui.Label(sep_txt, name="err" if is_pen else "warn", width=72)
                        if p.link_b is not None:
                            existing_reason = flt.reason_for(p.link_a, p.link_b)
                            if existing_reason is None:
                                ui.Button(
                                    "この組を Filter 追加",
                                    width=136,
                                    clicked_fn=lambda la=p.link_a, lb=p.link_b: self._defer(
                                        lambda: self._on_add_single_pair_filter(la, lb)
                                    ),
                                )
                            else:
                                ui.Button(
                                    f"解除 ({existing_reason})",
                                    width=136,
                                    clicked_fn=lambda la=p.link_a, lb=p.link_b: self._defer(
                                        lambda: self._on_remove_single_pair_filter(la, lb)
                                    ),
                                )

    def _refresh_filter_list(self) -> None:
        counts, rows = self._ctrl.get_filter_summary_and_rows(include_auto=self._show_auto_filters_model.as_bool)
        if self._filter_summary_label is not None:
            robot = self._ctrl.robot
            ver = robot.collision_filter.version if robot is not None else 0
            breakdown = ", ".join(f"{k}: {v}" for k, v in sorted(counts.items())) or "なし"
            self._filter_summary_label.text = f"collision_filter (ver={ver}): {breakdown}"
        if self._filter_list_frame is None:
            return
        self._filter_list_frame.clear()
        with self._filter_list_frame:
            if not rows:
                ui.Label(
                    "ユーザー追加の除外ペアはありません (隣接リンク自動除外を見るには右上のチェックを ON にします)。",
                    name="muted",
                    word_wrap=True,
                )
                return
            with ui.VStack(spacing=4, height=0):
                for la, lb, reason in rows[:60]:
                    is_auto = reason in AUTO_REASONS
                    with ui.HStack(spacing=6, height=24):
                        ui.Label(f"{la} ↔ {lb}", name="muted" if is_auto else "", width=0)
                        ui.Spacer()
                        ui.Label(f"[{reason}]", name="muted" if is_auto else "ok", width=124)
                        ui.Button(
                            "解除",
                            width=56,
                            clicked_fn=lambda a=la, b=lb: self._defer(lambda: self._on_remove_single_pair_filter(a, b)),
                        )

    # ==========================================================================
    # タブ ④: 6DoF (位置+姿勢) リアルタイム IK イベントハンドラ
    # ==========================================================================

    def _on_ik_chain_link_changed(self, *, base_link: str | None, tip_link: str | None) -> None:
        if base_link is not None:
            self._ik_base_link = base_link
        if tip_link is not None:
            self._ik_tip_link = tip_link
            self._sync_ik_sliders_from_current_tip()
        self._defer(self._rebuild_active_tab_body)

    def _on_ik_solver_name_changed(self, solver_name: str) -> None:
        self._ik_solver_name = solver_name
        if self._realtime_ik_model.as_bool:
            self._apply_realtime_ik_now(update_sphere=True)

    def _on_ik_ori_mode_changed(self, new_idx: int) -> None:
        self._ik_ori_mode_idx = new_idx
        if self._realtime_ik_model.as_bool:
            self._apply_realtime_ik_now(update_sphere=True)
        self._defer(self._rebuild_active_tab_body)

    def _on_ik_dof_mask_toggled(self, dof_name: str, enabled: bool) -> None:
        self._ik_active_mask_by_dof[dof_name] = bool(enabled)
        if self._realtime_ik_model.as_bool:
            self._apply_realtime_ik_now(update_sphere=True)

    def _on_ik_slider_changed(self) -> None:
        if self._syncing_ik:
            return
        self._update_ik_quat_display()
        if not self._realtime_ik_model.as_bool or self._ctrl.robot is None:
            return
        self._apply_realtime_ik_now(update_sphere=True)

    def _on_app_update_tick(self, event) -> None:
        """毎フレーム監視: (1) 3D ターゲット座標軸の移動・回転に対する即時 6DoF IK 追従 / (2) バッチ View 連続ウェーブ駆動。"""
        if self._destroyed or not self.visible:
            return

        # (1) 3D Viewport 上で 3 軸ターゲット (/World/_GeometricExplorerIkTarget) が移動 (W) または回転 (E) されたら即時追従
        if self._active_tab == TAB_IK and self._realtime_ik_model.as_bool and self._ctrl.robot is not None:
            stage = self._ctrl.robot.stage
            prim = stage.GetPrimAtPath(IK_TARGET_PRIM_PATH)
            if prim and prim.IsValid():
                world_mtx = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0.0)
                t: Gf.Vec3d = world_mtx.ExtractTranslation()
                cur_xyz = (float(t[0]), float(t[1]), float(t[2]))
                # USD Gf.Matrix4d は行ベクトル形式なので転置して列ベクトル形式の 3x3 回転行列 (スケール正規化済み) を得る
                m_np = np.array([[world_mtx[r][c] for c in range(3)] for r in range(3)], dtype=float).T
                col_norms = np.maximum(np.linalg.norm(m_np, axis=0, keepdims=True), 1e-12)
                r_mat = m_np / col_norms
                q_arr = tf.matrix_to_quat(r_mat)
                cur_quat = (float(q_arr[0]), float(q_arr[1]), float(q_arr[2]), float(q_arr[3]))

                pose_changed = False
                if self._last_target_pose is None:
                    pose_changed = True
                else:
                    last_xyz, last_quat = self._last_target_pose
                    pos_diff = max(abs(cur_xyz[i] - last_xyz[i]) for i in range(3))
                    r_last = tf.quat_to_matrix(np.asarray(last_quat, dtype=float))
                    rot_diff_rad = float(np.linalg.norm(tf.rotation_vector(r_mat @ r_last.T)))
                    if pos_diff > 1e-4 or rot_diff_rad > 1e-3:
                        pose_changed = True

                if pose_changed:
                    self._last_target_pose = (cur_xyz, cur_quat)
                    rpy_deg = self._ctrl.quat_wxyz_to_rpy_deg(cur_quat)
                    self._syncing_ik = True
                    try:
                        self._ik_x_model.as_float = cur_xyz[0]
                        self._ik_y_model.as_float = cur_xyz[1]
                        self._ik_z_model.as_float = cur_xyz[2]
                        self._ik_roll_model.as_float = rpy_deg[0]
                        self._ik_pitch_model.as_float = rpy_deg[1]
                        self._ik_yaw_model.as_float = rpy_deg[2]
                    finally:
                        self._syncing_ik = False
                    self._update_ik_quat_display(cur_quat)
                    self._apply_realtime_ik_now(update_sphere=False, explicit_quat_wxyz=cur_quat)

        # (2) タブ ⑤ バッチ駆動の連続ウェーブアニメーション
        if self._batch_animate_model.as_bool and self._ctrl.view is not None:
            dt = float(event.payload.get("dt", 1.0 / 60.0)) if hasattr(event, "payload") and isinstance(event.payload, dict) else (1.0 / 60.0)
            next_phase = self._batch_phase_model.as_float + dt * 110.0
            if next_phase > 180.0:
                next_phase -= 360.0
            self._syncing_batch = True
            try:
                self._batch_phase_model.as_float = next_phase
            finally:
                self._syncing_batch = False
            self._apply_batch_wave_now(record_code=False)

    def _apply_realtime_ik_now(
        self,
        *,
        update_sphere: bool = True,
        explicit_quat_wxyz: tuple[float, float, float, float] | None = None,
        num_restarts: int = 0,
    ) -> dict[str, Any]:
        if self._ctrl.robot is None:
            return {}
        self._ensure_default_ik_links(sync_slider_to_tip=False)
        if not self._ik_base_link or not self._ik_tip_link:
            return {}

        xyz = (self._ik_x_model.as_float, self._ik_y_model.as_float, self._ik_z_model.as_float)
        rpy_deg = (self._ik_roll_model.as_float, self._ik_pitch_model.as_float, self._ik_yaw_model.as_float)
        quat_wxyz = explicit_quat_wxyz if explicit_quat_wxyz is not None else self._ctrl.rpy_deg_to_quat_wxyz(rpy_deg)
        if update_sphere:
            self._last_target_pose = (xyz, quat_wxyz)

        chain_dofs = self._ctrl.get_ik_chain_dof_names(self._ik_base_link, self._ik_tip_link)
        mask = [self._ik_active_mask_by_dof.get(dn, True) for dn in chain_dofs] if chain_dofs else None
        ori_mode = self._current_ik_orientation_mode()

        res = self._ctrl.solve_ik(
            self._ik_base_link,
            self._ik_tip_link,
            xyz,
            target_rpy_deg=rpy_deg,
            target_quat_wxyz=quat_wxyz,
            orientation_mode=ori_mode,  # type: ignore[arg-type]
            orientation_weight=max(0.01, self._ik_ori_weight_model.as_float),
            solver_name=self._ik_solver_name,
            active_dof_mask=mask,
            num_restarts=num_restarts,
            apply=True,
            apply_best_effort=self._ik_best_effort_model.as_bool,
            update_sphere=update_sphere,
        )
        if res.get("error"):
            self._last_ik_status_text = f"IK 注意: {res['error']}"
        else:
            state_tag = (
                "収束成功 (success=True)"
                if res["success"]
                else ("範囲外・最小二乗近似を追従中" if res.get("applied_best_effort") else "未収束 (success=False)")
            )
            ori_part = (
                f"  |  姿勢誤差={res['orientation_error_deg']:.3f} deg"
                if ori_mode == "full"
                else "  |  姿勢誤差=(none モード)"
            )
            self._last_ik_status_text = (
                f"リアルタイム IK [{state_tag}]: 反復={res['iterations']} 回  |  "
                f"位置誤差={res['position_error_mm']:.3f} mm{ori_part}  |  "
                f"有効軸={res['active_dofs']}/{res['chain_dofs']}"
            )
        if self._ik_result_label is not None:
            self._ik_result_label.text = self._last_ik_status_text
        self._sync_dof_slider_values_from_robot()
        if self._auto_check_model.as_bool:
            self.run_collision_query(record_code=False)
        elif self._auto_draw_model.as_bool:
            self._ctrl.robot.draw_colliders()
        self._sync_code_box()
        return res

    def _on_read_current_tip_pose(self) -> None:
        self._sync_ik_sliders_from_current_tip()

    def _on_select_ik_target_in_viewport(self) -> None:
        if self._ctrl.robot is None:
            return
        xyz = (self._ik_x_model.as_float, self._ik_y_model.as_float, self._ik_z_model.as_float)
        rpy = (self._ik_roll_model.as_float, self._ik_pitch_model.as_float, self._ik_yaw_model.as_float)
        quat = self._ctrl.rpy_deg_to_quat_wxyz(rpy)
        ensure_ik_target_frame(self._ctrl.robot.stage, IK_TARGET_PRIM_PATH, position=xyz, quat_wxyz=quat)
        omni.usd.get_context().get_selection().set_selected_prim_paths([IK_TARGET_PRIM_PATH], True)

    # ==========================================================================
    # タブ ⑤: バッチ駆動 (`GeometricRobotView`) イベントハンドラ
    # ==========================================================================

    def _current_batch_subset(self) -> str:
        return _BATCH_SUBSETS[self._batch_subset_idx][0]

    def _current_batch_scope(self) -> str:
        return _SCOPES[self._batch_scope_idx][0]

    def _current_batch_query_mode(self) -> str:
        return _BATCH_QUERY_MODES[self._batch_query_idx][0]

    def _on_close_batch_view(self) -> None:
        self._batch_animate_model.as_bool = False
        self._active_batch_options = None
        self._last_batch_load_text = "View を切断しました (元の USD 状態へ復元済み)"
        self._ctrl.close_view(remove_layer=True)
        self._update_status_bar()
        self._rebuild_active_tab_body()
        self._sync_code_box()

    def _on_batch_wave_slider_changed(self) -> None:
        if self._syncing_batch or self._ctrl.view is None:
            return
        self._apply_batch_wave_now(record_code=True)

    def _apply_batch_wave_now(self, *, record_code: bool = True) -> None:
        if self._ctrl.view is None:
            return
        self._ctrl.set_view_wave_pose(
            phase_deg=self._batch_phase_model.as_float,
            j0_deg=self._batch_j0_model.as_float,
            j1_deg=self._batch_j1_model.as_float,
            j2_deg=self._batch_j2_model.as_float,
            wave_amp_deg=self._batch_amp_model.as_float,
            subset=self._current_batch_subset(),
            record_code=record_code,
        )
        if self._batch_auto_check_model.as_bool:
            self.run_batch_collision_query(record_code=False)
        if record_code:
            self._sync_code_box()

    def _on_batch_all_zero(self) -> None:
        if self._ctrl.view is None:
            return
        self._batch_animate_model.as_bool = False
        self._ctrl.set_view_all_zero(subset=self._current_batch_subset())
        if self._batch_auto_check_model.as_bool:
            self.run_batch_collision_query(record_code=False)
        self._sync_code_box()

    def _on_batch_mixed_collision_pose(self) -> None:
        if self._ctrl.view is None:
            return
        self._batch_animate_model.as_bool = False
        self._ctrl.set_view_mixed_collision_pose()
        self.run_batch_collision_query(record_code=False)
        self._sync_code_box()

    def _on_batch_query_mode_changed(self, new_idx: int) -> None:
        self._batch_query_idx = new_idx
        if self._current_batch_query_mode() == "compute_clearances_batch" and self._batch_threshold_model.as_float <= 0.0:
            self._batch_threshold_model.as_float = 0.06
        self.run_batch_collision_query()

    def run_batch_collision_query(self, *, record_code: bool = True) -> list[list]:
        if self._ctrl.view is None:
            self._refresh_batch_hits_list()
            return []
        hits = self._ctrl.evaluate_view_collisions(
            scope=self._current_batch_scope(),  # type: ignore[arg-type]
            query_mode=self._current_batch_query_mode(),  # type: ignore[arg-type]
            threshold_m=self._batch_threshold_model.as_float,
            record_code=record_code,
        )
        if record_code:
            self._sync_code_box()
        self._refresh_batch_hits_list()
        return hits

    def _on_run_batch_benchmark(self) -> None:
        if self._ctrl.view is None:
            return
        self._batch_animate_model.as_bool = False
        res = self._ctrl.benchmark_view_batch(iterations=40, scope=self._current_batch_scope())  # type: ignore[arg-type]
        self._last_batch_bench_text = (
            f"{res['num_robots']} 台 ({res['execution_mode']}): "
            f"一括 FK+書込 中央値 = {res['median_fk_write_ms']:.3f} ms  /  "
            f"一括干渉判定 中央値 = {res['median_collide_ms']:.3f} ms  (合計 p95 = {res['p95_total_ms']:.3f} ms)"
        )
        if self._batch_bench_label is not None:
            self._batch_bench_label.text = self._last_batch_bench_text
        self._refresh_batch_hits_list()
        self._sync_code_box()

    def _refresh_batch_hits_list(self) -> None:
        if self._batch_summary_label is not None:
            self._batch_summary_label.text = self._ctrl.last_view_summary
        if self._batch_hits_frame is None:
            return
        self._batch_hits_frame.clear()
        view = self._ctrl.view
        hits = self._ctrl.last_view_hits
        paths = self._ctrl.view_paths
        with self._batch_hits_frame:
            if view is None:
                ui.Label(
                    "「指定した台数・間隔で自動配置して GeometricRobotView を構築」を押すと全ロボットの一括判定結果が並びます。",
                    name="muted",
                )
                return
            max_ui_rows = 80
            with ui.VStack(spacing=3, height=0):
                shown = 0
                omitted = 0
                for r_idx, r_hits in enumerate(hits):
                    # 多数台 (100 台超) でも UI が重くならないよう、干渉が発生している台を優先しつつ最大 80 行まで描画する
                    if shown >= max_ui_rows and not r_hits:
                        omitted += 1
                        continue
                    if shown >= max_ui_rows + 40:
                        omitted += 1
                        continue
                    shown += 1
                    r_label = paths[r_idx] if r_idx < len(paths) else f"Robot #{r_idx:02d}"
                    if not r_hits:
                        ui.Label(f"[{r_idx:02d}] {r_label}: 干渉・近接なし (0 件)", name="ok", height=18)
                    else:
                        preview = ", ".join(
                            f"{p.link_a}↔{p.link_b or p.path_b} ({(p.separation or 0.0)*1000:+.1f}mm)"
                            for p in r_hits[:3]
                        )
                        more = f" ほか {len(r_hits) - 3} 件" if len(r_hits) > 3 else ""
                        ui.Label(
                            f"[{r_idx:02d}] {r_label}: {len(r_hits)} 件 -> {preview}{more}",
                            name="err",
                            height=18,
                            elided_text=True,
                        )
                if omitted > 0:
                    ui.Label(f"... ほか {omitted} 台の行表示を省略 (判定自体は全 {len(hits)} 台分を実行済み)", name="muted", height=18)

    def _on_demo_single_batch_update(self) -> None:
        if self._ctrl.robot is None:
            return
        self._ctrl.demo_single_robot_batch_update()
        self._sync_dof_slider_values_from_robot()
        self._sync_ik_sliders_from_current_tip()
        if self._auto_check_model.as_bool:
            self.run_collision_query(record_code=False)
        self._sync_code_box()

    # ==========================================================================
    # タブ ⑥: JSON / URDF XML / コード履歴表示
    # ==========================================================================

    def _on_show_describe_json(self) -> None:
        if self._ctrl.robot is None:
            return
        self._inspector_text_model.as_string = self._ctrl.get_describe_json()
        self._sync_code_box()

    def _on_show_filter_json(self) -> None:
        if self._ctrl.robot is None:
            return
        self._inspector_text_model.as_string = self._ctrl.get_filter_json()
        self._sync_code_box()

    def _on_show_urdf_xml(self) -> None:
        if self._ctrl.robot is None:
            return
        self._inspector_text_model.as_string = self._ctrl.get_urdf_xml()
        self._sync_code_box()

    def _on_show_code_history_in_tab(self) -> None:
        self._inspector_text_model.as_string = self._ctrl.code_history_text
