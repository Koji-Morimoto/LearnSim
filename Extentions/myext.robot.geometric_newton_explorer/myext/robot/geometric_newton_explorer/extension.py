"""`myext.robot.geometric_newton_explorer` の拡張エントリポイント (`omni.ext.IExt`)。

設計意図:
- メニュー「MyExt > Geometric Robot Explorer (Newton)」を `omni.kit.actions.core` + `omni.kit.menu.utils` で登録し、
  非推奨の `onclick_fn` 警告を出さずにウィンドウの表示・非表示を切り替えられるようにする。
- Stage の `CLOSING` / `CLOSED` イベントで接続中の `GeometricRobot` を安全に閉じ、
  `OPENED` イベントで新しいステージのロボット候補を自動再スキャンする。
- `on_shutdown()` でロボット接続・ウィンドウ・イベント購読・アクション・メニューをすべて対で解放し、
  拡張機能の ON/OFF (ホットリロード) を繰り返しても残骸を残さない。
"""

from __future__ import annotations

from typing import Any

import carb.settings
import omni.ext
import omni.kit.actions.core as actions_core
import omni.kit.menu.utils as menu_utils
from omni.kit.menu.utils import MenuItemDescription
import omni.usd

from .explorer_window import GeometricRobotExplorerWindow
from .robot_session_controller import RobotSessionController

EXT_NAME = "myext.robot.geometric_newton_explorer"
SETTINGS_PREFIX = f"/exts/{EXT_NAME}"
MENU_GROUP = "MyExt"
MENU_ITEM_LABEL = "Geometric Robot Explorer (Newton)"
ACTION_TOGGLE = "toggle_explorer_window"

_instance: GeometricRobotExplorerExtension | None = None


def get_instance() -> GeometricRobotExplorerExtension | None:
    """現在有効な `GeometricRobotExplorerExtension` インスタンスを返す。"""
    return _instance


class GeometricRobotExplorerExtension(omni.ext.IExt):
    """`myext.robot.geometric_newton` 学習・操作パネルの拡張機能本体。"""

    def __init__(self) -> None:
        super().__init__()
        self._ext_id: str = ""
        self._controller: RobotSessionController | None = None
        self._window: GeometricRobotExplorerWindow | None = None
        self._menu_items: list[MenuItemDescription] | None = None
        self._action_registered: bool = False
        self._stage_sub: Any = None

    @property
    def controller(self) -> RobotSessionController | None:
        return self._controller

    @property
    def window(self) -> GeometricRobotExplorerWindow | None:
        return self._window

    def on_startup(self, ext_id: str) -> None:
        global _instance
        self._ext_id = ext_id
        self._controller = RobotSessionController()

        settings = carb.settings.get_settings()
        open_on_startup = bool(settings.get(f"{SETTINGS_PREFIX}/open_window_on_startup") is not False)
        auto_check = bool(settings.get(f"{SETTINGS_PREFIX}/auto_check_on_dof_change") is not False)
        auto_draw = bool(settings.get(f"{SETTINGS_PREFIX}/auto_draw_colliders") is not False)

        # Action + トップメニュー登録
        registry = actions_core.get_action_registry()
        registry.register_action(
            EXT_NAME,
            ACTION_TOGGLE,
            self.toggle_window,
            display_name=MENU_ITEM_LABEL,
            description="GeometricRobot (Newton) の対話操作・自己干渉フィルタパネルを開閉する",
        )
        self._action_registered = True

        self._menu_items = [
            MenuItemDescription(
                name=MENU_ITEM_LABEL,
                onclick_action=(EXT_NAME, ACTION_TOGGLE),
                ticked_fn=self._is_window_visible,
            )
        ]
        menu_utils.add_menu_items(self._menu_items, MENU_GROUP)

        # Stage イベント購読 (ステージ閉鎖時のクリーン解放と新規ステージオープン時の再スキャン)
        usd_ctx = omni.usd.get_context()
        if usd_ctx is not None:
            self._stage_sub = usd_ctx.get_stage_event_stream().create_subscription_to_pop(
                self._on_stage_event,
                name=f"{EXT_NAME}.stage_events",
            )

        if open_on_startup:
            self._ensure_window(auto_check=auto_check, auto_draw=auto_draw)
            if self._window is not None:
                self._window.visible = True
            menu_utils.refresh_menu_items(MENU_GROUP)

        _instance = self

    def on_shutdown(self) -> None:
        global _instance
        if _instance is self:
            _instance = None

        self._stage_sub = None

        if self._controller is not None:
            self._controller.close_robot(remove_layer=True)

        if self._window is not None:
            self._window.destroy()
            self._window = None

        self._controller = None

        if self._menu_items is not None:
            menu_utils.remove_menu_items(self._menu_items, MENU_GROUP)
            self._menu_items = None

        if self._action_registered:
            try:
                actions_core.get_action_registry().deregister_action(EXT_NAME, ACTION_TOGGLE)
            except Exception:
                pass
            self._action_registered = False

    def _ensure_window(self, *, auto_check: bool = True, auto_draw: bool = True) -> GeometricRobotExplorerWindow:
        if self._window is None:
            assert self._controller is not None
            self._window = GeometricRobotExplorerWindow(
                self._controller,
                auto_check_on_dof=auto_check,
                auto_draw_colliders=auto_draw,
            )
            self._window.set_visibility_changed_fn(lambda _v: menu_utils.refresh_menu_items(MENU_GROUP))
        return self._window

    def _is_window_visible(self) -> bool:
        return bool(self._window is not None and self._window.visible)

    def show_window(self) -> GeometricRobotExplorerWindow:
        win = self._ensure_window()
        win.visible = True
        menu_utils.refresh_menu_items(MENU_GROUP)
        return win

    def toggle_window(self) -> None:
        win = self._ensure_window()
        win.visible = not win.visible
        menu_utils.refresh_menu_items(MENU_GROUP)

    def _on_stage_event(self, event) -> None:
        etype = int(event.type)
        current_stage = omni.usd.get_context().get_stage()
        # `ctx.new_stage()` 直後に同じフレームで新ステージへ `GeometricRobot` を接続した場合、
        # 次フレームの `app.update()` で旧ステージ分の `CLOSING` / `CLOSED` イベントが遅延到着する。
        # `robot.stage != current_stage` を確認することで、既に新ステージへ接続済みのインスタンスを誤切断しない。
        if etype in (int(omni.usd.StageEventType.CLOSING), int(omni.usd.StageEventType.CLOSED)):
            if self._controller is not None:
                if self._controller.robot is not None and self._controller.robot.stage != current_stage:
                    self._controller.close_robot(remove_layer=False)
                    if self._window is not None:
                        self._window._refresh_all_after_structure_change()
                if (
                    self._controller.view is not None
                    and self._controller.view.robots
                    and self._controller.view.robots[0].stage != current_stage
                ):
                    self._controller.close_view(remove_layer=False, record_code=False)
                    if self._window is not None:
                        self._window._refresh_all_after_structure_change()
        elif etype == int(omni.usd.StageEventType.OPENED):
            if self._controller is not None:
                if self._controller.robot is not None and self._controller.robot.stage != current_stage:
                    self._controller.close_robot(remove_layer=False)
                    if self._window is not None:
                        self._window._refresh_all_after_structure_change()
                if (
                    self._controller.view is not None
                    and self._controller.view.robots
                    and self._controller.view.robots[0].stage != current_stage
                ):
                    self._controller.close_view(remove_layer=False, record_code=False)
                    if self._window is not None:
                        self._window._refresh_all_after_structure_change()
            if self._window is not None:
                # すでに接続中のロボットまたは View があるときは入力済み Prim パスを上書きしない
                has_active = self._controller is not None and (
                    self._controller.robot is not None or self._controller.view is not None
                )
                self._window.rescan_stage_roots(auto_select=not has_active)
