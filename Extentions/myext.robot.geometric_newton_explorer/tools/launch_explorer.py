"""Geometric Robot Explorer (Newton) を日本語フォント・HUD FPS・必須拡張付きで単体起動するスクリプト。

実行方法:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton_explorer\\tools\\launch_explorer.py
    (または拡張フォルダ直下の try_geometric_newton_explorer.bat を実行)
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXT_DIR = HERE.parent
ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or EXT_DIR.parents[2])

TOOLS_MYEXT = ISAAC_ROOT / "tools" / "myext"
if str(TOOLS_MYEXT) not in sys.path:
    sys.path.insert(0, str(TOOLS_MYEXT))

from sim_app_launcher import create_simulation_app  # noqa: E402


def _japanese_ui_args(isaac_root: Path) -> list[str]:
    """`omni.ui` のメニュー・タイトルバー・コンボポップアップまで日本語を表示するための起動引数。"""
    hits = sorted(glob.glob(str(isaac_root / "extscache" / "omni.kit.renderer.imgui-*" / "data" / "tests" / "fonts")))
    if not hits:
        return []
    fonts = hits[-1].replace("\\", "/")
    return [
        f"--/app/font/customFontPath={fonts}/NotoSansJP-SemiBold.ttf",
        f"--/app/font/customRegionFiles=[{fonts}/japanese_all.txt]",
    ]


def main() -> None:
    parser = argparse.ArgumentParser(description="Geometric Robot Explorer (Newton) GUI 起動スクリプト")
    parser.add_argument("--headless", action="store_true", help="ウィンドウを出さずに起動する (自動テスト用)")
    parser.add_argument("--frames", type=int, default=0, help="指定フレーム数だけ回して終了する (0=閉じるまで常駐)")
    parser.add_argument(
        "--sample",
        choices=("dual_arm", "ur10e", "mdh", "none"),
        default="dual_arm",
        help="起動直後に読み込む体験ステージ (既定: dual_arm)",
    )
    args, _ = parser.parse_known_args()

    extra_args = _japanese_ui_args(ISAAC_ROOT) + ["--/app/file/ignoreUnsavedOnExit=true"]
    if os.environ.get("ISAAC_NVTX_PROFILE", "").strip() in ("1", "true", "TRUE", "yes"):
        extra_args.append("--/profiler/enabled=true")
    app = create_simulation_app(
        {
            "headless": args.headless,
            "width": 1440,
            "height": 900,
            "extra_args": extra_args,
        },
        extra_extensions=(
            "myext.robot.geometric_newton",
            "myext.robot.geometric_newton_explorer",
        ),
    )

    try:
        from pxr import Gf, UsdGeom
        import omni.ui as ui
        import omni.usd
        from myext.robot.geometric_newton_explorer import get_instance

        for _ in range(5):
            app.update()

        ext = get_instance()
        if ext is not None:
            from omni.kit.viewport.utility import get_active_viewport_window

            for panel_name in ("Content", "Console", "Property", "Stage", "Render Settings", "Layer"):
                try:
                    ui.Workspace.show_window(panel_name, False)
                except Exception:
                    pass
            win = ext.show_window()
            for _ in range(3):
                app.update()
            if win._window is not None and not win._window.docked:
                vw = get_active_viewport_window()
                vp_handle = ui.Workspace.get_window(vw.title if vw is not None else "Viewport")
                if vp_handle is not None:
                    win._window.dock_in(vp_handle, ui.DockPosition.RIGHT, 0.70)
                    for _ in range(10):
                        app.update()
            if args.sample == "dual_arm":
                win.load_dual_arm_sample()
            elif args.sample == "ur10e":
                win.load_ur10e_sample()
            elif args.sample == "mdh":
                win.load_mdh_sample()

            # 見やすい斜め俯瞰へアクティブカメラを配置する
            try:
                import numpy as np
                from isaacsim.core.utils.viewports import set_camera_view

                set_camera_view(
                    eye=np.array([1.85, -1.65, 1.40], dtype=float),
                    target=np.array([0.05, 0.0, 0.58], dtype=float),
                    camera_prim_path="/OmniverseKit_Persp",
                )
            except Exception:
                pass

        if args.frames > 0:
            for _ in range(args.frames):
                app.update()
        else:
            while app.is_running():
                app.update()
    finally:
        app.close()


if __name__ == "__main__":
    main()
