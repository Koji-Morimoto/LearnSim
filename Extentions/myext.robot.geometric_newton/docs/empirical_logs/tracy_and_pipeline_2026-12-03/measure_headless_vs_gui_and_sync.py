"""非 Headless (最小構成 GUI) の下限コスト vs Headless の到達 FPS、および Play ON 時の updateToUsd 設定確認スクリプト。

mode 引数:
  --bench-mode min_gui       : isaacsim.exp.base.python.kit, headless=False (最小 GUI ウィンドウ)
  --bench-mode headless      : isaacsim.exp.base.python.kit, headless=True (オフスクリーン描画 ON vs OFF vs 純幾何ループ)
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import traceback
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
OUT_DIR = Path(__file__).resolve().parent / "tracy_out"
os.environ.setdefault("WARP_CACHE_PATH", str(Path(__file__).resolve().parent / "warp_cache"))


def measure_loop(step_fn, frames: int = 400, warmup: int = 50) -> dict[str, float]:
    import numpy as np

    for i in range(warmup):
        step_fn(i)
    dts: list[float] = []
    t_start = time.perf_counter()
    for i in range(frames):
        t0 = time.perf_counter()
        step_fn(warmup + i)
        dts.append((time.perf_counter() - t0) * 1000.0)
    elapsed = time.perf_counter() - t_start
    arr = np.array(dts, dtype=np.float64)
    return {
        "mean_fps": round(float(frames / elapsed), 1),
        "median_ms": round(float(np.median(arr)), 4),
        "mean_ms": round(float(np.mean(arr)), 4),
        "min_ms": round(float(np.min(arr)), 4),
        "p95_ms": round(float(np.percentile(arr, 95)), 4),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--bench-mode", choices=("min_gui", "headless"), required=True)
    args, unknown = parser.parse_known_args()
    sys.argv = [sys.argv[0], *unknown]

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    is_headless = args.bench_mode == "headless"
    app = create_simulation_app(
        {
            "headless": is_headless,
            "width": 256,
            "height": 144,
            "window_width": 640,
            "window_height": 480,
            "extra_args": [
                "--/app/renderer/sleepMsOutOfFocus=0",
                "--/app/renderer/sleepMsOnFocus=0",
            ],
        },
        extra_extensions=("omni.physx.fabric", "myext.robot.geometric_newton"),
    )
    try:
        import carb.profiler
        import carb.settings
        import numpy as np
        import omni.kit.viewport.utility as vp_util
        import omni.usd
        from pxr import UsdGeom, UsdPhysics
        from myext.robot.geometric_newton import GeometricRobot

        settings = carb.settings.get_settings()
        settings.set("/app/runLoops/main/rateLimitEnabled", False)
        settings.set("/app/runLoops/rendering_0/rateLimitEnabled", False)
        settings.set("/app/runLoops/present/rateLimitEnabled", False)
        settings.set("/app/vsync", False)
        settings.set("/rtx/ecoMode/enabled", False)
        settings.set("/persistent/app/viewport/defaults/tickRate", 0)

        for _ in range(40):
            app.update()

        vp = vp_util.get_active_viewport()

        # Play ON 時の USD 書き戻し関連設定の既定値を確認
        physx_usd_settings = {
            k: settings.get(k)
            for k in (
                "/physics/updateToUsd",
                "/physics/updateParticlesToUsd",
                "/physics/updateVelocitiesToUsd",
                "/physics/updateForceSensorsToUsd",
                "/physics/updateResidualsToUsd",
                "/physics/fabricEnabled",
                "/omnihydra/useSceneGraphInstancing",
            )
        }

        out: dict[str, object] = {
            "bench_mode": args.bench_mode,
            "physx_usd_settings": physx_usd_settings,
        }

        if not is_headless:
            # 1. 最小 Base Python GUI (ウィンドウ + Viewport 256x144 + UI 有り, Async ON)
            out["min_base_gui_with_ui_async"] = measure_loop(lambda _: app.update(), frames=400)

            # 2. 最小 Base Python GUI + UI 非表示 (Viewport 描画とウィンドウ Swapchain のみ)
            settings.set("/app/window/hideUi", True)
            out["min_base_gui_hide_ui_async"] = measure_loop(lambda _: app.update(), frames=400)

            # 3. 最小 Base Python GUI + 同期描画 (asyncRendering=False)
            settings.set("/app/asyncRendering", False)
            settings.set("/app/asyncRenderingLowLatency", False)
            out["min_base_gui_hide_ui_sync"] = measure_loop(lambda _: app.update(), frames=400)

            # 4. ウィンドウは開いたまま Viewport の 3D 描画更新 (vp.updates_enabled=False) まで止めた純粋な OS Window + Kit ループ床
            if vp is not None:
                vp.updates_enabled = False
            out["min_base_gui_window_only_no_vp_render"] = measure_loop(lambda _: app.update(), frames=400)
        else:
            # Headless 1: 既定のまま app.update() (実は headless=True でも Viewport0 のオフスクリーン RTX 描画が走るか検証!)
            out["headless_default_app_update_with_offscreen_vp"] = measure_loop(lambda _: app.update(), frames=400)

            # Headless 2: Viewport0 のオフスクリーン RTX 描画を停止した純 Kit app.update() (空シーン)
            if vp is not None:
                vp.updates_enabled = False
            out["headless_app_update_vp_disabled_empty"] = measure_loop(lambda _: app.update(), frames=600)

            # Headless 3: UR10e + Robotiq_2F_85 を載せて GeometricRobot.set_dof_positions + app.update() (vp 停止)
            ctx = omni.usd.get_context()
            ctx.new_stage()
            st = ctx.get_stage()
            UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(st, 1.0)
            UsdGeom.Xform.Define(st, "/World")
            UsdPhysics.Scene.Define(st, "/World/PhysicsScene")
            prim = st.DefinePrim("/World/Robot", "Xform")
            prim.GetReferences().AddReference(UR10E_USD.as_posix())
            prim.GetVariantSets().GetVariantSet("Gripper").SetVariantSelection("Robotiq_2F_85")
            for _ in range(10):
                app.update()
            vp2 = vp_util.get_active_viewport()
            if vp2 is not None:
                vp2.updates_enabled = False

            robot = GeometricRobot.from_articulation(st, "/World/Robot")
            robot.ignore_touching_pairs()
            q = np.zeros(robot.num_dofs, dtype=np.float64)

            def step_geo_with_app_update(i: int) -> None:
                q[0] = 0.5 * float(np.sin(i * 0.05))
                q[1] = -0.7
                robot.set_dof_positions(q)
                app.update()

            out["headless_ur10e_geo_fk_plus_app_update_vp_off"] = measure_loop(step_geo_with_app_update, frames=600)

            # Headless 4: app.update() すら不要な純粋 GeometricRobot ループ (FK + Fabric 書込のみ / FK + Newton 干渉判定)
            def step_geo_pure_fk(i: int) -> None:
                q[0] = 0.5 * float(np.sin(i * 0.05))
                robot.set_dof_positions(q)

            def step_geo_fk_plus_newton_col(i: int) -> None:
                q[0] = 0.5 * float(np.sin(i * 0.05))
                robot.set_dof_positions(q)
                robot.check_collisions()

            out["headless_ur10e_geo_pure_fk_no_app_update"] = measure_loop(step_geo_pure_fk, frames=1000)
            out["headless_ur10e_geo_fk_plus_newton_col_no_app_update"] = measure_loop(
                step_geo_fk_plus_newton_col, frames=600
            )

        out_file = OUT_DIR / f"fps_floor_{args.bench_mode}.json"
        out_file.write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"SUCCESS wrote {out_file}", flush=True)
    except Exception:
        traceback.print_exc(file=sys.stdout)
        sys.stdout.flush()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
