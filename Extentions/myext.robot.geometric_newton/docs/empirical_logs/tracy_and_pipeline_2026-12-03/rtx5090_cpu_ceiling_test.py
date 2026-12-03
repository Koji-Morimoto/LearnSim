"""GPU 負荷を極小 (256x144 解像度 < 1ms = RTX 5090 の空シーン相当) にしたときの、
Isaac Sim Full GUI の全スロットル設定ダンプと段階的解除による上限 FPS 実測。"""

from __future__ import annotations

import json
import os
import sys
import time
import traceback
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
OUT_JSON = Path(__file__).resolve().parent / "tracy_out" / "rtx5090_equivalent_cpu_ceiling.json"
os.environ.setdefault("WARP_CACHE_PATH", str(Path(__file__).resolve().parent / "warp_cache"))


def main() -> None:
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    app = create_simulation_app(
        {
            "headless": False,
            "width": 256,
            "height": 144,
            "window_width": 640,
            "window_height": 480,
            "experience": (ISAAC_ROOT / "apps/isaacsim.exp.full.kit").as_posix(),
            "extra_args": [
                "--/app/renderer/sleepMsOutOfFocus=0",
                "--/app/renderer/sleepMsOnFocus=0",
            ],
        }
    )
    try:
        import carb.settings
        import numpy as np
        import omni.kit.viewport.utility as vp_util

        settings = carb.settings.get_settings()
        for _ in range(90):
            app.update()
        vp = vp_util.get_active_viewport()

        throttle_dump = {
            k: settings.get(k)
            for k in (
                "/app/runLoops/main/rateLimitEnabled",
                "/app/runLoops/main/rateLimitFrequency",
                "/app/runLoops/main/rateLimitUseBusyLoop",
                "/app/runLoops/rendering_0/rateLimitEnabled",
                "/app/runLoops/rendering_0/rateLimitFrequency",
                "/app/runLoops/rendering_0/rateLimitUseBusyLoop",
                "/app/runLoops/present/rateLimitEnabled",
                "/app/runLoops/present/rateLimitFrequency",
                "/app/renderer/sleepMsOnFocus",
                "/app/renderer/sleepMsOutOfFocus",
                "/persistent/app/viewport/defaults/tickRate",
                "/rtx/hydra/supportMultiTickRate",
                "/app/vsync",
                "/app/asyncRendering",
                "/rtx/ecoMode/enabled",
            )
        }

        def run_case(frames: int = 360) -> dict[str, float]:
            for _ in range(40):
                app.update()
            dts: list[float] = []
            huds: list[float] = []
            t_start = time.perf_counter()
            for i in range(frames):
                t0 = time.perf_counter()
                app.update()
                dts.append((time.perf_counter() - t0) * 1000.0)
                if vp is not None and i >= 80:
                    huds.append(float(vp.fps))
            elapsed = time.perf_counter() - t_start
            arr = np.array(dts[40:], dtype=np.float64)
            h_arr = np.array(huds, dtype=np.float64) if huds else np.array([0.0])
            return {
                "wall_mean_fps": round(float(frames / elapsed), 2),
                "median_frame_ms": round(float(np.median(arr)), 3),
                "mean_frame_ms": round(float(np.mean(arr)), 3),
                "min_frame_ms": round(float(np.min(arr)), 3),
                "p95_frame_ms": round(float(np.percentile(arr, 95)), 3),
                "hud_fps_median": round(float(np.median(h_arr)), 2),
            }

        results: dict[str, object] = {"startup_throttle_settings": throttle_dump}

        # Case 1: 既定 120Hz (rateLimitUseBusyLoop=False, OS Sleep) + ecoMode=False
        settings.set("/rtx/ecoMode/enabled", False)
        results["1_120hz_default_os_sleep"] = run_case()

        # Case 2: 120Hz + rateLimitUseBusyLoop=True (OS Sleep ジッタを除去)
        settings.set("/app/runLoops/main/rateLimitUseBusyLoop", True)
        settings.set("/app/runLoops/rendering_0/rateLimitUseBusyLoop", True)
        results["2_120hz_busyloop_true"] = run_case()

        # Case 3: 全 RunLoop rateLimitEnabled=False + VSync=False + Viewport tickRate 制限解除 (0 / -1)
        settings.set("/app/runLoops/main/rateLimitEnabled", False)
        settings.set("/app/runLoops/rendering_0/rateLimitEnabled", False)
        settings.set("/app/runLoops/present/rateLimitEnabled", False)
        settings.set("/app/vsync", False)
        settings.set("/persistent/app/viewport/defaults/tickRate", 0)
        if vp is not None:
            try:
                vp.fps = 0
            except Exception:
                pass
        results["3_uncapped_full_gui_async"] = run_case()

        # Case 4: さらに asyncRendering=False (同期 1 スレッド描画)
        settings.set("/app/asyncRendering", False)
        settings.set("/app/asyncRenderingLowLatency", False)
        results["4_uncapped_full_gui_sync"] = run_case()

        # Case 5: さらに Editor UI パネル群 (omni.ui) 非表示 (/app/window/hideUi=True)
        settings.set("/app/window/hideUi", True)
        results["5_uncapped_viewport_only_hide_ui"] = run_case()

        OUT_JSON.write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
        print("SUCCESS solo rtx5090_equivalent_cpu_ceiling written", flush=True)
    except Exception:
        traceback.print_exc(file=sys.stdout)
        sys.stdout.flush()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
