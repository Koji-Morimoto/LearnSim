"""Isaac Sim Full GUI (isaacsim.exp.full.kit) の空シーンにおける:
1. 既定 120 FPS 設定で ~110 FPS に頭打ちする原因の実測 (OS Sleep ジッタ vs BusyLoop)
2. レート制限解除時 (Uncapped) の最大 FPS と、空シーン 1 フレーム内で何に何 ms かかっているかの Tracy 計測
3. carb.profiler.begin/end の Python 呼び出しオーバーヘッド (OFF 時 / ON 時) の実測
"""

from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
OUT_JSON = Path(__file__).resolve().parent / "tracy_out" / "empty_gui_metrics.json"
os.environ.setdefault("WARP_CACHE_PATH", str(Path(__file__).resolve().parent / "warp_cache"))


def main() -> None:
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    # ユーザーが普段起動する isaac-sim.bat と同じ Full GUI (isaacsim.exp.full.kit) をウィンドウ有りで起動する。
    # 起動ロード中のノイズが Tracy CSV に混ざらないよう、最初は profilerMask=0 にしておく。
    app = create_simulation_app(
        {
            "headless": False,
            "experience": (ISAAC_ROOT / "apps/isaacsim.exp.full.kit").as_posix(),
            "extra_args": [
                "--/app/profilerMask=0",
            ],
        }
    )
    try:
        import carb.profiler
        import carb.settings
        import numpy as np
        import omni.kit.viewport.utility as vp_util

        settings = carb.settings.get_settings()
        prof = carb.profiler.acquire_profiler_interface()

        # 起動直後のシェーダ・UI 初期化が落ち着くまで 90 フレーム進める
        prof.set_capture_mask(0)
        for _ in range(90):
            app.update()

        vp_api = vp_util.get_active_viewport()

        # 起動直後の既定設定ダンプ
        initial_settings = {
            "main_rateLimitEnabled": settings.get("/app/runLoops/main/rateLimitEnabled"),
            "main_rateLimitFrequency": settings.get("/app/runLoops/main/rateLimitFrequency"),
            "main_rateLimitUseBusyLoop": settings.get("/app/runLoops/main/rateLimitUseBusyLoop"),
            "rendering0_rateLimitEnabled": settings.get("/app/runLoops/rendering_0/rateLimitEnabled"),
            "rendering0_rateLimitFrequency": settings.get("/app/runLoops/rendering_0/rateLimitFrequency"),
            "rendering0_rateLimitUseBusyLoop": settings.get("/app/runLoops/rendering_0/rateLimitUseBusyLoop"),
            "present_rateLimitEnabled": settings.get("/app/runLoops/present/rateLimitEnabled"),
            "present_rateLimitFrequency": settings.get("/app/runLoops/present/rateLimitFrequency"),
            "asyncRendering": settings.get("/app/asyncRendering"),
            "vsync": settings.get("/app/vsync"),
            "ecoMode": settings.get("/rtx/ecoMode/enabled"),
        }

        def measure_regime(zone_name: str, frames: int, record_tracy: bool) -> dict[str, float]:
            # 設定変更が反映されるまで 30 フレーム馴染ませる
            for _ in range(30):
                app.update()

            frame_Wall_ms: list[float] = []
            hud_fps_samples: list[float] = []

            if record_tracy:
                prof.set_capture_mask(1)
            t_total_0 = time.perf_counter()
            for i in range(frames):
                t0 = time.perf_counter()
                if record_tracy:
                    carb.profiler.begin(1, zone_name)
                app.update()
                if record_tracy:
                    carb.profiler.end(1)
                dt_ms = (time.perf_counter() - t0) * 1000.0
                frame_Wall_ms.append(dt_ms)
                if vp_api is not None and i >= 30:
                    hud_fps_samples.append(float(vp_api.fps))
            total_sec = time.perf_counter() - t_total_0
            if record_tracy:
                prof.set_capture_mask(0)

            arr = np.array(frame_Wall_ms[20:], dtype=np.float64)
            hud_arr = np.array(hud_fps_samples, dtype=np.float64) if hud_fps_samples else np.array([0.0])
            return {
                "frames": frames,
                "mean_wall_fps": round(float(frames / total_sec), 2),
                "median_frame_ms": round(float(np.median(arr)), 3),
                "mean_frame_ms": round(float(np.mean(arr)), 3),
                "p95_frame_ms": round(float(np.percentile(arr, 95)), 3),
                "hud_fps_median": round(float(np.median(hud_arr)), 2),
                "hud_fps_mean": round(float(np.mean(hud_arr)), 2),
            }

        regimes: dict[str, object] = {}

        # Regime 1: 起動直後の完全既定状態 (120Hz, rateLimitUseBusyLoop=False, ecoMode=既定)
        regimes["1_default_120hz_sleep_ecomode_on"] = measure_regime(
            "REGIME_1_DEFAULT_120HZ_SLEEP", frames=240, record_tracy=True
        )

        # Regime 2: ecoMode=False (毎フレーム RTX 描画を回した状態) + 既定 120Hz Sleep
        settings.set("/rtx/ecoMode/enabled", False)
        regimes["2_default_120hz_sleep_ecomode_off"] = measure_regime(
            "REGIME_2_120HZ_SLEEP_RENDER_ACTIVE", frames=240, record_tracy=True
        )

        # Regime 3: 120Hz のまま rateLimitUseBusyLoop=True に変更 (OS Sleep ジッタを排除)
        settings.set("/app/runLoops/main/rateLimitUseBusyLoop", True)
        settings.set("/app/runLoops/rendering_0/rateLimitUseBusyLoop", True)
        regimes["3_120hz_busyloop_true"] = measure_regime(
            "REGIME_3_120HZ_BUSYLOOP", frames=240, record_tracy=False
        )

        # Regime 4: レート制限 + VSync 全解除 (Full GUI ウィンドウ + Viewport 描画の上限 FPS を測定)
        settings.set("/app/runLoops/main/rateLimitEnabled", False)
        settings.set("/app/runLoops/rendering_0/rateLimitEnabled", False)
        settings.set("/app/runLoops/present/rateLimitEnabled", False)
        settings.set("/app/vsync", False)
        regimes["4_uncapped_full_gui"] = measure_regime(
            "REGIME_4_UNCAPPED_FULL_GUI", frames=300, record_tracy=True
        )

        # Regime 5: さらに Editor UI パネル群 (omni.ui) を非表示にして Viewport 3D 描画のみにした場合
        settings.set("/app/window/hideUi", True)
        regimes["5_uncapped_viewport_only_hide_ui"] = measure_regime(
            "REGIME_5_UNCAPPED_HIDE_UI", frames=300, record_tracy=True
        )

        # carb.profiler.begin / end の Python オーバーヘッド計測 (10,000 回平均)
        n_calls = 20000
        prof.set_capture_mask(0)
        t0 = time.perf_counter()
        for _ in range(n_calls):
            pass
        empty_loop_ns = (time.perf_counter() - t0) * 1e9 / n_calls

        t0 = time.perf_counter()
        for _ in range(n_calls):
            carb.profiler.begin(1, "noop_zone")
            carb.profiler.end(1)
        off_ns = (time.perf_counter() - t0) * 1e9 / n_calls - empty_loop_ns

        prof.set_capture_mask(1)
        t0 = time.perf_counter()
        for _ in range(n_calls):
            carb.profiler.begin(1, "active_microbench_zone")
            carb.profiler.end(1)
        on_ns = (time.perf_counter() - t0) * 1e9 / n_calls - empty_loop_ns
        prof.set_capture_mask(0)

        out = {
            "gpu_note": "Local machine GPU measured via Kit/RTX",
            "initial_settings": initial_settings,
            "regimes": regimes,
            "carb_profiler_python_overhead_ns_per_pair": {
                "when_mask_0_profiling_off_ns": round(float(max(0.0, off_ns)), 1),
                "when_mask_1_tracy_recording_ns": round(float(max(0.0, on_ns)), 1),
            },
        }
        OUT_JSON.write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
        print("=== EMPTY_GUI_METRICS_WRITTEN ===", OUT_JSON, flush=True)
    finally:
        app.close()


if __name__ == "__main__":
    main()
