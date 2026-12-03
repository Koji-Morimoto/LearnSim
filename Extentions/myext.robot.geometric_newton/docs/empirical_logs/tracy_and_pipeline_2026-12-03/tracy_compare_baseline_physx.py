"""Tracy 比較用ベースライン: 標準 PhysX Articulation + overlap_shape (UR10e + Robotiq_2F_85 × 8 台, Play ON, 200 フレーム)。"""

from __future__ import annotations

import json
import os
import sys
import time
import traceback
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
OUT_JSON = Path(__file__).resolve().parent / "tracy_out" / "compare_baseline_physx.json"
os.environ.setdefault("WARP_CACHE_PATH", str(Path(__file__).resolve().parent / "warp_cache"))

NUM_ROBOTS = 8
WARMUP_FRAMES = 30
BENCH_FRAMES = 200


def main() -> None:
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    app = create_simulation_app(
        {
            "headless": False,
            "width": 640,
            "height": 360,
            "fast_shutdown": False,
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
        import omni.physx
        import omni.timeline
        import omni.usd
        from pxr import PhysicsSchemaTools, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
        from isaacsim.core.experimental.prims import Articulation

        settings = carb.settings.get_settings()
        settings.set("/app/runLoops/main/rateLimitEnabled", False)
        settings.set("/app/runLoops/rendering_0/rateLimitEnabled", False)
        settings.set("/app/runLoops/present/rateLimitEnabled", False)
        settings.set("/app/vsync", False)
        settings.set("/rtx/ecoMode/enabled", False)

        ctx = omni.usd.get_context()
        ctx.new_stage()
        stage = ctx.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.Xform.Define(stage, "/World")
        UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1200.0)
        UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")

        robot_paths: list[str] = []
        for idx in range(NUM_ROBOTS):
            parent_path = f"/World/Env_{idx}"
            env_xf = UsdGeom.Xform.Define(stage, parent_path)
            env_xf.AddTranslateOp().Set((float((idx % 4) * 1.5), float((idx // 4) * 1.5), 0.0))
            rpath = f"{parent_path}/Robot"
            prim = stage.DefinePrim(rpath, "Xform")
            prim.GetReferences().AddReference(UR10E_USD.as_posix())
            prim.GetVariantSets().GetVariantSet("Gripper").SetVariantSelection("Robotiq_2F_85")
            robot_paths.append(rpath)

        for _ in range(10):
            app.update()

        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        for _ in range(10):
            app.update()

        # 全 8 台一括の Articulation バッチビューを使用 (GeometricRobotView と対等条件)
        art_batch = Articulation(robot_paths)
        num_dofs = art_batch.num_dofs
        sq = omni.physx.get_physx_scene_query_interface()
        encoded_colliders: list[list[tuple[int, int, str]]] = []
        for rpath in robot_paths:
            cols = []
            for p in Usd.PrimRange(stage.GetPrimAtPath(rpath), Usd.TraverseInstanceProxies()):
                if p.HasAPI(UsdPhysics.CollisionAPI):
                    c_str = str(p.GetPath())
                    id0, id1 = PhysicsSchemaTools.encodeSdfPath(Sdf.Path(c_str))
                    cols.append((id0, id1, c_str))
            encoded_colliders.append(cols)

        q_batch = np.zeros((NUM_ROBOTS, num_dofs), dtype=np.float32)

        def step_once(frame_idx: int, traced: bool) -> None:
            angle = 0.5 * float(np.sin(frame_idx * 0.05))
            q_batch[:, 0] = angle
            q_batch[:, 1] = -0.8 + 0.2 * angle
            q_batch[:, 2] = 1.1 - 0.2 * angle
            if traced:
                carb.profiler.begin(1, "BENCH_set_dof_positions_batch")
            art_batch.set_dof_positions(q_batch)
            if traced:
                carb.profiler.end(1)

            if traced:
                carb.profiler.begin(1, "BENCH_check_collisions_batch")
            hits = 0
            for cols in encoded_colliders:
                for id0, id1, c_str in cols:
                    def rep(h, self_path=c_str):
                        nonlocal hits
                        if str(h.collision) != self_path:
                            hits += 1
                        return True
                    sq.overlap_shape(id0, id1, rep, False)
            if traced:
                carb.profiler.end(1)

        for i in range(WARMUP_FRAMES):
            step_once(i, traced=False)
            app.update()

        api_ms: list[float] = []
        upd_ms: list[float] = []
        frame_ms: list[float] = []
        for i in range(BENCH_FRAMES):
            t0 = time.perf_counter()
            carb.profiler.begin(1, "BENCH_FULL_FRAME")
            step_once(WARMUP_FRAMES + i, traced=True)
            t1 = time.perf_counter()
            carb.profiler.begin(1, "BENCH_APP_UPDATE")
            app.update()
            carb.profiler.end(1)
            carb.profiler.end(1)
            t2 = time.perf_counter()
            api_ms.append((t1 - t0) * 1000.0)
            upd_ms.append((t2 - t1) * 1000.0)
            frame_ms.append((t2 - t0) * 1000.0)

        for _ in range(10):
            app.update()
        time.sleep(0.5)

        arr = np.array(frame_ms, dtype=np.float64)
        OUT_JSON.write_text(
            json.dumps(
                {
                    "mode": "baseline_physx_articulation_8robots",
                    "frames": BENCH_FRAMES,
                    "api_median_ms": round(float(np.median(api_ms)), 3),
                    "app_update_median_ms": round(float(np.median(upd_ms)), 3),
                    "median_frame_ms": round(float(np.median(arr)), 3),
                    "mean_frame_ms": round(float(np.mean(arr)), 3),
                    "mean_fps": round(float(1000.0 / np.mean(arr)), 2),
                },
                indent=2,
            ),
            encoding="utf-8",
        )
        print("SUCCESS baseline_physx_8robots written", flush=True)
    except Exception:
        traceback.print_exc(file=sys.stdout)
        sys.stdout.flush()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
