"""実測 Part 3:
1. app.update() の内訳解剖と削減実験（なぜ 4.6〜8.2 ms かかるのか？どこまで削れるか？）
   - RealTimePathTracing (既定) vs RaytracedLighting vs MinimalRendering (No Rendering)
   - viewport.updates_enabled = True (既定) vs False (disable_viewport_updates=True 相当)
   - 自作ビューポート拡張 (axissnap / coi_marker) の有無
   - 空シーン および UR10e 64 台毎フレーム移動時の両方で測定
2. UR10e 64 台での Isaac Sim デフォルト基準からの単独要因分離 (2x2: write_target x collision_mode + CPU/GPU PhysX)
3. 干渉立体の種類別 (基本プリミティブ vs 単一凸包 convex_meshes=True vs 元の三角形メッシュ convex_meshes=False) の比較
"""

from __future__ import annotations

import json
import os
import sys
import time
import traceback
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
OUT_JSON = Path(__file__).with_suffix(".json")


def _stats(samples_ms: list[float]) -> dict[str, float]:
    import numpy as np

    arr = np.asarray(samples_ms, dtype=np.float64)
    return {
        "median": round(float(np.median(arr)), 4),
        "mean": round(float(arr.mean()), 4),
        "p95": round(float(np.percentile(arr, 95)), 4),
        "min": round(float(arr.min()), 4),
        "max": round(float(arr.max()), 4),
    }


def main() -> None:
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    app = create_simulation_app(
        {"headless": True},
        extra_extensions=("myext.robot.geometric_newton",),
    )

    try:
        import carb.settings
        import numpy as np
        import omni.kit.app
        import omni.timeline
        import omni.usd
        from isaacsim.core.experimental.prims import Articulation
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics
        from myext.robot.geometric_newton import (
            GeometricLayerOptions,
            GeometricRobot,
            GeometricRobotView,
            GeometricScene,
        )

        ctx = omni.usd.get_context()
        timeline = omni.timeline.get_timeline_interface()
        settings = carb.settings.get_settings()
        vp = get_active_viewport()

        # 現在の主要設定を確認
        init_info = {
            "renderer_default": settings.get("/rtx/rendermode"),
            "rate_limit_enabled": settings.get("/app/runLoops/main/rateLimitEnabled"),
            "rate_limit_freq": settings.get("/app/runLoops/main/rateLimitFrequency"),
            "present_rate_limit": settings.get("/app/runLoops/present/rateLimitEnabled"),
            "viewport_updates_enabled": bool(vp.updates_enabled) if vp else None,
            "resolution": [settings.get("/app/renderer/resolution/width"), settings.get("/app/renderer/resolution/height")],
        }
        print(f"[InitInfo] {json.dumps(init_info, ensure_ascii=False)}", flush=True)

        def build_ur10e_grid(n: int, *, gpu_physx: bool = False) -> tuple[object, list[str]]:
            if not timeline.is_stopped():
                timeline.stop()
                for _ in range(3):
                    app.update()
            ctx.new_stage()
            stage = ctx.get_stage()
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(stage, 1.0)
            UsdGeom.Xform.Define(stage, "/World")

            scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
            scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
            scene.CreateGravityMagnitudeAttr(9.81)
            ps = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
            ps.CreateEnableGPUDynamicsAttr(bool(gpu_physx))
            ps.CreateBroadphaseTypeAttr("GPU" if gpu_physx else "MBP")

            cols = max(1, int(np.ceil(np.sqrt(n))))
            paths: list[str] = []
            for i in range(n):
                p = f"/World/UR_{i:03d}"
                prim = stage.DefinePrim(p, "Xform")
                prim.GetReferences().AddReference(UR10E_USD.as_posix())
                r_idx, c_idx = divmod(i, cols)
                xf = UsdGeom.Xformable(prim)
                xf.ClearXformOpOrder()
                xf.AddTranslateOp().Set(Gf.Vec3d(c_idx * 2.5, r_idx * 2.5, 0.0))
                paths.append(p)

            for _ in range(4):
                app.update()
            return stage, paths

        results: dict = {
            "init_info": init_info,
            "part1_app_update_dissection": [],
            "part2_n64_isolated_2x2": [],
            "part3_collider_shape_types": [],
        }

        # ======================================================================
        # 1. app.update() の正体解剖（空シーン & UR10e 64 台駆動中）
        # ======================================================================
        print("\n=== 1. Dissecting app.update() ===", flush=True)

        def measure_render_modes(scene_label: str, step_fn) -> None:
            configs = [
                ("U0_default_rtpt_vp_on", "既定: RealTimePathTracing (1280x720) + Viewport更新ON", "RealTimePathTracing", 0, True),
                ("U1_rtx_lighting_vp_on", "RaytracedLighting (1280x720) + Viewport更新ON", "RaytracedLighting", 0, True),
                ("U2_minimal_norender_vp_on", "MinimalRendering (mode=4: No Rendering) + Viewport更新ON", "MinimalRendering", 4, True),
                ("U3_viewport_updates_off", "viewport.updates_enabled = False (disable_viewport_updates=True)", "RealTimePathTracing", 0, False),
            ]
            for cid, desc, rmode, min_mode, vp_on in configs:
                if vp is not None:
                    vp.updates_enabled = vp_on
                settings.set("/rtx/rendermode", rmode)
                if rmode == "MinimalRendering":
                    settings.set("/rtx/minimal/mode", min_mode)
                for _ in range(25):
                    step_fn(0)
                    app.update()
                s_step, s_upd, s_tot = [], [], []
                for f in range(100):
                    t0 = time.perf_counter()
                    step_fn(f)
                    t1 = time.perf_counter()
                    app.update()
                    t2 = time.perf_counter()
                    s_step.append((t1 - t0) * 1000.0)
                    s_upd.append((t2 - t1) * 1000.0)
                    s_tot.append((t2 - t0) * 1000.0)
                rec = {
                    "scene": scene_label,
                    "id": cid,
                    "desc": desc,
                    "step_ms": _stats(s_step),
                    "upd_ms": _stats(s_upd),
                    "total_ms": _stats(s_tot),
                }
                results["part1_app_update_dissection"].append(rec)
                print(
                    f"[AppUpdate:{scene_label}] {cid}: step={rec['step_ms']['median']:.3f} + "
                    f"upd={rec['upd_ms']['median']:.3f} = {rec['total_ms']['median']:.3f} ms/f",
                    flush=True,
                )
            # 元に戻す
            if vp is not None:
                vp.updates_enabled = True
            settings.set("/rtx/rendermode", "RealTimePathTracing")
            for _ in range(5):
                app.update()

        # (1a) 空シーン Stop
        ctx.new_stage()
        for _ in range(5):
            app.update()
        measure_render_modes("empty_stop", lambda f: None)

        # (1b) UR10e 64 台 View (safe, fabric + none, Play=ON) 毎フレーム移動
        stage, paths = build_ur10e_grid(64)
        view64 = GeometricRobotView.from_articulations(
            stage,
            paths,
            write_target="fabric",
            execution_mode="safe",
            layer_options=GeometricLayerOptions(collision_mode="none"),
        )
        timeline.play()
        for _ in range(5):
            app.update()
        q64 = np.tile(np.array([0.0, -1.2, 0.8, -1.2, 0.0, 0.0], dtype=float), (64, 1))

        def _move64(f: int) -> None:
            q64[:, 0] = 0.4 * np.sin(f * 0.05)
            view64.set_dof_positions(q64)

        measure_render_modes("ur10e_64_moving_play", _move64)
        timeline.stop()
        view64.close()

        # ======================================================================
        # 2. UR10e 64 台での単独要因分離 (Isaac Sim デフォルト CPU/GPU PhysX + 2x2 分離)
        #    ※ 純粋に物理・USD・Fabric の差を見るため、Viewport 描画 ON と OFF の両方で測る！
        # ======================================================================
        print("\n=== 2. Isolated Factor Breakdown on UR10e x 64 (Play=ON) ===", flush=True)

        for vp_on, vp_tag in [(True, "vp_on"), (False, "vp_off")]:
            if vp is not None:
                vp.updates_enabled = vp_on

            # 2-0a: Isaac Sim デフォルト (CPU PhysX Articulation)
            # 2-0b: Isaac Sim GPU PhysX Articulation (enableGPUDynamics=True)
            for p_id, gpu_flag in [("physx_cpu_default", False), ("physx_gpu_dynamics", True)]:
                stage, paths = build_ur10e_grid(64, gpu_physx=gpu_flag)
                timeline.play()
                for _ in range(8):
                    app.update()
                art = Articulation([f"{p}/root_joint" for p in paths])
                q_art = np.tile(np.array([0.0, -1.2, 0.8, -1.2, 0.0, 0.0], dtype=np.float32), (64, 1))
                for wf in range(25):
                    q_art[:, 0] = 0.4 * np.sin(wf * 0.05)
                    art.set_dof_position_targets(q_art)
                    app.update()
                s_set, s_upd, s_tot = [], [], []
                for f in range(80):
                    q_art[:, 0] = 0.4 * np.sin(f * 0.05)
                    t0 = time.perf_counter()
                    art.set_dof_position_targets(q_art)
                    t1 = time.perf_counter()
                    app.update()
                    t2 = time.perf_counter()
                    s_set.append((t1 - t0) * 1000.0)
                    s_upd.append((t2 - t1) * 1000.0)
                    s_tot.append((t2 - t0) * 1000.0)
                timeline.stop()
                rec = {
                    "vp": vp_tag,
                    "id": p_id,
                    "write_target": None,
                    "collision_mode": None,
                    "set_ms": _stats(s_set),
                    "upd_ms": _stats(s_upd),
                    "total_ms": _stats(s_tot),
                }
                results["part2_n64_isolated_2x2"].append(rec)
                print(
                    f"[2x2:{vp_tag}] {p_id}: set={rec['set_ms']['median']:.3f} + "
                    f"upd={rec['upd_ms']['median']:.3f} = {rec['total_ms']['median']:.3f} ms/f",
                    flush=True,
                )

            # 2-1..4: GeometricRobotView 64 台で write_target (usd / fabric) × collision_mode (static / none) を単独分離
            for w_target in ("usd", "fabric"):
                for c_mode in ("static", "none"):
                    stage, paths = build_ur10e_grid(64, gpu_physx=False)
                    view = GeometricRobotView.from_articulations(
                        stage,
                        paths,
                        write_target=w_target,
                        execution_mode="safe",
                        layer_options=GeometricLayerOptions(collision_mode=c_mode),
                    )
                    timeline.play()
                    for _ in range(6):
                        app.update()
                    for wf in range(25):
                        q64[:, 0] = 0.4 * np.sin(wf * 0.05)
                        view.set_dof_positions(q64)
                        app.update()
                    s_set, s_upd, s_tot = [], [], []
                    for f in range(80):
                        q64[:, 0] = 0.4 * np.sin(f * 0.05)
                        t0 = time.perf_counter()
                        view.set_dof_positions(q64)
                        t1 = time.perf_counter()
                        app.update()
                        t2 = time.perf_counter()
                        s_set.append((t1 - t0) * 1000.0)
                        s_upd.append((t2 - t1) * 1000.0)
                        s_tot.append((t2 - t0) * 1000.0)
                    timeline.stop()
                    view.close()
                    cid = f"view_safe_{w_target}_{c_mode}"
                    rec = {
                        "vp": vp_tag,
                        "id": cid,
                        "write_target": w_target,
                        "collision_mode": c_mode,
                        "set_ms": _stats(s_set),
                        "upd_ms": _stats(s_upd),
                        "total_ms": _stats(s_tot),
                    }
                    results["part2_n64_isolated_2x2"].append(rec)
                    print(
                        f"[2x2:{vp_tag}] {cid}: set={rec['set_ms']['median']:.3f} + "
                        f"upd={rec['upd_ms']['median']:.3f} = {rec['total_ms']['median']:.3f} ms/f",
                        flush=True,
                    )

        if vp is not None:
            vp.updates_enabled = True

        # ======================================================================
        # 3. 干渉立体の種類別比較 (基本プリミティブ Capsule vs 単一凸包 vs 元の三角形メッシュ)
        #    対象: UR10e 1 台 & 16 台 (同じ 6 DOF 運動学構造でコライダー表現だけ変える)
        # ======================================================================
        print("\n=== 3. Collider Shape Types Comparison (Capsule Primitive vs Convex Hull vs TriMesh) ===", flush=True)

        def replace_colliders_with_capsules(stage, robot_paths: list[str]) -> None:
            """UR10e の各リンクにある Mesh コライダーを無効化し、同リンクに Capsule プリミティブコライダー 1 個を付与する。"""
            for rp in robot_paths:
                root = stage.GetPrimAtPath(rp)
                for prim in Usd.PrimRange(root):
                    if prim.IsInstance():
                        prim.SetInstanceable(False)
                for prim in Usd.PrimRange(root):
                    if prim.HasAPI(UsdPhysics.CollisionAPI):
                        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False).Set(False)
                # 主要 7 リンクに Capsule コライダーを 1 個ずつ配置
                for lname, rad, hgt in [
                    ("base_link", 0.09, 0.12),
                    ("shoulder_link", 0.085, 0.14),
                    ("upper_arm_link", 0.075, 0.55),
                    ("forearm_link", 0.065, 0.50),
                    ("wrist_1_link", 0.055, 0.10),
                    ("wrist_2_link", 0.055, 0.10),
                    ("wrist_3_link", 0.050, 0.08),
                ]:
                    lp = stage.GetPrimAtPath(f"{rp}/{lname}")
                    if lp.IsValid():
                        cap = UsdGeom.Capsule.Define(stage, f"{rp}/{lname}/prim_capsule_col")
                        cap.CreateRadiusAttr(rad)
                        cap.CreateHeightAttr(hgt)
                        UsdPhysics.CollisionAPI.Apply(cap.GetPrim())

        from pxr import Usd

        for n_rob in [1, 16]:
            for shape_id, shape_desc, use_caps, convex in [
                ("primitive_capsule", "基本プリミティブ（カプセル 7 個/台）", True, True),
                ("mesh_convex_hull", "メッシュの単一凸包（convex_meshes=True・既定）", False, True),
                ("mesh_raw_triangles", "元の三角形メッシュ（convex_meshes=False）", False, False),
            ]:
                stage, paths = build_ur10e_grid(n_rob)
                if use_caps:
                    replace_colliders_with_capsules(stage, paths)
                    for _ in range(3):
                        app.update()

                if n_rob == 1:
                    sc = GeometricScene(stage, convex_meshes=convex)
                    rob = GeometricRobot.from_articulation(
                        stage,
                        paths[0],
                        scene=sc,
                        layer_options=GeometricLayerOptions(collision_mode="none"),
                        write_target="fabric",
                    )
                    rob.ignore_touching_pairs()
                    q1 = np.array([0.0, -1.2, 0.8, -1.2, 0.0, 0.0], dtype=float)
                    for wf in range(25):
                        q1[0] = 0.4 * np.sin(wf * 0.05)
                        rob.set_dof_positions(q1)
                        rob.check_collisions("within")
                    s_col = []
                    for f in range(120):
                        q1[0] = 0.4 * np.sin(f * 0.05)
                        rob.set_dof_positions(q1)
                        t0 = time.perf_counter()
                        rob.check_collisions("within")
                        s_col.append((time.perf_counter() - t0) * 1000.0)
                    rob.close()
                    sc.close()
                else:
                    view = GeometricRobotView.from_articulations(
                        stage,
                        paths,
                        convex_meshes=convex,
                        execution_mode="safe",
                        layer_options=GeometricLayerOptions(collision_mode="none"),
                        write_target="fabric",
                    )
                    for r in view.robots:
                        r.ignore_touching_pairs()
                    qm = np.tile(np.array([0.0, -1.2, 0.8, -1.2, 0.0, 0.0], dtype=float), (n_rob, 1))
                    for wf in range(25):
                        qm[:, 0] = 0.4 * np.sin(wf * 0.05)
                        view.set_dof_positions(qm)
                        view.check_collisions_batch("within")
                    s_col = []
                    for f in range(120):
                        qm[:, 0] = 0.4 * np.sin(f * 0.05)
                        view.set_dof_positions(qm)
                        t0 = time.perf_counter()
                        view.check_collisions_batch("within")
                        s_col.append((time.perf_counter() - t0) * 1000.0)
                    view.close()

                rec = {
                    "n": n_rob,
                    "shape_id": shape_id,
                    "desc": shape_desc,
                    "check_collisions_ms": _stats(s_col),
                }
                results["part3_collider_shape_types"].append(rec)
                print(
                    f"[ColliderShape:N={n_rob:2d}] {shape_id}: col={rec['check_collisions_ms']['median']:.3f} ms",
                    flush=True,
                )

        OUT_JSON.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n[DONE] Saved to {OUT_JSON}", flush=True)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
