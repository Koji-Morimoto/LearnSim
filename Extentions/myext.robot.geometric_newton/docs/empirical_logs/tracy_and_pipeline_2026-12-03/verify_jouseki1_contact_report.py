"""定石 1 (playSimulations=False + update_articulations_kinematic + pf.force_update) で
PhysX の ContactReport / RigidContactView / SceneQuery(overlap_shape) が動くかを実機検証する。
"""

from __future__ import annotations

import json
import os
import sys
import traceback
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
OUT_JSON = Path(__file__).resolve().parent / "tracy_out" / "jouseki1_contact_report.json"
os.environ.setdefault("WARP_CACHE_PATH", str(Path(__file__).resolve().parent / "warp_cache"))


def main() -> None:
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    app = create_simulation_app({"headless": True}, extra_extensions=("omni.physx.fabric",))
    try:
        import carb.settings
        import numpy as np
        import omni.timeline
        import omni.usd
        import usdrt
        from omni.physx import get_physx_scene_query_interface, get_physx_simulation_interface
        from omni.physxfabric import get_physx_fabric_interface
        from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.core.simulation_manager import SimulationManager

        settings = carb.settings.get_settings()
        timeline = omni.timeline.get_timeline_interface()
        ctx = omni.usd.get_context()
        sim_if = get_physx_simulation_interface()
        sq = get_physx_scene_query_interface()
        pf = get_physx_fabric_interface()

        def build_test_stage(obstacle_pos: tuple[float, float, float]) -> Usd.Stage:
            timeline.stop()
            settings.set("/app/player/playSimulations", True)
            app.update()
            ctx.new_stage()
            st = ctx.get_stage()
            UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(st, 1.0)
            UsdGeom.Xform.Define(st, "/World")
            scene_prim = UsdPhysics.Scene.Define(st, "/World/PhysicsScene").GetPrim()
            physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene_prim)
            physx_scene.CreateReportKinematicKinematicPairsAttr().Set(True)
            physx_scene.CreateReportKinematicStaticPairsAttr().Set(True)

            prim = st.DefinePrim("/World/Robot", "Xform")
            prim.GetReferences().AddReference(UR10E_USD.as_posix())
            prim.GetVariantSets().GetVariantSet("Gripper").SetVariantSelection("Robotiq_2F_85")

            # 全リンクの RigidBody に PhysxContactReportAPI(threshold=0.0) を付与する
            for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
                if p.HasAPI(UsdPhysics.RigidBodyAPI) and not p.IsInstanceProxy():
                    cr = PhysxSchema.PhysxContactReportAPI.Apply(p)
                    cr.CreateThresholdAttr().Set(0.0)

            # 移動後の手先位置に重なる障害物 Cube (静的コライダー + ContactReportAPI) を配置
            obs = UsdGeom.Cube.Define(st, "/World/Obstacle")
            obs.CreateSizeAttr().Set(0.35)
            UsdGeom.Xformable(obs).AddTranslateOp().Set(Gf.Vec3d(*obstacle_pos))
            UsdPhysics.CollisionAPI.Apply(obs.GetPrim())
            PhysxSchema.PhysxContactReportAPI.Apply(obs.GetPrim()).CreateThresholdAttr().Set(0.0)

            for _ in range(6):
                app.update()
            return st

        def get_fabric_world_pos(path: str) -> list[float]:
            rt = usdrt.Usd.Stage.Attach(ctx.get_stage_id())
            p = rt.GetPrimAtPath(path)
            if p.HasAttribute("omni:fabric:worldMatrix"):
                m = p.GetAttribute("omni:fabric:worldMatrix").Get()
                return [round(float(m[3][0]), 4), round(float(m[3][1]), 4), round(float(m[3][2]), 4)]
            return [0.0, 0.0, 0.0]

        def query_overlaps(st: Usd.Stage) -> dict[str, int]:
            obs_hits = 0
            self_hits = 0
            for p in Usd.PrimRange(st.GetPrimAtPath("/World/Robot"), Usd.TraverseInstanceProxies()):
                if p.HasAPI(UsdPhysics.CollisionAPI):
                    c_path = str(p.GetPath())
                    id0, id1 = PhysicsSchemaTools.encodeSdfPath(p.GetPath())

                    def rep(h, self_c=c_path):
                        nonlocal obs_hits, self_hits
                        hit_str = str(h.collision)
                        if hit_str == "/World/Obstacle":
                            obs_hits += 1
                        elif hit_str != self_c and hit_str.startswith("/World/Robot/"):
                            self_hits += 1
                        return True

                    sq.overlap_shape(id0, id1, rep, False)
            return {"vs_obstacle": obs_hits, "self_raw_collider_overlaps": self_hits}

        # 予備計測: 目標姿勢 q_target での wrist_3_link の位置を測る
        st_probe = build_test_stage((5.0, 5.0, 5.0))
        settings.set("/app/player/playSimulations", False)
        SimulationManager.initialize_physics()
        art_probe = Articulation("/World/Robot")
        q_target = np.zeros((1, art_probe.num_dofs), dtype=np.float32)
        q_target[0, 1] = -1.5
        q_target[0, 2] = 2.95
        q_target[0, 3] = -2.8
        art_probe.set_dof_positions(q_target)
        SimulationManager.get_physics_sim_view().update_articulations_kinematic()
        pf.force_update(1.0 / 60.0, 0.0)
        app.update()
        target_wrist_pos = tuple(get_fabric_world_pos("/World/Robot/wrist_3_link"))
        del art_probe, st_probe

        results: dict[str, object] = {"target_wrist_pos": target_wrist_pos}

        # =====================================================================
        # Regime 0 (対照実験): 標準 Play ON (playSimulations = True)
        # =====================================================================
        st0 = build_test_stage(target_wrist_pos)
        events_r0: list[dict[str, object]] = []

        def on_contact_r0(headers, data):
            for h in headers:
                p0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
                p1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
                seps = [round(float(data[h.contact_data_offset + i].separation), 5) for i in range(h.num_contact_data)]
                events_r0.append(
                    {"type": str(h.type).split(".")[-1], "actor0": p0, "actor1": p1, "min_sep": min(seps) if seps else None}
                )

        sub0 = sim_if.subscribe_contact_report_events(on_contact_r0)
        settings.set("/app/player/playSimulations", True)
        timeline.play()
        app.update()
        art0 = Articulation("/World/Robot")
        sv0 = SimulationManager.get_physics_sim_view()
        cv0 = sv0.create_rigid_contact_view("/World/Robot/wrist_3_link", ["/World/Obstacle"])
        events_r0.clear()

        q0 = np.zeros((1, art0.num_dofs), dtype=np.float32)
        q0[0, 1] = -1.5
        q0[0, 2] = 2.95
        q0[0, 3] = -2.8
        art0.set_dof_positions(q0)
        polled_reports_r0 = 0
        max_contact_force_r0 = 0.0
        for _ in range(5):
            app.update()
            headers_poll, _ = sim_if.get_contact_report()
            polled_reports_r0 += len(headers_poll)
            f_mat = np.asarray(cv0.get_net_contact_forces(1.0 / 60.0))
            max_contact_force_r0 = max(max_contact_force_r0, float(np.max(np.abs(f_mat))))
        overlap_r0 = query_overlaps(st0)
        sub0 = None

        results["0_control_standard_play_simulations_true"] = {
            "wrist_pos_after": get_fabric_world_pos("/World/Robot/wrist_3_link"),
            "subscribed_event_headers": len(events_r0),
            "sample_events": events_r0[:5],
            "get_contact_report_headers_sum": polled_reports_r0,
            "rigid_contact_view_max_net_force_N": round(max_contact_force_r0, 4),
            "scene_query_overlap_shape": overlap_r0,
        }
        del art0, sv0, cv0, st0

        # =====================================================================
        # Regime 1 (定石 1 - Play ON 型):
        # Play ON -> 1 フレーム初期化 -> playSimulations = False
        # -> set_dof_positions + update_articulations_kinematic + pf.force_update
        # =====================================================================
        st1 = build_test_stage(target_wrist_pos)
        events_r1: list[dict[str, object]] = []

        def on_contact_r1(headers, data):
            for h in headers:
                p0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
                p1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
                events_r1.append({"type": str(h.type).split(".")[-1], "actor0": p0, "actor1": p1})

        sub1 = sim_if.subscribe_contact_report_events(on_contact_r1)
        settings.set("/app/player/playSimulations", True)
        timeline.play()
        app.update()  # Tensor View 初期化の 1 フレーム (ホーム姿勢なので障害物とは非接触)
        settings.set("/app/player/playSimulations", False)

        art1 = Articulation("/World/Robot")
        sv1 = SimulationManager.get_physics_sim_view()
        cv1 = sv1.create_rigid_contact_view("/World/Robot/wrist_3_link", ["/World/Obstacle"])
        events_r1.clear()

        q1 = np.zeros((1, art1.num_dofs), dtype=np.float32)
        q1[0, 1] = -1.5
        q1[0, 2] = 2.95
        q1[0, 3] = -2.8
        art1.set_dof_positions(q1)
        sv1.update_articulations_kinematic()
        pf.force_update(1.0 / 60.0, 0.0)

        polled_reports_r1 = 0
        max_contact_force_r1 = 0.0
        for _ in range(10):
            app.update()
            headers_poll, _ = sim_if.get_contact_report()
            polled_reports_r1 += len(headers_poll)
            f_mat = np.asarray(cv1.get_net_contact_forces(1.0 / 60.0))
            max_contact_force_r1 = max(max_contact_force_r1, float(np.max(np.abs(f_mat))))
        overlap_r1 = query_overlaps(st1)
        sub1 = None

        results["1_jouseki1_play_on_playSimulations_false"] = {
            "wrist_pos_after": get_fabric_world_pos("/World/Robot/wrist_3_link"),
            "subscribed_event_headers": len(events_r1),
            "get_contact_report_headers_sum": polled_reports_r1,
            "rigid_contact_view_max_net_force_N": round(max_contact_force_r1, 4),
            "scene_query_overlap_shape": overlap_r1,
        }
        del art1, sv1, cv1, st1

        # =====================================================================
        # Regime 2 (定石 1 - Play OFF 直接初期化型):
        # Play OFF のまま playSimulations = False + SimulationManager.initialize_physics()
        # =====================================================================
        st2 = build_test_stage(target_wrist_pos)
        events_r2: list[dict[str, object]] = []

        def on_contact_r2(headers, data):
            for h in headers:
                p0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
                p1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
                events_r2.append({"type": str(h.type).split(".")[-1], "actor0": p0, "actor1": p1})

        sub2 = sim_if.subscribe_contact_report_events(on_contact_r2)
        settings.set("/app/player/playSimulations", False)
        SimulationManager.initialize_physics()
        art2 = Articulation("/World/Robot")
        sv2 = SimulationManager.get_physics_sim_view()
        cv2 = sv2.create_rigid_contact_view("/World/Robot/wrist_3_link", ["/World/Obstacle"])
        events_r2.clear()

        q2 = np.zeros((1, art2.num_dofs), dtype=np.float32)
        q2[0, 1] = -1.5
        q2[0, 2] = 2.95
        q2[0, 3] = -2.8
        art2.set_dof_positions(q2)
        sv2.update_articulations_kinematic()
        pf.force_update(1.0 / 60.0, 0.0)

        polled_reports_r2 = 0
        max_contact_force_r2 = 0.0
        for _ in range(10):
            app.update()
            headers_poll, _ = sim_if.get_contact_report()
            polled_reports_r2 += len(headers_poll)
            f_mat = np.asarray(cv2.get_net_contact_forces(1.0 / 60.0))
            max_contact_force_r2 = max(max_contact_force_r2, float(np.max(np.abs(f_mat))))
        overlap_r2 = query_overlaps(st2)
        sub2 = None

        results["2_jouseki1_play_off_initialize_physics"] = {
            "wrist_pos_after": get_fabric_world_pos("/World/Robot/wrist_3_link"),
            "subscribed_event_headers": len(events_r2),
            "get_contact_report_headers_sum": polled_reports_r2,
            "rigid_contact_view_max_net_force_N": round(max_contact_force_r2, 4),
            "scene_query_overlap_shape": overlap_r2,
        }

        OUT_JSON.write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
        print("SUCCESS wrote", OUT_JSON, flush=True)
    except Exception as exc:
        err_text = f"{type(exc).__name__}: {exc}\n{traceback.format_exc()}"
        OUT_JSON.write_text(json.dumps({"error": err_text}, indent=2, ensure_ascii=False), encoding="utf-8")
        print("FAILED:", err_text, flush=True)
    finally:
        app.close()


if __name__ == "__main__":
    main()
