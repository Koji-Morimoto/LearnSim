"""get_contact_report() が定石 1 で返していた 1 件の中身（初期フレームの古いキャッシュか、新しい衝突か）を特定する。"""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
OUT_JSON = Path(__file__).resolve().parent / "tracy_out" / "jouseki1_stale_buffer_check.json"
os.environ.setdefault("WARP_CACHE_PATH", str(Path(__file__).resolve().parent / "warp_cache"))


def main() -> None:
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    app = create_simulation_app({"headless": True}, extra_extensions=("omni.physx.fabric",))
    try:
        import carb.settings
        import numpy as np
        import omni.timeline
        import omni.usd
        from omni.physx import get_physx_simulation_interface
        from omni.physxfabric import get_physx_fabric_interface
        from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.core.simulation_manager import SimulationManager

        settings = carb.settings.get_settings()
        timeline = omni.timeline.get_timeline_interface()
        ctx = omni.usd.get_context()
        sim_if = get_physx_simulation_interface()
        pf = get_physx_fabric_interface()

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
        for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
            if p.HasAPI(UsdPhysics.RigidBodyAPI) and not p.IsInstanceProxy():
                PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr().Set(0.0)

        obs = UsdGeom.Cube.Define(st, "/World/Obstacle")
        obs.CreateSizeAttr().Set(0.35)
        UsdGeom.Xformable(obs).AddTranslateOp().Set(Gf.Vec3d(0.2292, 0.2907, 0.1982))
        UsdPhysics.CollisionAPI.Apply(obs.GetPrim())
        PhysxSchema.PhysxContactReportAPI.Apply(obs.GetPrim()).CreateThresholdAttr().Set(0.0)
        for _ in range(4):
            app.update()

        settings.set("/app/player/playSimulations", True)
        timeline.play()
        app.update()  # 初期化の 1 ステップ (ホーム姿勢)
        settings.set("/app/player/playSimulations", False)

        def decode_poll():
            hs, ds = sim_if.get_contact_report()
            return [
                {
                    "type": str(h.type).split(".")[-1],
                    "actor0": str(PhysicsSchemaTools.intToSdfPath(h.actor0)),
                    "actor1": str(PhysicsSchemaTools.intToSdfPath(h.actor1)),
                }
                for h in hs
            ]

        before_move_poll = decode_poll()

        art = Articulation("/World/Robot")
        sv = SimulationManager.get_physics_sim_view()
        q = np.zeros((1, art.num_dofs), dtype=np.float32)
        q[0, 1] = -1.5
        q[0, 2] = 2.95
        q[0, 3] = -2.8
        art.set_dof_positions(q)
        sv.update_articulations_kinematic()
        pf.force_update(1.0 / 60.0, 0.0)
        app.update()
        after_crash_poll = decode_poll()

        OUT_JSON.write_text(
            json.dumps({"before_move_at_home": before_move_poll, "after_crash_into_obstacle": after_crash_poll}, indent=2),
            encoding="utf-8",
        )
    finally:
        app.close()


if __name__ == "__main__":
    main()
