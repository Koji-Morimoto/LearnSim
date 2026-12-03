"""定石 1 (playSimulations=False + set_dof_positions + update_articulations_kinematic) で
Mimic Joint (Robotiq 2F-85 の従動 5 軸) が解決されるか・されないかを実機検証する。
アーム 6 軸はすべて 0 に固定し、主軸 finger_joint だけに 0.5 rad を入れて従動軸とリンク座標を比較する。
"""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
OUT_JSON = Path(__file__).resolve().parent / "tracy_out" / "jouseki1_mimic_check.json"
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
        from omni.physxfabric import get_physx_fabric_interface
        from pxr import Usd, UsdGeom, UsdPhysics
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.core.simulation_manager import SimulationManager

        settings = carb.settings.get_settings()
        timeline = omni.timeline.get_timeline_interface()
        ctx = omni.usd.get_context()
        pf = get_physx_fabric_interface()

        def build_stage() -> Usd.Stage:
            timeline.stop()
            settings.set("/app/player/playSimulations", True)
            app.update()
            ctx.new_stage()
            st = ctx.get_stage()
            UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(st, 1.0)
            UsdGeom.Xform.Define(st, "/World")
            UsdPhysics.Scene.Define(st, "/World/PhysicsScene")
            prim = st.DefinePrim("/World/Robot", "Xform")
            prim.GetReferences().AddReference(UR10E_USD.as_posix())
            prim.GetVariantSets().GetVariantSet("Gripper").SetVariantSelection("Robotiq_2F_85")
            for _ in range(4):
                app.update()
            return st

        def fabric_pos(path: str) -> np.ndarray:
            rt = usdrt.Usd.Stage.Attach(ctx.get_stage_id())
            m = rt.GetPrimAtPath(path).GetAttribute("omni:fabric:worldMatrix").Get()
            return np.array([float(m[3][0]), float(m[3][1]), float(m[3][2])], dtype=np.float64)

        gripper_links = {
            "lead_left_outer_knuckle": "/World/Robot/Robotiq_2F_85/left_outer_knuckle",
            "follower_right_outer_knuckle": "/World/Robot/Robotiq_2F_85/right_outer_knuckle",
            "follower_left_inner_finger": "/World/Robot/Robotiq_2F_85/left_inner_finger",
            "follower_right_inner_finger": "/World/Robot/Robotiq_2F_85/right_inner_finger",
            "follower_left_inner_knuckle": "/World/Robot/Robotiq_2F_85/left_inner_knuckle",
            "follower_right_inner_knuckle": "/World/Robot/Robotiq_2F_85/right_inner_knuckle",
        }

        # =====================================================================
        # 1. 定石 1 (Play ON -> 1F -> playSimulations=False + set_dof_positions + update_articulations_kinematic)
        # アームは完全固定 (0.0)、主軸 finger_joint のみ 0.5 rad を書き込み、従動軸は 0.0 のまま渡す
        # =====================================================================
        build_stage()
        settings.set("/app/player/playSimulations", True)
        timeline.play()
        app.update()
        settings.set("/app/player/playSimulations", False)

        art1 = Articulation("/World/Robot")
        sv1 = SimulationManager.get_physics_sim_view()
        dof_names = list(art1.dof_names)
        finger_idx = dof_names.index("finger_joint")

        pos_before_1 = {k: fabric_pos(v) for k, v in gripper_links.items()}

        q1 = np.zeros((1, art1.num_dofs), dtype=np.float32)
        q1[0, finger_idx] = 0.5
        art1.set_dof_positions(q1)
        sv1.update_articulations_kinematic()
        pf.force_update(1.0 / 60.0, 0.0)
        for _ in range(5):
            app.update()

        q1_after = np.asarray(art1.get_dof_positions())[0]
        dofs_jouseki1 = {name: round(float(q1_after[i]), 5) for i, name in enumerate(dof_names) if i >= 6}
        moved_mm_jouseki1 = {
            k: round(float(np.linalg.norm(fabric_pos(v) - pos_before_1[k]) * 1000.0), 4)
            for k, v in gripper_links.items()
        }
        del art1, sv1

        # =====================================================================
        # 2. 対照実験: 標準 Play ON (playSimulations=True, Drive target で finger_joint=0.5 にして物理ステップ実行)
        # =====================================================================
        st2 = build_stage()
        # 無重力にしてアームが垂れ下がらないようにした上で Play ON で物理ソルバーを回す
        UsdPhysics.Scene(st2.GetPrimAtPath("/World/PhysicsScene")).CreateGravityMagnitudeAttr().Set(0.0)
        settings.set("/app/player/playSimulations", True)
        timeline.play()
        app.update()

        art2 = Articulation("/World/Robot")
        pos_before_2 = {k: fabric_pos(v) for k, v in gripper_links.items()}

        q2_target = np.zeros((1, art2.num_dofs), dtype=np.float32)
        q2_target[0, finger_idx] = 0.5
        art2.set_dof_position_targets(q2_target)
        # ソルバーを 60 ステップ回して収束させる
        for _ in range(60):
            app.update()

        q2_after = np.asarray(art2.get_dof_positions())[0]
        dofs_standard_physx = {name: round(float(q2_after[i]), 5) for i, name in enumerate(dof_names) if i >= 6}
        moved_mm_standard_physx = {
            k: round(float(np.linalg.norm(fabric_pos(v) - pos_before_2[k]) * 1000.0), 4)
            for k, v in gripper_links.items()
        }

        # さらに標準 Play ON で set_dof_positions だけ直接叩いて 1 ステップ進めた場合も確認
        q2_snap = np.zeros((1, art2.num_dofs), dtype=np.float32)
        q2_snap[0, finger_idx] = 0.5
        art2.set_dof_positions(q2_snap)
        app.update()
        q2_snap_after_1step = np.asarray(art2.get_dof_positions())[0]
        dofs_snap_plus_1_sim_step = {
            name: round(float(q2_snap_after_1step[i]), 5) for i, name in enumerate(dof_names) if i >= 6
        }

        out = {
            "1_jouseki1_playSimulations_false": {
                "gripper_dofs_rad": dofs_jouseki1,
                "gripper_link_displacement_mm": moved_mm_jouseki1,
            },
            "2_control_standard_playSimulations_true_drive": {
                "gripper_dofs_rad": dofs_standard_physx,
                "gripper_link_displacement_mm": moved_mm_standard_physx,
            },
            "3_snap_set_dof_positions_plus_1_physx_step": {
                "gripper_dofs_rad": dofs_snap_plus_1_sim_step,
            },
        }
        OUT_JSON.write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
        print("SUCCESS wrote", OUT_JSON, flush=True)
    finally:
        app.close()


if __name__ == "__main__":
    main()
