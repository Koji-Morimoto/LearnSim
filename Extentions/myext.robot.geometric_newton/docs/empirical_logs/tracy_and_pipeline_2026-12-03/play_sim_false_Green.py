"""定石 1 (playSimulations=False) の成功検証スクリプト (Green)。

1. `play()` の前に必ず `/app/player/playSimulations = True` に戻す（2回目以降の再実行でも初期化をスキップさせないため）。
2. `timeline.play()` のあとに 1 フレーム進めて (`app.update()` / GUI なら `await kit_app.next_update_async()`) 物理テンソルビューを初期化させる。
3. 初期化完了後に `/app/player/playSimulations = False` に切り替え、`set_dof_positions()` のあとに `update_articulations_kinematic()` と `pf.force_update()` を呼ぶ。
`play_sim_false_Red.py` と WinMerge で比較できる最小差分構成にしている。
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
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
        import usdrt
        from omni.physxfabric import get_physx_fabric_interface
        from pxr import UsdGeom, UsdPhysics
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.core.simulation_manager import SimulationManager

        settings = carb.settings.get_settings()
        timeline = omni.timeline.get_timeline_interface()
        ctx = omni.usd.get_context()
        ctx.new_stage()
        stage = ctx.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.Xform.Define(stage, "/World")
        UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        prim = stage.DefinePrim("/World/Robot", "Xform")
        prim.GetReferences().AddReference(UR10E_USD.as_posix())
        prim.GetVariantSets().GetVariantSet("Gripper").SetVariantSelection("Robotiq_2F_85")
        for _ in range(4):
            app.update()

        # --- [Green] playSimulations=True を保証してから play() し、1フレーム進めて Tensor View を初期化後に False にする ---
        settings.set("/app/player/playSimulations", True)
        timeline.play()
        app.update()
        settings.set("/app/player/playSimulations", False)

        art = Articulation("/World/Robot")
        sim_view = SimulationManager.get_physics_sim_view()
        pf = get_physx_fabric_interface()

        q = np.zeros((1, art.num_dofs), dtype=np.float32)
        q[0, 1] = -1.2
        q[0, 2] = 1.4
        art.set_dof_positions(q)
        sim_view.update_articulations_kinematic()
        pf.force_update(1.0 / 60.0, 0.0)
        app.update()

        rt = usdrt.Usd.Stage.Attach(ctx.get_stage_id())
        m = rt.GetPrimAtPath("/World/Robot/wrist_3_link").GetAttribute("omni:fabric:worldMatrix").Get()
        print("SUCCESS wrist_pos:", [round(float(m[3][0]), 4), round(float(m[3][1]), 4), round(float(m[3][2]), 4)], flush=True)
    except Exception as exc:
        print(f"ERROR ({type(exc).__name__}): {exc}", flush=True)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
