"""定石 1 (playSimulations=False) の失敗再現スクリプト (Red)。

GUI の Script Editor で同期実行した場合や、前回の playSimulations=False が残ったまま実行した場合と同じく、
`timeline.play()` のフレーム初期化完了前に `playSimulations=False` と `set_dof_positions()` を呼ぶため、
`AssertionError: Instance's physics tensor entity is not valid` が発生する。
`play_sim_false_Green.py` と WinMerge で比較できる最小差分構成にしている。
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

        # --- [Red] フレームを進めずに play() 直後に playSimulations=False と set_dof_positions() を呼ぶ ---
        timeline.play()
        settings.set("/app/player/playSimulations", False)

        art = Articulation("/World/Robot")
        pf = get_physx_fabric_interface()

        q = np.zeros((1, art.num_dofs), dtype=np.float32)
        q[0, 1] = -1.2
        q[0, 2] = 1.4
        art.set_dof_positions(q)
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
