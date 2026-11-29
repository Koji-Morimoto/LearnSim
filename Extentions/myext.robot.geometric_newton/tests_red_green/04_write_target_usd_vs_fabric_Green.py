"""Red/Green 実測検証 04 (GREEN): 毎フレーム write_target='fabric' で更新した場合の負荷と USD 書込回数を実測。

WinMerge で `04_write_target_usd_vs_fabric_Red.py` と比較すると、差分は `WRITE_TARGET` のみです。

実行方法:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\tests_red_green\\04_write_target_usd_vs_fabric_Green.py --headless
"""

from __future__ import annotations

import os
import sys
import time
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"

# === WinMerge 差分ポイント (Red="usd" / Green="fabric") ===
WRITE_TARGET = "fabric"
# ==========================================================


def main() -> None:
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    app = create_simulation_app(
        {"headless": True},
        extra_extensions=("myext.robot.geometric_newton",),
    )
    try:
        import numpy as np
        import omni.usd
        from pxr import UsdGeom
        from myext.robot.geometric_newton import GeometricRobot

        ctx = omni.usd.get_context()
        ctx.new_stage()
        stage = ctx.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.Xform.Define(stage, "/World")
        prim = stage.DefinePrim("/World/Robot", "Xform")
        prim.GetReferences().AddReference(UR10E_USD.as_posix())
        prim.GetVariantSets().GetVariantSet("Gripper").SetVariantSelection("Robotiq_2F_85")
        for _ in range(4):
            app.update()

        robot = GeometricRobot.from_articulation(stage, "/World/Robot", write_target=WRITE_TARGET, angle_unit="deg")
        for _ in range(4):
            app.update()

        usd_writes = 0
        orig_usd_write = robot._usd_writer.write

        def _counted_usd_write(*a, **kw):
            nonlocal usd_writes
            usd_writes += 1
            return orig_usd_write(*a, **kw)

        robot._usd_writer.write = _counted_usd_write  # type: ignore[method-assign]

        # ウォームアップ（定常状態へ収束させるため 3.0 秒以上かつ 120 フレーム以上）
        q = np.zeros(robot.num_dofs)
        tw0 = time.perf_counter()
        wf = 0
        while wf < 120 or (time.perf_counter() - tw0) < 3.0:
            q[0] = float(wf % 90)
            robot.set_dof_positions(q, unit="deg")
            app.update()
            wf += 1
        usd_writes = 0

        frames = 120
        set_samples: list[float] = []
        upd_samples: list[float] = []
        tot_samples: list[float] = []
        for f in range(frames):
            q[0] = float(f % 90)
            q[1] = -30.0 + 0.2 * f
            t0 = time.perf_counter()
            robot.set_dof_positions(q, unit="deg")
            t1 = time.perf_counter()
            app.update()
            t2 = time.perf_counter()
            set_samples.append((t1 - t0) * 1000.0)
            upd_samples.append((t2 - t1) * 1000.0)
            tot_samples.append((t2 - t0) * 1000.0)

        a_set = np.asarray(set_samples, dtype=np.float64)
        a_upd = np.asarray(upd_samples, dtype=np.float64)
        a_tot = np.asarray(tot_samples, dtype=np.float64)

        print("\n=== SUMMARY ===")
        print(f"WRITE_TARGET             = {WRITE_TARGET!r}")
        print(f"Warmup frames            = {wf}")
        print(f"USD write calls / {frames}f   = {usd_writes}")
        print(
            f"Avg set_dof_positions    = {a_set.mean():.3f} ms/frame "
            f"(median={np.median(a_set):.3f}, min={a_set.min():.3f}, max={a_set.max():.3f}, p95={np.percentile(a_set, 95):.3f})"
        )
        print(
            f"Avg app.update()         = {a_upd.mean():.3f} ms/frame "
            f"(median={np.median(a_upd):.3f}, min={a_upd.min():.3f}, max={a_upd.max():.3f}, p95={np.percentile(a_upd, 95):.3f})"
        )
        print(
            f"Total (set + update)     = {a_tot.mean():.3f} ms/frame "
            f"(median={np.median(a_tot):.3f}, min={a_tot.min():.3f}, max={a_tot.max():.3f}, p95={np.percentile(a_tot, 95):.3f}, FPS={1000.0/a_tot.mean():.1f})"
        )

        robot.close()
    finally:
        app.close()


if __name__ == "__main__":
    main()
