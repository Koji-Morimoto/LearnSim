"""Red -> Green 検証 Pair 06 (RED): VariantSet へ現在と同じ値を Session Layer に直接セットした場合の無駄な Resync。

WinMerge で `06_variant_same_value_guard_Green.py` と比較すると、
唯一の差分は `USE_SAME_VALUE_GUARD = False` (Red) vs `True` (Green) の 1 行のみ。

実行:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\tests_red_green\\06_variant_same_value_guard_Red.py
"""

from __future__ import annotations

import os
import sys
import time
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
from sim_app_launcher import create_simulation_app

# ==============================================================================
# Red / Green 切替スイッチ (WinMerge 比較の唯一の差分)
# ==============================================================================
USE_SAME_VALUE_GUARD = False

app = create_simulation_app({"headless": True}, extra_extensions=("myext.robot.geometric_newton",))

import omni.usd
from pxr import Gf, Tf, Usd, UsdGeom, UsdPhysics

from myext.robot.geometric_newton import GeometricRobot


def main() -> None:
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")

    # Root Layer に VariantSet "Tool" ("Short" / "Long") を持ち、既定選択 "Short" のロボットを作成
    root = UsdGeom.Xform.Define(stage, "/World/VarRobot").GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    base = UsdGeom.Cube.Define(stage, "/World/VarRobot/base")
    base.CreateSizeAttr(0.2)
    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    UsdPhysics.CollisionAPI.Apply(base.GetPrim())

    link1 = UsdGeom.Cube.Define(stage, "/World/VarRobot/link1")
    link1.CreateSizeAttr(0.15)
    link1.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.3))
    UsdPhysics.RigidBodyAPI.Apply(link1.GetPrim())
    UsdPhysics.CollisionAPI.Apply(link1.GetPrim())

    j1 = UsdPhysics.RevoluteJoint.Define(stage, "/World/VarRobot/j1")
    j1.CreateAxisAttr("Z")
    j1.CreateBody0Rel().SetTargets(["/World/VarRobot/base"])
    j1.CreateBody1Rel().SetTargets(["/World/VarRobot/link1"])
    j1.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0.15))
    j1.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, -0.15))

    vset = root.GetVariantSets().AddVariantSet("Tool")
    vset.AddVariant("Short")
    vset.AddVariant("Long")
    vset.SetVariantSelection("Short")
    with vset.GetVariantEditContext():
        tip_s = UsdGeom.Sphere.Define(stage, "/World/VarRobot/tip_short")
        tip_s.CreateRadiusAttr(0.05)
        tip_s.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.5))
        UsdPhysics.RigidBodyAPI.Apply(tip_s.GetPrim())
        UsdPhysics.CollisionAPI.Apply(tip_s.GetPrim())
        jf = UsdPhysics.FixedJoint.Define(stage, "/World/VarRobot/j_tip")
        jf.CreateBody0Rel().SetTargets(["/World/VarRobot/link1"])
        jf.CreateBody1Rel().SetTargets(["/World/VarRobot/tip_short"])
    vset.SetVariantSelection("Long")
    with vset.GetVariantEditContext():
        tip_l = UsdGeom.Sphere.Define(stage, "/World/VarRobot/tip_long")
        tip_l.CreateRadiusAttr(0.05)
        tip_l.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.7))
        UsdPhysics.RigidBodyAPI.Apply(tip_l.GetPrim())
        UsdPhysics.CollisionAPI.Apply(tip_l.GetPrim())
        jr = UsdPhysics.RevoluteJoint.Define(stage, "/World/VarRobot/j_tip")
        jr.CreateAxisAttr("X")
        jr.CreateBody0Rel().SetTargets(["/World/VarRobot/link1"])
        jr.CreateBody1Rel().SetTargets(["/World/VarRobot/tip_long"])
    vset.SetVariantSelection("Short")
    app.update()

    robot = GeometricRobot.from_articulation(stage, "/World/VarRobot")
    _ = robot.check_collisions("all")
    for _ in range(4):
        app.update()

    resync_paths: list[str] = []

    def _on_notice(notice, _sender) -> None:
        resync_paths.extend(str(p) for p in notice.GetResyncedPaths())

    tok = Tf.Notice.Register(Usd.Notice.ObjectsChanged, _on_notice, stage)
    cver_before = robot.collider_version
    dirty_before = robot.scene._dirty

    t0 = time.perf_counter()
    if USE_SAME_VALUE_GUARD:
        # Green: GeometricRobot.set_variant() の同一値ガード経由
        robot.set_variant("Tool", "Short")
    else:
        # Red: ガードなしで Session Layer へ同じ値 "Short" を直接セット
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            root.GetVariantSets().GetVariantSet("Tool").SetVariantSelection("Short")
        robot._maybe_changed = True
        robot._ensure_current(reason="set_variants_unguarded")
    dt_ms = (time.perf_counter() - t0) * 1e3
    tok.Revoke()

    mode = "GREEN (guard ON)" if USE_SAME_VALUE_GUARD else "RED (guard OFF)"
    print(f"\n[{mode}] set_variant('Tool', 'Short') when Root already='Short':")
    print(f"  elapsed_ms        = {dt_ms:.3f} ms")
    print(f"  resynced_paths    = {resync_paths} (count={len(resync_paths)})")
    print(f"  collider_version  = {cver_before} -> {robot.collider_version}")
    print(f"  newton_scene_dirty= {dirty_before} -> {robot.scene._dirty}")
    print(f"  is_render_ready   = {robot.is_render_ready}")

    robot.close()
    app.close()


if __name__ == "__main__":
    main()
