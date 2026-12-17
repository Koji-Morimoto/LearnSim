"""`myext.robot.geometric_newton_moreclean` の実機 Kit ヘッドレス検証スイート。

ルール準拠: `tools/myext/sim_app_launcher.py` の `create_simulation_app` を使用して起動し、
単体 `GeometricRobot` と複数台 `GeometricRobotView` の全 3 パイプライン (`"cpu_fabric"`, `"gpu_fabric"`, `"usd_only"`)、
作成後の動的パイプライン切り替え (`set_pipeline`)、USD フラッシュ直後の 0.000000 m 巻き戻り防止、
Play=ON / Stop 両対応の 0 フレーム Newton 干渉判定、および Sublayer 非破壊復元を実測検証する。
"""

from __future__ import annotations

import os
import sys
import time
import traceback
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
sys.path.insert(0, str(ISAAC_ROOT / "tools" / "myext"))
from sim_app_launcher import create_simulation_app  # noqa: E402

SIM_APP = create_simulation_app(
    {"headless": True, "width": 1280, "height": 720},
    extra_extensions=("myext.robot.geometric_newton_moreclean",),
)

import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics  # noqa: E402

from myext.robot.geometric_newton_moreclean import (  # noqa: E402
    GeometricFabricWriter,
    GeometricRobot,
    GeometricRobotView,
)

UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"


def _new_stage():
    tl = omni.timeline.get_timeline_interface()
    if not tl.is_stopped():
        tl.stop()
        SIM_APP.update()
    ctx = omni.usd.get_context()
    ctx.new_stage()
    SIM_APP.update()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr(9.81)
    ps = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    ps.CreateEnableGPUDynamicsAttr(False)
    ps.CreateBroadphaseTypeAttr("MBP")
    SIM_APP.update()
    return stage


def test_single_all_pipelines_switch_and_repush() -> None:
    """単体 `GeometricRobot` の 3 パイプライン・`set_pipeline()` 動的切替・`flush_to_usd()` 巻き戻り防止・非破壊復元。"""
    stage = _new_stage()
    prim = stage.DefinePrim("/World/UR10e", "Xform")
    prim.GetReferences().AddReference(UR10E_USD.as_posix())
    obs = UsdGeom.Cube.Define(stage, "/World/Obstacle")
    obs.CreateSizeAttr(0.35)
    obs.AddTranslateOp().Set(Gf.Vec3d(0.60, 0.12, 0.38))
    UsdPhysics.CollisionAPI.Apply(obs.GetPrim())
    for _ in range(3):
        SIM_APP.update()

    tl = omni.timeline.get_timeline_interface()
    # 初回 Play/Stop 時に Kit 側の Viewport / PhysX 拡張が customLayerData を初期化する分を先に確定させてから、
    # GeometricRobot 生成前の Root Layer と元アセットファイルのスナップショットを取得する
    tl.play()
    SIM_APP.update()
    tl.stop()
    SIM_APP.update()
    root_before = stage.GetRootLayer().ExportToString()
    asset_bytes_before = UR10E_USD.read_bytes()

    robot = GeometricRobot.from_articulation(stage, "/World/UR10e", pipeline="cpu_fabric")
    robot.ignore_touching_pairs()
    assert robot.pipeline == "cpu_fabric"

    tl.play()
    SIM_APP.update()

    q_safe = np.array([0.0, -1.57, -1.20, -1.57, 1.57, 0.0])
    q_hit = np.array([0.15, -0.55, 0.95, -0.40, 1.57, 0.0])

    # 1. cpu_fabric で Play=ON 0フレーム干渉判定 + flush_to_usd 直後の 1 フレーム巻き戻りゼロを検証
    robot.set_dof_positions(q_safe)
    assert len(robot.check_collisions()) == 0
    assert robot.flush_to_usd() is True
    robot.set_dof_positions(q_hit)
    expected_tip = robot.get_link_world_matrices()[-1][:3, 3].copy()
    probe_reader = GeometricFabricWriter(stage, [robot.link_path_map[robot.link_names[-1]]])
    for _ in range(3):
        SIM_APP.update()
        actual_tip = probe_reader.read_world()[0][:3, 3]
        err = float(np.linalg.norm(actual_tip - expected_tip))
        assert err < 1e-5, f"flush_to_usd 直後の app.update で姿勢巻き戻りが発生: err={err:.6f} m"
    assert len(robot.check_collisions()) > 0

    # 2. 作成後に pipeline="gpu_fabric" へ動的差し替え
    robot.set_pipeline("gpu_fabric")
    assert robot.pipeline == "gpu_fabric"
    robot.set_dof_positions(q_safe)
    SIM_APP.update()
    assert len(robot.check_collisions()) == 0
    np.testing.assert_allclose(
        probe_reader.read_world()[0][:3, 3],
        robot.get_link_world_matrices()[-1][:3, 3],
        atol=1e-4,
    )

    # 3. 作成後に pipeline="usd_only" へ動的差し替え
    robot.set_pipeline("usd_only")
    assert robot.pipeline == "usd_only"
    robot.set_dof_positions(q_hit)
    assert len(robot.check_collisions()) > 0

    tl.stop()
    SIM_APP.update()
    robot.close()
    assert not robot.layer.is_applied()
    root_after = stage.GetRootLayer().ExportToString()
    if root_after != root_before:
        import difflib

        diff_txt = "".join(
            difflib.unified_diff(root_before.splitlines(True), root_after.splitlines(True), fromfile="before", tofile="after")
        )
        raise AssertionError(f"Root Layer が書き換えられている:\n{diff_txt[:1500]}")
    assert UR10E_USD.read_bytes() == asset_bytes_before, "参照元のロボット USD ファイルが変更されている"


def test_batch_view_gpu_fabric_and_resize() -> None:
    """複数台 `GeometricRobotView` の `pipeline='gpu_fabric'`・`CUDA Graph` 一括干渉判定・`with_articulations` 台数増減。"""
    stage = _new_stage()
    paths = []
    for i in range(6):
        p = f"/World/UR_{i}"
        prim = stage.DefinePrim(p, "Xform")
        prim.GetReferences().AddReference(UR10E_USD.as_posix())
        UsdGeom.Xformable(prim).ClearXformOpOrder()
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(i * 1.6, 0.0, 0.0))
        paths.append(p)

    obs = UsdGeom.Cube.Define(stage, "/World/SharedObs")
    obs.CreateSizeAttr(0.45)
    obs.AddTranslateOp().Set(Gf.Vec3d(1.6 + 0.55, 0.12, 0.42))
    UsdPhysics.CollisionAPI.Apply(obs.GetPrim())
    for _ in range(3):
        SIM_APP.update()

    view = GeometricRobotView.from_articulations(stage, paths[:4], pipeline="gpu_fabric")
    assert len(view) == 4
    assert view.pipeline == "gpu_fabric"
    for r in view.robots:
        r.ignore_touching_pairs()

    q_batch = np.tile(np.array([0.0, -1.57, -1.20, -1.57, 1.57, 0.0]), (4, 1))
    q_batch[1] = np.array([0.15, -0.55, 0.95, -0.40, 1.57, 0.0])
    view.set_dof_positions(q_batch)
    hits = view.check_collisions_batch()
    assert len(hits[0]) == 0
    assert len(hits[1]) > 0

    # 台数を 4 -> 6 へ拡張しても継続ロボットの姿勢と pipeline が維持されること
    view6 = view.with_articulations(paths)
    assert len(view6) == 6
    assert view6.pipeline == "gpu_fabric"
    np.testing.assert_allclose(view6.get_dof_positions().numpy()[1], q_batch[1], atol=1e-5)

    # View の動的パイプライン切替 (gpu_fabric -> cpu_fabric)
    view6.set_pipeline("cpu_fabric")
    assert view6.pipeline == "cpu_fabric"
    view6.set_dof_positions(np.tile(np.array([0.0, -1.57, -1.20, -1.57, 1.57, 0.0]), (6, 1)))
    hits_after = view6.check_collisions_batch()
    assert all(len(h) == 0 for h in hits_after)

    view6.close()
    assert not view6.layer.is_applied()


def main() -> None:
    tests = [
        test_single_all_pipelines_switch_and_repush,
        test_batch_view_gpu_fabric_and_resize,
    ]
    failed = []
    for fn in tests:
        t0 = time.perf_counter()
        try:
            fn()
            print(f"[PASS] {fn.__name__} ({time.perf_counter() - t0:.2f}s)", flush=True)
        except Exception:
            failed.append(fn.__name__)
            print(f"[FAIL] {fn.__name__}\n{traceback.format_exc()}", flush=True)
    print(f"[SUMMARY] {len(tests) - len(failed)} passed, {len(failed)} failed {failed}", flush=True)
    sys.stdout.flush()
    if failed:
        os._exit(1)
    SIM_APP.close()


if __name__ == "__main__":
    main()
