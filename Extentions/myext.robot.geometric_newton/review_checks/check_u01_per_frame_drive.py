"""U-01 実機確認スクリプト: write_target='fabric' の 60F 保持検証 + 更新イベント購読による毎フレーム駆動検証。

実行方法:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat C:\\isaacsim-6.2.0\\extsUser\\Extentions\\myext.robot.geometric_newton\\review_checks\\check_u01_per_frame_drive.py
"""
from __future__ import annotations

import asyncio
import json
import math
import sys
import traceback
from pathlib import Path

sys.path.insert(0, r"C:/isaacsim-6.2.0/tools/myext")
from sim_app_launcher import create_simulation_app  # noqa: E402

OUT_DIR = Path(__file__).resolve().parent
UR10E_USD = Path(r"C:/isaacsim-6.2.0/exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd")

simulation_app = create_simulation_app(
    {"headless": True, "width": 960, "height": 540},
    extra_extensions=("myext.robot.geometric_newton",),
)

import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.kit.viewport.utility as vp_util  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, UsdGeom, UsdLux  # noqa: E402

from myext.robot.geometric_newton import GeometricRobot  # noqa: E402


async def capture_viewport(filename: str) -> Path:
    """現在のアクティブ Viewport を PNG 保存して完了を待つ。"""
    path = OUT_DIR / filename
    vp = vp_util.get_active_viewport()
    if vp is None:
        raise RuntimeError("Active viewport not found")
    cap = vp_util.capture_viewport_to_file(vp, path.as_posix())
    await cap.wait_for_result()
    return path


def setup_camera_and_light(stage) -> None:
    UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(1200.0)
    cam = UsdGeom.Camera.Define(stage, "/World/ReviewCam")
    xf = UsdGeom.Xformable(cam.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(2.2, -2.2, 1.4))
    xf.AddRotateXYZOp().Set(Gf.Vec3f(72.0, 0.0, 45.0))
    vp = vp_util.get_active_viewport()
    if vp is not None:
        vp.set_active_camera("/World/ReviewCam")


async def build_ur10e_stage():
    app = omni.kit.app.get_app()
    ctx = omni.usd.get_context()
    await ctx.new_stage_async()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    stage.DefinePrim("/World/UR10e", "Xform").GetReferences().AddReference(UR10E_USD.as_posix())
    setup_camera_and_light(stage)
    for _ in range(5):
        await app.next_update_async()
    return stage


async def run_hold_test(mode: str) -> dict:
    """U-01 (1)(2): 1 回だけ set_dof_positions し、60 フレーム後の Fabric 姿勢保持と画面一致を確認。"""
    app = omni.kit.app.get_app()
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    stage = await build_ur10e_stage()

    robot = GeometricRobot.from_articulation(stage, "/World/UR10e", write_target="fabric")
    if mode == "play":
        timeline.play()
        await app.next_update_async()
    else:
        timeline.stop()
        await app.next_update_async()

    pose = np.array([0.7, -1.1, 1.4, -1.2, -1.57, 0.4], dtype=np.float64)
    robot.set_dof_positions(pose)

    # 1 回目の next_update_async() の後 (= 1 フレーム目)
    await app.next_update_async()
    fw = robot._fabric()
    w1 = fw.read_world()
    expected = robot.get_link_world_matrices()[robot._prim_link_indices]
    diff_f1_vs_exp = float(np.max(np.abs(w1 - expected)))
    img1 = await capture_viewport(f"u01_{mode}_f1.png")

    # 2 フレーム目も撮影して RTX レンダリング反映タイミングを確認
    await app.next_update_async()
    w2 = fw.read_world()
    diff_f2_vs_f1 = float(np.max(np.abs(w2 - w1)))
    img2 = await capture_viewport(f"u01_{mode}_f2.png")

    # 3〜60 回目の next_update_async()
    for _ in range(58):
        await app.next_update_async()
    w60 = fw.read_world()
    diff_f60_vs_f1 = float(np.max(np.abs(w60 - w1)))
    diff_f60_vs_exp = float(np.max(np.abs(w60 - expected)))
    img60 = await capture_viewport(f"u01_{mode}_f60.png")

    robot.close()
    timeline.stop()
    return {
        "mode": mode,
        "diff_f1_vs_exp": diff_f1_vs_exp,
        "diff_f2_vs_f1": diff_f2_vs_f1,
        "diff_f60_vs_f1": diff_f60_vs_f1,
        "diff_f60_vs_exp": diff_f60_vs_exp,
        "held": diff_f60_vs_f1 <= 1e-6 and diff_f60_vs_exp <= 1e-6,
        "img1": str(img1),
        "img2": str(img2),
        "img60": str(img60),
    }


async def run_stream_test(mode: str, n_frames: int = 60) -> dict:
    """U-01 (3): update_event_stream 購読コールバック内で毎フレーム 1 軸目を 0.5*sin(frame*0.1) に駆動。"""
    app = omni.kit.app.get_app()
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    stage = await build_ur10e_stage()

    robot = GeometricRobot.from_articulation(stage, "/World/UR10e", write_target="fabric")
    if mode == "play":
        timeline.play()
    else:
        timeline.stop()
    await app.next_update_async()

    frame_idx = 0
    max_diff = 0.0
    q_cmd = np.array([0.0, -1.0, 1.2, -1.0, -1.57, 0.0], dtype=np.float64)

    def _on_update(_evt):
        nonlocal frame_idx, max_diff
        if frame_idx >= n_frames:
            return
        q_cmd[0] = 0.5 * math.sin(frame_idx * 0.1)
        robot.set_dof_positions(q_cmd)
        actual = robot._fabric().read_world()
        expected = robot.get_link_world_matrices()[robot._prim_link_indices]
        d = float(np.max(np.abs(actual - expected)))
        if d > max_diff:
            max_diff = d
        frame_idx += 1

    sub = app.get_update_event_stream().create_subscription_to_pop(_on_update, name="u01_test_drive")
    try:
        while frame_idx < n_frames:
            await app.next_update_async()
    finally:
        sub = None
        robot.close()
        timeline.stop()

    return {
        "mode": mode,
        "frames": frame_idx,
        "max_diff": max_diff,
        "ok": max_diff <= 1e-6,
    }


async def main_async():
    results = []
    for mode in ("stop", "play"):
        r_hold = await run_hold_test(mode)
        print(f"HOLD [{mode}]: {r_hold}", flush=True)
        results.append(r_hold)
    for mode in ("stop", "play"):
        r_stream = await run_stream_test(mode)
        print(f"STREAM [{mode}]: {r_stream}", flush=True)
        results.append(r_stream)
    (OUT_DIR / "u01_results.json").write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
    return results


done = False
task = asyncio.ensure_future(main_async())


def _mark_done(_fut):
    global done
    done = True


task.add_done_callback(_mark_done)
while not done:
    simulation_app.update()

exc = task.exception()
if exc is not None:
    print("U-01 FAILED WITH EXCEPTION:", flush=True)
    traceback.print_exception(type(exc), exc, exc.__traceback__)
    sys.stdout.flush()
    sys.stderr.flush()
    simulation_app.close()
    sys.exit(1)

print("U-01 ALL CHECKS COMPLETED.", flush=True)
sys.stdout.flush()
simulation_app.close()
