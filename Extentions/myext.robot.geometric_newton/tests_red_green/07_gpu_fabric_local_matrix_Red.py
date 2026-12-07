"""Red → Green 検証 Pair 07 (Red: 旧 gpu_batch 相当 — worldMatrix 直接書込＋毎フレーム CPU 読戻＋CPU 逆算階層)。

`07_gpu_fabric_local_matrix_Green.py` との差分は `USE_GPU_LOCAL_MATRIX_AND_LAZY_READBACK` 1 行のみ (WinMerge 比較用)。
"""

from __future__ import annotations

import gc
import math
import os
import statistics
import sys
import tempfile
import time

# ---- Red / Green 切替フラグ (この 1 行だけが Red と Green の差分) ----
USE_GPU_LOCAL_MATRIX_AND_LAZY_READBACK = False

_CACHE_DIR = os.path.join(tempfile.gettempdir(), "warp_cache_rg07")
os.makedirs(_CACHE_DIR, exist_ok=True)
os.environ["WARP_CACHE_PATH"] = _CACHE_DIR

sys.path.insert(0, r"C:/isaacsim-6.2.0/tools/myext")
from sim_app_launcher import create_simulation_app

simulation_app = create_simulation_app(
    {"headless": True, "disable_viewport_updates": True},
    extra_extensions=["myext.robot.geometric_newton"],
)

import numpy as np
import omni.usd
import usdrt
import warp as wp
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdUtils

wp.config.kernel_cache_dir = _CACHE_DIR

from myext.robot.geometric_newton import GeometricRobotView

N_ROBOTS = 256
N_JOINTS = 6
WARMUP = 30
ITERS = 100


@wp.kernel(enable_backward=False)
def _legacy_write_world(
    fabric_world: wp.fabricarray(dtype=wp.mat44d),
    newton_indices: wp.fabricarray(dtype=wp.uint32),
    body_scales: wp.array(ndim=1, dtype=wp.vec3f),
    newton_body_q: wp.array(ndim=1, dtype=wp.transformf),
    body_count: int,
):
    i = int(wp.tid())
    idx = int(newton_indices[i])
    if idx < body_count:
        xf = newton_body_q[idx]
        fabric_world[i] = wp.mat44d(wp.transpose(wp.transform_compose(xf.p, xf.q, body_scales[idx])))


def build_stage() -> tuple[Usd.Stage, list[str], str]:
    tpl_path = os.path.join(_CACHE_DIR, "rg07_robot_6dof.usda")
    st = Usd.Stage.CreateNew(tpl_path)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    root = UsdGeom.Xform.Define(st, "/Robot")
    st.SetDefaultPrim(root.GetPrim())
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    UsdGeom.Scope.Define(st, "/Robot/joints")
    prev = None
    for k in range(N_JOINTS + 1):
        lp = f"/Robot/link_{k}"
        xf = UsdGeom.Xform.Define(st, lp)
        xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.1 * k))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1.0))
        UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
        UsdPhysics.MassAPI.Apply(xf.GetPrim()).CreateMassAttr(1.0)
        if k == 0:
            j = UsdPhysics.FixedJoint.Define(st, "/Robot/joints/root")
            j.CreateBody1Rel().SetTargets([lp])
            j.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.0))
        else:
            j = UsdPhysics.RevoluteJoint.Define(st, f"/Robot/joints/j_{k}")
            j.CreateBody0Rel().SetTargets([prev])
            j.CreateBody1Rel().SetTargets([lp])
            j.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.1))
            j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
            j.CreateAxisAttr("Y" if (k % 2 == 1) else "Z")
            j.CreateLowerLimitAttr(-180.0)
            j.CreateUpperLimitAttr(180.0)
        prev = lp
    cam = UsdGeom.Camera.Define(st, f"/Robot/link_{N_JOINTS}/TipCamera")
    UsdGeom.Xformable(cam).AddTranslateOp().Set(Gf.Vec3d(0.1, 0.0, 0.05))
    st.GetRootLayer().Save()

    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    roots: list[str] = []
    cols = int(math.ceil(math.sqrt(N_ROBOTS)))
    for r in range(N_ROBOTS):
        rp = f"/World/R_{r:04d}"
        roots.append(rp)
        prim = stage.DefinePrim(rp, "Xform")
        prim.GetReferences().AddReference(tpl_path)
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d((r % cols) * 1.5, (r // cols) * 1.5, 0.0))
    for _ in range(2):
        simulation_app.update()
    return stage, roots, f"{roots[0]}/link_{N_JOINTS}/TipCamera"


stage, roots, cam0_path = build_stage()
stage_id = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
rt_stage = usdrt.Usd.Stage.Attach(stage_id)
hier = usdrt.hierarchy.IFabricHierarchy().get_fabric_hierarchy(
    rt_stage.GetFabricId(), rt_stage.GetStageIdAsStageId()
)

view = GeometricRobotView.from_articulations(stage, roots, execution_mode="gpu_batch", write_target="fabric")
for _ in range(4):
    simulation_app.update()

ns = view.newton_scene
device = ns.device
body_count = int(ns.newton_model.body_count)
rng = np.random.default_rng(77)
qs = [rng.uniform(-0.8, 0.8, size=(N_ROBOTS, N_JOINTS)) for _ in range(WARMUP + ITERS)]

if not USE_GPU_LOCAL_MATRIX_AND_LAZY_READBACK:
    # 旧方式 (Red): 毎フレーム return_matrices=True で CPU 読戻 + worldMatrix 直接書込 + CPU 逆算階層
    legacy_tag = "rg07_legacy_idx"
    scales_np = np.ones((body_count, 3), dtype=np.float32)
    for pr_path, nb_idx in zip(view._prim_paths, ns.prim_body_indices):
        rt_p = rt_stage.GetPrimAtPath(usdrt.Sdf.Path(pr_path))
        rt_p.CreateAttribute(legacy_tag, usdrt.Sdf.ValueTypeNames.UInt, True)
        rt_p.GetAttribute(legacy_tag).Set(int(nb_idx))
    scales_wp = wp.array(scales_np, dtype=wp.vec3f, device=device)
    req = [
        (usdrt.Sdf.ValueTypeNames.Matrix4d, "omni:fabric:worldMatrix", usdrt.Usd.Access.ReadWrite),
        (usdrt.Sdf.ValueTypeNames.UInt, legacy_tag, usdrt.Usd.Access.Read),
    ]

    def run_step(q: np.ndarray) -> None:
        ns.eval_fk_batch(q, view._base, resolve_mimic=False, return_matrices=True)
        sel = rt_stage.SelectPrims(require_attrs=req, device=device)
        wp.launch(
            _legacy_write_world,
            dim=int(sel.GetCount()),
            inputs=[wp.fabricarray(sel, "omni:fabric:worldMatrix"), wp.fabricarray(sel, legacy_tag), scales_wp, ns.newton_state.body_q, body_count],
            device=device,
        )
        wp.synchronize_device(device)
        hier.update_world_xforms()
else:
    # 新方式 (Green): 製品コードの view.set_dof_positions() をそのまま呼ぶ (遅延 CPU 読戻 + GPU localMatrix + GPU 階層伝播)
    def run_step(q: np.ndarray) -> None:
        view.set_dof_positions(q)


for k in range(WARMUP):
    run_step(qs[k])

times_ms: list[float] = []
gc.disable()
try:
    for k in range(ITERS):
        wp.synchronize_device(device)
        t0 = time.perf_counter()
        run_step(qs[WARMUP + k])
        wp.synchronize_device(device)
        times_ms.append((time.perf_counter() - t0) * 1000.0)
finally:
    gc.enable()

# 最終姿勢で末端リンクの子カメラ追従精度を検算する
w_ref = view._base[0] @ view._model.forward_kinematics(qs[-1][0], resolve_mimic=False)
exp_cam = (w_ref[-1] @ np.array([0.1, 0.0, 0.05, 1.0]))[:3]
got_cam = np.array(
    rt_stage.GetPrimAtPath(usdrt.Sdf.Path(cam0_path)).GetAttribute("omni:fabric:worldMatrix").Get(), dtype=float
).reshape(4, 4)[3, :3]
cam_err = float(np.linalg.norm(exp_cam - got_cam))

med = statistics.median(times_ms)
p95 = float(np.percentile(times_ms, 95))
label = "GREEN (GPU localMatrix + GPU hier + lazy readback)" if USE_GPU_LOCAL_MATRIX_AND_LAZY_READBACK else "RED (worldMatrix + CPU hier + eager readback)"
print(
    f"[Pair 07 {label}] N={N_ROBOTS} ({N_ROBOTS * (N_JOINTS + 1)} links), {ITERS} iters: "
    f"median={med:.3f} ms | p95={p95:.3f} ms | min={min(times_ms):.3f} | max={max(times_ms):.3f} | "
    f"tip_child_cam_err={cam_err:.6f} m",
    flush=True,
)
assert cam_err < 1e-4, f"tip_child_cam_err={cam_err}"

view.close()
simulation_app.close()
