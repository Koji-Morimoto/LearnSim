"""Nsight Systems 解説用に GPU PhysX + Warp CUDA カーネル + RTX Vulkan + Kit NVTX を同時稼働させるシーン.

Tracy では見えなかった「PhysX GPU の CUDA カーネル」「Warp の CUDA カーネル」「CPU⇄GPU Memcpy」
および「Kit の NVTX ゾーン（--/app/profilerBackend=nvtx）」が Nsight Systems の 1 画面に並ぶ実例を作る。
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ISAAC_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ISAAC_ROOT / "tools" / "myext"))
from sim_app_launcher import create_simulation_app  # noqa: E402


def main() -> int:
    sim_app = create_simulation_app(
        {
            "headless": False,
            "width": 1280,
            "height": 720,
            "extra_args": [
                "--/app/profilerBackend=nvtx",
                "--/app/profileFromStart=true",
            ],
        }
    )

    import carb
    import isaacsim.core.experimental.utils.stage as stage_utils
    import numpy as np
    import omni.usd
    import warp as wp
    from isaacsim.core.api import World
    from isaacsim.core.experimental.objects import DistantLight, GroundPlane
    from isaacsim.core.experimental.prims import Articulation
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

    # Nsight Systems 上で自作 Warp CUDA カーネルも見分けられるようシンプルな計算カーネルを定義する
    @wp.kernel
    def compute_sinusoidal_targets(step_f: float, out_targets: wp.array(dtype=wp.float32)):
        tid = wp.tid()
        out_targets[tid] = 0.45 * wp.sin(step_f * 0.08 + float(tid) * 0.3)

    # World を構築し、PhysicsScene に GPU ダイナミクスを明示設定する
    world = World(
        stage_units_in_meters=1.0,
        physics_dt=1.0 / 60.0,
        rendering_dt=1.0 / 60.0,
        backend="numpy",
    )
    stage = omni.usd.get_context().get_stage()

    # PhysicsScene に GPU ダイナミクスを明示設定する
    scene_prim = stage.GetPrimAtPath("/physicsScene")
    if scene_prim.IsValid():
        physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene_prim)
        physx_scene.CreateEnableGPUDynamicsAttr(True)
        physx_scene.CreateBroadphaseTypeAttr("GPU")

    GroundPlane("/World/GroundPlane")
    DistantLight("/World/SunLight").set_intensities(1500.0)

    ur10e_usd = ISAAC_ROOT / "exts" / "isaacsim.asset.transformer.rules" / "data" / "tests" / "ur10e" / "ur10e.usd"
    stage_utils.add_reference_to_stage(usd_path=ur10e_usd.as_posix(), path="/World/UR10e")

    # GPU PhysX の剛体衝突カーネルがはっきり見えるよう 48 個の動的キューブを積む
    for i in range(48):
        cube_path = f"/World/Cubes/Cube_{i:02d}"
        cube_geom = UsdGeom.Cube.Define(stage, cube_path)
        cube_geom.CreateSizeAttr(0.06)
        xform = UsdGeom.XformCommonAPI(cube_geom.GetPrim())
        layer = i // 16
        rem = i % 16
        row, col = divmod(rem, 4)
        xform.SetTranslate(Gf.Vec3d(0.5 + row * 0.09, -0.18 + col * 0.09, 0.08 + layer * 0.09))
        UsdPhysics.RigidBodyAPI.Apply(cube_geom.GetPrim())
        UsdPhysics.CollisionAPI.Apply(cube_geom.GetPrim())

    world.reset()
    try:
        robot = Articulation("/World/UR10e")
    except Exception:
        robot = None

    wp_buf = wp.zeros(1024, dtype=wp.float32, device="cuda:0")
    profiler = carb.profiler.acquire_profiler_interface()

    # ウォームアップ（シェーダと Warp カーネルの初回コンパイルを済ませる）
    for w_idx in range(25):
        wp.launch(compute_sinusoidal_targets, dim=1024, inputs=[float(w_idx), wp_buf], device="cuda:0")
        world.step(render=True)

    import torch
    cudart = torch.cuda.cudart()
    wp.synchronize()
    print("[nsys_scene] STEADY LOOP START (cudaProfilerStart)")
    # --capture-range=cudaProfilerApi と連動し、起動コストを除いた定常 40 フレームだけを記録する
    cudart.cudaProfilerStart()
    try:
        for step_idx in range(40):
            if profiler:
                profiler.begin(1, "[UserScript] warp_and_control_step")
            try:
                wp.launch(compute_sinusoidal_targets, dim=1024, inputs=[float(step_idx), wp_buf], device="cuda:0")
                # あえて 1 回小さいホスト読み戻し（Memcpy DtoH）も入れてタイムライン上で確認できるようにする
                host_vals = wp_buf.numpy()
                if robot is not None and robot.num_dofs and robot.num_dofs > 0:
                    targets = np.zeros((1, robot.num_dofs), dtype=np.float32)
                    targets[0, 0] = float(host_vals[0])
                    robot.set_dof_position_targets(targets)
            finally:
                if profiler:
                    profiler.end(1)
            world.step(render=True)
        wp.synchronize()
        torch.cuda.synchronize()
    finally:
        # 必ず cudaProfilerStop() を呼んで CUPTI の CUDA カーネルバッファをフラッシュさせる
        cudart.cudaProfilerStop()
    print("[nsys_scene] STEADY LOOP DONE (cudaProfilerStop)")
    sim_app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
