"""同一ロボット＋剛体シーンで定番 4 設定を切り替えて Tracy プロファイルを取得するランナー.

対応モード (--mode):
  1. play_on_realtime    : GUI 表示あり + Play ON（GPU PhysX + Fabric）+ RTX Real-Time 描画
  2. play_off_realtime   : GUI 表示あり + Play OFF（物理停止）+ RTX Real-Time 描画
  3. play_on_pathtracing : GUI 表示あり + Play ON + RTX PathTracing 重負荷 + カメラ RGB 読み戻し
  4. headless_no_render  : Headless + ビューポート更新 OFF + Play ON（描画なしの高速物理ステップ）

AGENTS.md の必須要件に従い、tools/myext/sim_app_launcher.py の create_simulation_app() を使う。
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

ISAAC_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ISAAC_ROOT / "tools" / "myext"))
from sim_app_launcher import create_simulation_app  # noqa: E402

MODES = (
    "play_on_realtime",
    "play_off_realtime",
    "play_on_pathtracing",
    "headless_no_render",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run 1 of 4 Isaac Sim configurations for Tracy zone comparison.")
    parser.add_argument("--mode", required=True, choices=MODES, help="実行する設定パターン")
    parser.add_argument("--num-frames", type=int, default=120, help="計測する定常ステップ数")
    args, _ = parser.parse_known_args()
    return args


def main() -> int:
    args = parse_args()
    mode: str = args.mode
    num_frames: int = args.num_frames

    is_headless = mode == "headless_no_render"
    extra_args: list[str] = []
    if mode == "play_on_pathtracing":
        # PathTracing モードで GPU 描画と CPU 完了待ち（waitUntilDone）を明確に観測できるようにする
        extra_args += [
            "--/rtx/rendermode=PathTracing",
            "--/rtx/pathtracing/spp=8",
            "--/rtx/pathtracing/totalSpp=8",
        ]

    sim_app = create_simulation_app(
        {
            "headless": is_headless,
            "disable_viewport_updates": is_headless,
            "width": 1280,
            "height": 720,
            "extra_args": extra_args,
        }
    )

    import carb
    import isaacsim.core.experimental.utils.stage as stage_utils
    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    from isaacsim.core.api import World
    from isaacsim.core.experimental.objects import DistantLight, GroundPlane
    from isaacsim.core.experimental.prims import Articulation
    from pxr import Gf, PhysicsSchemaTools, UsdGeom, UsdPhysics

    # World を生成する（GPU PhysX と Fabric 有効）
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0, backend="numpy")
    stage = omni.usd.get_context().get_stage()

    # 地面と照明を配置する
    GroundPlane("/World/GroundPlane")
    DistantLight("/World/SunLight").set_intensities(1500.0)

    # ローカル同梱の UR10e ロボット USD を参照追加する（ネットワーク通信ゼロ）
    ur10e_usd = ISAAC_ROOT / "exts" / "isaacsim.asset.transformer.rules" / "data" / "tests" / "ur10e" / "ur10e.usd"
    if not ur10e_usd.is_file():
        raise FileNotFoundError(f"UR10e USD が見つかりません: {ur10e_usd}")
    stage_utils.add_reference_to_stage(usd_path=ur10e_usd.as_posix(), path="/World/UR10e")

    # 物理ソルバと衝突判定の仕事を作るため、動的な剛体キューブを 12 個配置する
    for i in range(12):
        cube_path = f"/World/Cubes/Cube_{i:02d}"
        cube_geom = UsdGeom.Cube.Define(stage, cube_path)
        cube_geom.CreateSizeAttr(0.08)
        xform = UsdGeom.XformCommonAPI(cube_geom.GetPrim())
        row, col = divmod(i, 4)
        xform.SetTranslate(Gf.Vec3d(0.55 + row * 0.12, -0.2 + col * 0.12, 0.15 + (i % 3) * 0.12))
        UsdPhysics.RigidBodyAPI.Apply(cube_geom.GetPrim())
        UsdPhysics.CollisionAPI.Apply(cube_geom.GetPrim())

    # PathTracing 設定では追加のカメラ＋RGB アノテータを付けて OmniGraph と GPU→CPU 読み戻しも発生させる
    rgb_annot = None
    render_prod = None
    if mode == "play_on_pathtracing":
        cam = rep.functional.create.camera(position=(1.8, 1.8, 1.4), look_at=(0.0, 0.0, 0.4), parent="/World", name="BenchCam")
        render_prod = rep.create.render_product(cam, resolution=(960, 540), name="BenchRp")
        rgb_annot = rep.annotators.get("rgb")
        rgb_annot.attach(render_prod)

    timeline = omni.timeline.get_timeline_interface()
    robot: Articulation | None = None

    if mode == "play_off_realtime":
        # Play OFF のまま数フレーム描画をウォームアップする（物理タイムラインは一切開始しない）
        timeline.stop()
        for _ in range(10):
            sim_app.update()
    else:
        # Play ON の 3 モードでは World.reset() で物理テンソルと Articulation を初期化する
        world.reset()
        try:
            robot = Articulation("/World/UR10e")
        except Exception as exc:
            carb.log_warn(f"Articulation ラッパー初期化スキップ: {exc}")
        for _ in range(10):
            world.step(render=not is_headless)

    print(f"[tracy_4config] START mode={mode} num_frames={num_frames} headless={is_headless}")

    # 定常計測ループ（Python 側の処理もカスタムプロファイルゾーン名付きで記録する）
    profiler = carb.profiler.acquire_profiler_interface()
    for step_idx in range(num_frames):
        phase = 0.4 * math.sin(step_idx * 0.08)
        if profiler:
            profiler.begin(1, "[UserScript] per_step_control")
        try:
            if robot is not None and mode != "play_off_realtime":
                dof_count = robot.num_dofs
                if dof_count and dof_count > 0:
                    targets = np.zeros((1, dof_count), dtype=np.float32)
                    targets[0, 0] = phase
                    if dof_count > 1:
                        targets[0, 1] = -0.8 + 0.2 * phase
                    robot.set_dof_position_targets(targets)
        finally:
            if profiler:
                profiler.end(1)

        if mode == "play_off_realtime":
            # 物理を回さず Kit の 1 フレーム更新（イベント＋RTX Real-Time 描画）だけを実行する
            sim_app.update()
        elif mode == "headless_no_render":
            # 描画（UsdContext::Impl::render）を呼ばず、物理ステップだけを進める
            world.step(render=False)
        else:
            # Play ON + 描画あり（Real-Time または PathTracing）
            world.step(render=True)
            if rgb_annot is not None:
                _ = rgb_annot.get_data()

    print(f"[tracy_4config] DONE mode={mode}")

    if rgb_annot is not None:
        rgb_annot.detach()
    if render_prod is not None:
        render_prod.destroy()
    sim_app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
