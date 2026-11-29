"""Demo 08: 任意台数 N の multi_arm (54 軸・59 リンク/台) を GPU バッチで並列駆動・干渉判定する GUI デモ。

実行方法（N 数を変えてすぐに実行可能）:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\demo\\demo_08_multiarm_gpu_batch.py -n 32
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\demo\\demo_08_multiarm_gpu_batch.py -n 16 --duration 60
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\demo\\demo_08_multiarm_gpu_batch.py -n 32 --mode safe
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\demo\\demo_08_multiarm_gpu_batch.py -n 32 --duration 0   # 手動終了まで継続

主なオプション:
    -n, --num-robots : 同時制御する multi_arm の台数 N（既定: 32）
    --duration       : ウォームアップ後の再生時間 [秒]（既定: 100.0、0 以下で無制限）
    --mode           : execution_mode（"gpu_batch" 既定 / "safe"）
    --no-collision   : 干渉判定をスキップして姿勢更新＋描画のみ計測する
    --headless       : GUI ウィンドウを出さずに実行する
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import sys
import tempfile
import time
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
EXT_ROOT = ISAAC_ROOT / "extsUser/Extentions/myext.robot.geometric_newton"
SPACING_M = 2.4


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="任意台数 N の multi_arm GPU バッチ並列駆動・干渉判定デモ")
    parser.add_argument("-n", "--num-robots", type=int, default=32, help="同時制御する multi_arm の台数 N（既定: 32）")
    parser.add_argument("--duration", type=float, default=100.0, help="再生時間 [秒]（既定: 100.0、0 以下でウィンドウを閉じるまで継続）")
    parser.add_argument("--mode", choices=("gpu_batch", "safe"), default="gpu_batch", help="execution_mode（既定: gpu_batch）")
    parser.add_argument("--no-collision", action="store_true", help="干渉判定を省略して姿勢更新と描画のみ実行する")
    parser.add_argument("--headless", action="store_true", help="ヘッドレスモードで実行する")
    args, _ = parser.parse_known_args()
    if args.num_robots < 1:
        raise ValueError(f"--num-robots は 1 以上を指定してください: {args.num_robots}")
    return args


def _tint_multi_arm_asset(usda_path: str) -> None:
    """視認性向上のため、一時 multi_arm アセットの 4 本アームと本体へ表示色を付与する。"""
    from pxr import Gf, Usd, UsdGeom

    arm_colors = [
        Gf.Vec3f(0.20, 0.55, 0.92),  # arm0: 青
        Gf.Vec3f(0.16, 0.72, 0.52),  # arm1: 緑
        Gf.Vec3f(0.92, 0.58, 0.16),  # arm2: 橙
        Gf.Vec3f(0.70, 0.36, 0.88),  # arm3: 紫
    ]
    base_color = Gf.Vec3f(0.55, 0.58, 0.64)

    stage = Usd.Stage.Open(usda_path)
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Gprim):
            continue
        p = str(prim.GetPath())
        color = base_color
        for idx, c in enumerate(arm_colors):
            if f"/arm{idx}_" in p:
                color = c
                break
        UsdGeom.Gprim(prim).CreateDisplayColorAttr([color])
    stage.GetRootLayer().Save()


def main() -> None:
    args = _parse_args()
    num_robots = args.num_robots
    duration_sec = args.duration
    exec_mode = args.mode
    run_collision = not args.no_collision

    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    app = create_simulation_app(
        {"headless": args.headless, "width": 1440, "height": 900},
        extra_extensions=("myext.robot.geometric_newton",),
    )

    tmp_dir = tempfile.mkdtemp(prefix=f"multiarm_{num_robots}_")
    view = None
    try:
        sys.path.insert(0, (EXT_ROOT / "tests_kit").as_posix())
        import numpy as np
        import omni.usd
        from pxr import Gf, UsdGeom, UsdLux
        from multi_arm_robot import add_multi_arm_robot, write_multi_arm_asset
        from myext.robot.geometric_newton import GeometricRobotView

        t_setup_start = time.perf_counter()
        usd_path = write_multi_arm_asset(os.path.join(tmp_dir, "multi_arm.usda"))
        _tint_multi_arm_asset(usd_path)

        ctx = omni.usd.get_context()
        ctx.new_stage()
        stage = ctx.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.Xform.Define(stage, "/World")

        UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(950.0)
        sun = UsdLux.DistantLight.Define(stage, "/World/Sun")
        sun.CreateIntensityAttr(2000.0)
        sun.AddRotateXYZOp().Set(Gf.Vec3f(-42.0, 24.0, 0.0))

        # 台数 N に合わせて自動でグリッド縦横とカメラ距離を決める
        grid_cols = math.ceil(math.sqrt(num_robots))
        grid_rows = math.ceil(num_robots / grid_cols)
        span_x = (grid_cols - 1) * SPACING_M
        span_y = (grid_rows - 1) * SPACING_M
        center_x = span_x * 0.5
        center_y = span_y * 0.5

        floor = UsdGeom.Cube.Define(stage, "/World/Floor")
        floor.CreateSizeAttr(1.0)
        floor.AddTranslateOp().Set(Gf.Vec3d(center_x, center_y, -0.03))
        floor.AddScaleOp().Set(Gf.Vec3d(span_x + 5.0, span_y + 5.0, 0.06))
        floor.CreateDisplayColorAttr([Gf.Vec3f(0.18, 0.20, 0.24)])

        paths: list[str] = []
        for i in range(num_robots):
            row, col = divmod(i, grid_cols)
            p = f"/World/MultiArm_{i:03d}"
            add_multi_arm_robot(stage, p, usd_path, (col * SPACING_M, row * SPACING_M, 0.0))
            paths.append(p)

        extent = max(span_x, span_y, 2.4)
        cam = UsdGeom.Camera.Define(stage, "/World/DemoCamera")
        eye = Gf.Vec3d(center_x, -extent * 0.72 - 2.2, extent * 0.68 + 2.0)
        target = Gf.Vec3d(center_x, center_y * 0.85, 1.0)
        cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
        cam.CreateFocalLengthAttr(24.0)
        try:
            from omni.kit.viewport.utility import get_active_viewport

            vp = get_active_viewport()
            if vp is not None:
                vp.camera_path = "/World/DemoCamera"
        except Exception:
            pass

        for _ in range(4):
            app.update()

        print(
            f"[setup] {num_robots} 台の multi_arm を {grid_cols}x{grid_rows} グリッドへ配置完了。"
            f"GeometricRobotView (execution_mode={exec_mode!r}) を構築中...",
            flush=True,
        )
        view = GeometricRobotView.from_articulations(
            stage,
            paths,
            write_target="fabric",
            collision_backend="newton",
            execution_mode=exec_mode,
            use_cuda_graph=True,
        )

        n_robots = len(view)
        n_dofs = view.num_dofs
        n_links = view.num_links
        print(
            f"[setup] 構築完了: N={n_robots} 台, {n_dofs} DOF/台 (計 {n_robots * n_dofs} DOF), "
            f"{n_links} リンク/台 (計 {n_robots * n_links} リンク), "
            f"execution_mode={view.execution_mode}, fk_backend={view.fk_backend}, "
            f"use_gpu_fabric_writer={view.use_gpu_fabric_writer}, "
            f"collision={'ON' if run_collision else 'OFF'}, device={view.newton_scene.device}",
            flush=True,
        )

        # 全 N 台が互いに異なる位相・周波数・振幅で別々の姿勢を連続的に取るよう設定
        lo_wp, hi_wp = view.get_dof_limits()
        lo = lo_wp.numpy()[0].astype(np.float64)
        hi = hi_wp.numpy()[0].astype(np.float64)
        finite_lo = np.where(np.isfinite(lo), lo, -1.5)
        finite_hi = np.where(np.isfinite(hi), hi, 1.5)
        mid = 0.5 * (finite_lo + finite_hi)
        half_span = 0.5 * (finite_hi - finite_lo)

        rng = np.random.default_rng(20261129)
        phase = rng.uniform(0.0, 2.0 * np.pi, size=(n_robots, n_dofs))
        freq = rng.uniform(0.6, 1.8, size=(n_robots, n_dofs))
        robot_amp_scale = rng.uniform(0.35, 0.72, size=(n_robots, 1))
        amp = half_span[None, :] * robot_amp_scale

        # ウォームアップ (初回 CUDA Graph キャプチャ・シェーダ安定化)
        for w in range(30):
            t_w = w / 60.0
            q_w = mid[None, :] + amp * np.sin(freq * t_w + phase)
            view.set_dof_positions(q_w)
            if run_collision:
                _ = view.check_collisions_batch("within")
            app.update()

        setup_sec = time.perf_counter() - t_setup_start
        dur_label = f"{duration_sec:.0f} 秒間" if duration_sec > 0 else "ウィンドウを閉じるまで"
        print(
            f"[start] ウォームアップ完了 (初期化 {setup_sec:.1f} 秒)。"
            f"これから {dur_label}、N={n_robots} 台独立姿勢を再生します。",
            flush=True,
        )

        t_play_start = time.perf_counter()
        last_report_t = t_play_start
        win_pose: list[float] = []
        win_col: list[float] = []
        win_upd: list[float] = []
        win_tot: list[float] = []
        all_pose: list[float] = []
        all_col: list[float] = []
        all_upd: list[float] = []
        all_tot: list[float] = []
        last_hits_total = 0
        last_colliding_robots = 0
        frame = 0

        while app.is_running():
            now = time.perf_counter()
            elapsed = now - t_play_start
            if duration_sec > 0 and elapsed >= duration_sec:
                break

            t0 = time.perf_counter()
            q_batch = mid[None, :] + amp * np.sin(freq * elapsed + phase)
            view.set_dof_positions(q_batch)
            t1 = time.perf_counter()
            hits_batch = view.check_collisions_batch("within") if run_collision else []
            t2 = time.perf_counter()
            app.update()
            t3 = time.perf_counter()

            ms_pose = (t1 - t0) * 1e3
            ms_col = (t2 - t1) * 1e3
            ms_upd = (t3 - t2) * 1e3
            ms_tot = (t3 - t0) * 1e3

            win_pose.append(ms_pose)
            win_col.append(ms_col)
            win_upd.append(ms_upd)
            win_tot.append(ms_tot)
            if elapsed >= 3.0:
                all_pose.append(ms_pose)
                all_col.append(ms_col)
                all_upd.append(ms_upd)
                all_tot.append(ms_tot)

            if run_collision:
                last_hits_total = sum(len(h) for h in hits_batch)
                last_colliding_robots = sum(1 for h in hits_batch if h)
            frame += 1

            if (t3 - last_report_t) >= 5.0:
                med_tot = float(np.median(win_tot))
                med_pose = float(np.median(win_pose))
                med_col = float(np.median(win_col))
                med_upd = float(np.median(win_upd))
                fps = 1000.0 / med_tot if med_tot > 0 else 0.0
                dur_str = f"{duration_sec:.0f}s" if duration_sec > 0 else "inf"
                col_str = (
                    f"干渉発生台数={last_colliding_robots:2d}/{n_robots} (計 {last_hits_total} ペア)"
                    if run_collision
                    else "干渉判定=OFF"
                )
                print(
                    f"[{elapsed:5.1f}s / {dur_str}] "
                    f"FPS={fps:5.1f} | 合計={med_tot:5.2f} ms "
                    f"(FK+Fabric={med_pose:4.2f}, 干渉={med_col:4.2f}, app.update={med_upd:5.2f}) | {col_str}",
                    flush=True,
                )
                win_pose.clear()
                win_col.clear()
                win_upd.clear()
                win_tot.clear()
                last_report_t = t3

        total_elapsed = time.perf_counter() - t_play_start
        if all_tot:
            med_tot = float(np.median(all_tot))
            med_pose = float(np.median(all_pose))
            med_col = float(np.median(all_col))
            med_upd = float(np.median(all_upd))
            med_fps = 1000.0 / med_tot if med_tot > 0 else 0.0
            print(
                f"\n=== 再生完了 (N={n_robots} 台・{total_elapsed:.1f} 秒・総 {frame} フレーム) ===\n"
                f"定常中央値 (3秒〜終了, {len(all_tot)} フレーム): "
                f"実効 FPS={med_fps:.1f} | 合計={med_tot:.2f} ms | "
                f"set_dof_positions(FK+Fabric)={med_pose:.2f} ms | "
                f"check_collisions_batch={med_col:.2f} ms | "
                f"app.update={med_upd:.2f} ms",
                flush=True,
            )
    finally:
        if view is not None:
            try:
                view.close()
            except Exception:
                pass
        app.close()
        shutil.rmtree(tmp_dir, ignore_errors=True)


if __name__ == "__main__":
    main()
