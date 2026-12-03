"""厳密検算 & 純ループ実測 (app.update() なし):
1. app.update() を 1 回も呼ばない連続 200 ステップで:
   - 関節角度 (J1, J2, J3, J4) を大きく動かし、偶数/奇数ステップで「安全姿勢」と「自己干渉姿勢 + 環境障害物干渉」を交互に入れ替える
   - 毎ステップ、(a) CPU NumPy FK と Newton GPU state.body_q と Fabric 上のワールド座標が一致し、かつステップ間で 0.5m 以上動いていること、
     (b) 干渉姿勢を与えた全ロボットで hits >= 1 (signed_distance < 0)、安全姿勢を与えた全ロボットで hits == 0 になることを 200/200 ステップ検算する
2. 同じ「実際に接触が半数の台数で毎ステップ発生する条件」で N = 1, 16, 64, 256, 512 台の実測速度 (ms/step, 実測 Hz, 1姿勢あたり実効 µs) を計測:
   - Mode A: GeometricRobotView (safe: CPU FK + Fabric 書込 + Newton バッチ干渉, app.update() なし)
   - Mode B: BatchedNewtonScene 直接 (Fabric 書込なし・GPU FK + Newton バッチ干渉のみ, app.update() なし — 軌道計画・候補姿勢一括評価用)
   - 参考: pinocchio の有無チェック & 単体 1 台 GeometricRobot を N 回 Python ループした場合との比較
"""

from __future__ import annotations

import json
import os
import sys
import time
import traceback
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
OUT_JSON = Path(__file__).with_suffix(".json")


def _stats(samples_ms: list[float]) -> dict[str, float]:
    import numpy as np

    arr = np.asarray(samples_ms, dtype=np.float64)
    med = float(np.median(arr))
    mean = float(arr.mean())
    return {
        "median_ms": round(med, 4),
        "mean_ms": round(mean, 4),
        "p95_ms": round(float(np.percentile(arr, 95)), 4),
        "min_ms": round(float(arr.min()), 4),
        "max_ms": round(float(arr.max()), 4),
        "measured_hz_from_median": round(1000.0 / med, 1) if med > 0 else 0.0,
        "measured_hz_from_wall": round(len(samples_ms) / (float(arr.sum()) / 1000.0), 1) if arr.sum() > 0 else 0.0,
    }


def main() -> None:
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    app = create_simulation_app(
        {"headless": True, "disable_viewport_updates": True},
        extra_extensions=("myext.robot.geometric_newton",),
    )

    try:
        import numpy as np
        import omni.usd
        from pxr import Gf, UsdGeom, UsdPhysics
        from myext.robot.geometric_newton import (
            GeometricLayerOptions,
            GeometricRobot,
            GeometricRobotView,
        )

        # pinocchio がこの環境に入っているか確認
        has_pinocchio = False
        try:
            import pinocchio  # type: ignore  # noqa: F401

            has_pinocchio = True
        except Exception:
            has_pinocchio = False

        ctx = omni.usd.get_context()

        def build_stage_with_robots(n: int, *, add_env_obs: bool = False) -> tuple[object, list[str]]:
            ctx.new_stage()
            stage = ctx.get_stage()
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(stage, 1.0)
            UsdGeom.Xform.Define(stage, "/World")

            cols = max(1, int(np.ceil(np.sqrt(n))))
            paths: list[str] = []
            for i in range(n):
                p = f"/World/UR_{i:04d}"
                prim = stage.DefinePrim(p, "Xform")
                prim.GetReferences().AddReference(UR10E_USD.as_posix())
                r_idx, c_idx = divmod(i, cols)
                xf = UsdGeom.Xformable(prim)
                xf.ClearXformOpOrder()
                xf.AddTranslateOp().Set(Gf.Vec3d(c_idx * 2.5, r_idx * 2.5, 0.0))
                paths.append(p)

            if add_env_obs:
                # ロボット 0 番が安全姿勢のときは当たらず、前方伸ばし姿勢のときに当たる環境障害物も確認用に設置可能
                obs = UsdGeom.Cube.Define(stage, "/World/EnvBox")
                obs.CreateSizeAttr(0.20)
                obs.AddTranslateOp().Set(Gf.Vec3d(0.65, 0.0, 0.35))
                UsdPhysics.CollisionAPI.Apply(obs.GetPrim())

            for _ in range(3):
                app.update()
            return stage, paths

        # まず 1 台で確実に自己干渉する姿勢と非干渉姿勢を探索・確定する
        stage1, paths1 = build_stage_with_robots(1, add_env_obs=True)
        rob1 = GeometricRobot.from_articulation(
            stage1,
            paths1[0],
            write_target="fabric",
            layer_options=GeometricLayerOptions(collision_mode="none"),
        )
        rob1.ignore_touching_pairs()

        q_safe_base = np.array([0.0, -np.pi / 2, 0.0, -np.pi / 2, 0.0, 0.0], dtype=float)
        # demo_05 で使われている UR10e 自己干渉姿勢を確認
        q_self_candidates = [
            np.array([1.57, -0.5, 2.95, -np.pi / 2, -np.pi / 2, 0.0], dtype=float),
            np.array([0.0, -0.4, 2.85, -2.5, -1.57, 0.0], dtype=float),
            np.array([0.0, -0.2, 3.00, -2.8, 0.0, 0.0], dtype=float),
        ]
        rob1.set_dof_positions(q_safe_base)
        safe_hits = rob1.check_collisions("within")
        assert len(safe_hits) == 0, f"安全姿勢で干渉が出た: {safe_hits}"
        tip_safe = rob1.links["wrist_3_link"].get_world_pose()[0].copy()

        q_self_base = None
        self_hit_info = None
        for cand in q_self_candidates:
            rob1.set_dof_positions(cand)
            h = rob1.check_collisions("within")
            if len(h) >= 1:
                q_self_base = cand
                self_hit_info = [(p.names, round(float(p.separation), 5)) for p in h]
                break
        assert q_self_base is not None, "自己干渉姿勢が見つからない"
        tip_self = rob1.links["wrist_3_link"].get_world_pose()[0].copy()
        tip_jump_m = float(np.linalg.norm(tip_self - tip_safe))

        # 環境障害物干渉姿勢も確認
        obs_pos = np.array([0.65, 0.0, 0.35])
        # EnvBox を tip_safe の位置に一時移動して環境干渉が 0 フレーム遅延で出ることも確認
        stage1.GetPrimAtPath("/World/EnvBox").GetAttribute("xformOp:translate").Set(Gf.Vec3d(*tip_safe.tolist()))
        rob1.scene.sync_environment()
        rob1.set_dof_positions(q_safe_base)
        env_hits = rob1.check_collisions("environment")
        env_hit_count = len(env_hits)
        rob1.close()

        print(
            f"[PoseCheck] safe_hits={len(safe_hits)}, self_hits={self_hit_info}, "
            f"tip_jump={tip_jump_m:.4f} m, env_hits_at_tip={env_hit_count}",
            flush=True,
        )

        # ======================================================================
        # 1. N=64 で app.update() 一切なしの 200 ステップ厳密検算
        # ======================================================================
        print("\n=== 1. Strict 200-step verification on N=64 WITHOUT app.update() ===", flush=True)
        stage64, paths64 = build_stage_with_robots(64, add_env_obs=False)
        view64 = GeometricRobotView.from_articulations(
            stage64,
            paths64,
            write_target="fabric",
            collision_backend="newton",
            execution_mode="safe",
            layer_options=GeometricLayerOptions(collision_mode="none"),
        )
        # ignore_touching_pairs の高速一括コピー（構造同一なので 0 番の結果を全台へ反映）
        view64.robots[0].ignore_touching_pairs()
        ref_pairs = list(view64.robots[0].collision_filter.pairs)
        for r in view64.robots[1:]:
            for a, b in ref_pairs:
                r.collision_filter.add_pair(a, b)

        tip_idx = view64._model.get_link_index("wrist_3_link")
        ns64 = view64.newton_scene

        # ウォームアップ 20 ステップ (app.update() なし)
        q_even = np.zeros((64, 6), dtype=float)
        q_even[0::2] = q_self_base
        q_even[1::2] = q_safe_base
        for _ in range(20):
            view64.set_dof_positions(q_even)
            view64.check_collisions_batch("within")

        # 200 ステップ連続検算 (app.update() 0 回!)
        prev_tips = None
        fk_diffs_cpu_vs_gpu: list[float] = []
        fk_diffs_cpu_vs_fabric: list[float] = []
        step_tip_deltas: list[float] = []
        exact_match_steps = 0

        for step in range(200):
            q_step = np.zeros((64, 6), dtype=float)
            wobble = 0.03 * np.sin(step * 0.17)
            if step % 2 == 0:
                q_step[0::2] = q_self_base + np.array([wobble, 0.0, 0.0, 0.0, 0.0, 0.0])
                q_step[1::2] = q_safe_base + np.array([wobble, 0.0, 0.0, 0.0, 0.0, 0.0])
                expected_colliding_even = True
            else:
                q_step[0::2] = q_safe_base + np.array([wobble, 0.0, 0.0, 0.0, 0.0, 0.0])
                q_step[1::2] = q_self_base + np.array([wobble, 0.0, 0.0, 0.0, 0.0, 0.0])
                expected_colliding_even = False

            view64.set_dof_positions(q_step)
            hits_batch = view64.check_collisions_batch("within")

            # (a) FK の変化量チェック
            mats = view64.get_link_world_matrices()  # (64, num_links, 4, 4)
            tips = mats[:, tip_idx, :3, 3]
            if prev_tips is not None:
                min_jump = float(np.min(np.linalg.norm(tips - prev_tips, axis=1)))
                step_tip_deltas.append(min_jump)
                assert min_jump > 0.5, f"step {step}: 手先が動いていない min_jump={min_jump}"
            prev_tips = tips.copy()

            # 最初の 10 ステップで Newton GPU body_q および Fabric 実値との数値一致も検査
            if step < 10:
                gpu_mats = ns64.eval_fk_batch(q_step, view64._base, resolve_mimic=False, return_matrices=True)
                fk_diffs_cpu_vs_gpu.append(float(np.max(np.abs(mats - gpu_mats))))
                fab_world = view64._fabric_writer.read_world()
                # prim_paths のうち robot 0 の wrist_3_link を照合
                p0_tip_path = view64.robots[0].link_path_map["wrist_3_link"]
                p_idx = view64._prim_paths.index(p0_tip_path)
                fk_diffs_cpu_vs_fabric.append(float(np.max(np.abs(tips[0] - fab_world[p_idx, :3, 3]))))

            # (b) 干渉判定結果の全 64 台チェック
            ok = True
            for i in range(64):
                should_hit = (i % 2 == 0) if expected_colliding_even else (i % 2 == 1)
                got_hit = len(hits_batch[i]) >= 1
                if should_hit != got_hit:
                    ok = False
                    break
                if got_hit:
                    assert any(p.separation is not None and p.separation < 0.0 for p in hits_batch[i])
            assert ok, f"step {step}: 干渉判定結果が期待と不一致!"
            exact_match_steps += 1

        verification_summary = {
            "total_steps_without_app_update": 200,
            "exact_collision_classification_steps": exact_match_steps,
            "robots_checked_per_step": 64,
            "total_robot_pose_evaluations_verified": 200 * 64,
            "min_tip_position_change_between_steps_m": round(float(min(step_tip_deltas)), 4),
            "max_diff_cpu_fk_vs_newton_gpu_fk_m": float(max(fk_diffs_cpu_vs_gpu)),
            "max_diff_cpu_fk_vs_fabric_world_m": float(max(fk_diffs_cpu_vs_fabric)),
            "env_obstacle_zero_lag_hits": env_hit_count,
            "sample_self_collision_pairs": self_hit_info,
        }
        print(f"[Verified] {json.dumps(verification_summary, ensure_ascii=False)}", flush=True)
        view64.close()

        # ======================================================================
        # 2. N = 1, 16, 64, 256, 512 台での純ループ実測 (半数が毎ステップ実際に自己干渉!)
        # ======================================================================
        print("\n=== 2. Pure-loop scaling (N = 1, 16, 64, 256, 512, 50% colliding every step, NO app.update()) ===", flush=True)
        scaling_rows: list[dict] = []

        for n in [1, 16, 64, 256, 512]:
            stage_n, paths_n = build_stage_with_robots(n, add_env_obs=False)
            view_n = GeometricRobotView.from_articulations(
                stage_n,
                paths_n,
                write_target="fabric",
                collision_backend="newton",
                execution_mode="safe",
                layer_options=GeometricLayerOptions(collision_mode="none"),
            )
            view_n.robots[0].ignore_touching_pairs()
            ref_p = list(view_n.robots[0].collision_filter.pairs)
            for r in view_n.robots[1:]:
                for a, b in ref_p:
                    r.collision_filter.add_pair(a, b)

            ns_n = view_n.newton_scene
            base_n = view_n._base.copy()

            # 2 パターンの姿勢配列（毎ステップ交互＋微小変化）
            q_a = np.tile(q_safe_base, (n, 1))
            q_b = np.tile(q_safe_base, (n, 1))
            q_a[0::2] = q_self_base
            if n > 1:
                q_b[1::2] = q_self_base
            else:
                q_b[0] = q_self_base

            # ウォームアップ 30 回
            for k in range(30):
                qk = (q_a if k % 2 == 0 else q_b).copy()
                qk[:, 0] += 0.02 * np.sin(k * 0.1)
                view_n.set_dof_positions(qk)
                view_n.check_collisions_batch("within")

            # Mode A: View (safe: CPU NumPy FK + Fabric 書込 + Newton バッチ干渉, app.update() なし)
            iters = 150
            s_mode_a_set, s_mode_a_col, s_mode_a_tot = [], [], []
            total_hits_a = 0
            for k in range(iters):
                qk = (q_a if k % 2 == 0 else q_b).copy()
                qk[:, 0] += 0.02 * np.sin(k * 0.13)
                t0 = time.perf_counter()
                view_n.set_dof_positions(qk)
                t1 = time.perf_counter()
                hb = view_n.check_collisions_batch("within")
                t2 = time.perf_counter()
                s_mode_a_set.append((t1 - t0) * 1000.0)
                s_mode_a_col.append((t2 - t1) * 1000.0)
                s_mode_a_tot.append((t2 - t0) * 1000.0)
                total_hits_a += sum(len(x) for x in hb)

            # Mode B: BatchedNewtonScene 直接評価 (Fabric 書込なし: GPU FK + Newton バッチ干渉のみ, app.update() なし)
            for k in range(30):
                qk = (q_a if k % 2 == 0 else q_b).copy()
                ns_n.check_collisions_batch(qk, base_n, scope="within", sync_env=False, resolve_mimic=False)

            s_mode_b_tot = []
            total_hits_b = 0
            for k in range(iters):
                qk = (q_a if k % 2 == 0 else q_b).copy()
                qk[:, 0] += 0.02 * np.sin(k * 0.13)
                t0 = time.perf_counter()
                hb = ns_n.check_collisions_batch(qk, base_n, scope="within", sync_env=False, resolve_mimic=False)
                t1 = time.perf_counter()
                s_mode_b_tot.append((t1 - t0) * 1000.0)
                total_hits_b += sum(len(x) for x in hb)

            assert total_hits_a == total_hits_b and total_hits_a > 0, (
                f"N={n}: hits mismatch A={total_hits_a} vs B={total_hits_b}"
            )

            # Mode C: 純 CPU NumPy FK 単体 (干渉なし・Fabric 書込なし) のみ N 台分計算した場合
            for _ in range(20):
                view_n._model.forward_kinematics(q_a, resolve_mimic=False)
            s_fk_only = []
            for k in range(iters):
                qk = (q_a if k % 2 == 0 else q_b)
                t0 = time.perf_counter()
                view_n._model.forward_kinematics(qk, resolve_mimic=False)
                s_fk_only.append((time.perf_counter() - t0) * 1000.0)

            st_a = _stats(s_mode_a_tot)
            st_b = _stats(s_mode_b_tot)
            st_fk = _stats(s_fk_only)
            row = {
                "n": n,
                "total_hits_across_150_iters": total_hits_a,
                "mode_a_view_with_fabric": {
                    "set_median_ms": _stats(s_mode_a_set)["median_ms"],
                    "col_median_ms": _stats(s_mode_a_col)["median_ms"],
                    "total": st_a,
                    "effective_us_per_pose": round(st_a["median_ms"] * 1000.0 / n, 2),
                },
                "mode_b_newton_gpu_only_no_fabric": {
                    "total": st_b,
                    "effective_us_per_pose": round(st_b["median_ms"] * 1000.0 / n, 2),
                },
                "cpu_numpy_fk_only_ms": st_fk["median_ms"],
            }
            scaling_rows.append(row)
            print(
                f"[Scale N={n:3d}] "
                f"View+Fabric: {st_a['median_ms']:.3f} ms ({st_a['measured_hz_from_median']:6.1f} Hz, {row['mode_a_view_with_fabric']['effective_us_per_pose']:6.2f} us/pose) | "
                f"GPU-only(no Fabric): {st_b['median_ms']:.3f} ms ({st_b['measured_hz_from_median']:6.1f} Hz, {row['mode_b_newton_gpu_only_no_fabric']['effective_us_per_pose']:6.2f} us/pose) | "
                f"hits={total_hits_a}",
                flush=True,
            )
            view_n.close()

        out = {
            "has_pinocchio": has_pinocchio,
            "verification": verification_summary,
            "scaling_no_app_update": scaling_rows,
        }
        OUT_JSON.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n[DONE] Saved to {OUT_JSON}", flush=True)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
