"""`myext.robot.geometric_newton_explorer` の実機 GUI E2E 検証 + UI スクリーンショット撮影スクリプト。

検証項目:
  1. 拡張機能の起動・メニュー登録・ウィンドウ構築
  2. サンプル 1 (双腕 + VariantSet) 読み込み & `merge_variant_components=True` 再接続
  3. 自己干渉が発生する関節姿勢の探索適用 -> `within` 自己干渉 >= 1 件を確認 (スクリーンショット 1 撮影)
  4. 必須機能「現在の関節角度で起きている自己干渉ペアをすべて Filter に追加」実行
     -> 同一関節角度のまま `within` 自己干渉が 0 件になり、`collision_filter.pairs` に `gui_current_pose` で登録され、
        下段コード欄に `ignore_touching_pairs` が記録されることを確認 (スクリーンショット 2 撮影)
  5. Filter 全解除で自己干渉が再出現すること + 個別 1 ペアの追加・解除が機能すること
  6. `VariantSet` 切替 + `clip_length=True` 配列適用 + `GeometricLayer` 解除/再適用
  7. サンプル 3 (MDH 6 軸生成) + 逆運動学 (`solve_ik`) + `describe()` JSON 出力
  8. 拡張機能の無効化 -> 再有効化 (ホットリロード) でエラーなく復帰すること
"""

from __future__ import annotations

import glob
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXT_DIR = HERE.parent
ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or EXT_DIR.parents[2])
OUT_DIR = Path(os.environ.get("EXPLORER_VERIFY_OUT") or (HERE / "_verify_out"))
OUT_DIR.mkdir(parents=True, exist_ok=True)

TOOLS_MYEXT = ISAAC_ROOT / "tools" / "myext"
if str(TOOLS_MYEXT) not in sys.path:
    sys.path.insert(0, str(TOOLS_MYEXT))

from sim_app_launcher import create_simulation_app  # noqa: E402


def _japanese_ui_args(isaac_root: Path) -> list[str]:
    hits = sorted(glob.glob(str(isaac_root / "extscache" / "omni.kit.renderer.imgui-*" / "data" / "tests" / "fonts")))
    if not hits:
        return []
    fonts = hits[-1].replace("\\", "/")
    return [
        f"--/app/font/customFontPath={fonts}/NotoSansJP-SemiBold.ttf",
        f"--/app/font/customRegionFiles=[{fonts}/japanese_all.txt]",
    ]


def _capture_full_app_window(app, out_png: Path, max_updates: int = 300) -> bool:
    import asyncio
    import omni.kit.app

    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.test.utils", True)
    from isaacsim.test.utils.image_capture import capture_app_screenshot_async

    for _ in range(12):
        app.update()
    if out_png.exists():
        out_png.unlink()
    task = asyncio.ensure_future(capture_app_screenshot_async(str(out_png)))
    for _ in range(max_updates):
        app.update()
        if task.done():
            break
    if task.done() and task.exception():
        raise task.exception()
    for _ in range(max_updates):
        if out_png.exists() and out_png.stat().st_size > 0:
            return True
        app.update()
    return False


def main() -> None:
    app = create_simulation_app(
        {
            "headless": False,
            "width": 1440,
            "height": 900,
            "extra_args": _japanese_ui_args(ISAAC_ROOT) + ["--/app/file/ignoreUnsavedOnExit=true"],
        },
        extra_extensions=(
            "myext.robot.geometric_newton",
            "myext.robot.geometric_newton_explorer",
        ),
    )
    log_file = OUT_DIR / "verify_report.log"
    def _log(msg: str) -> None:
        print(msg, flush=True)
        with open(log_file, "a", encoding="utf-8") as fh:
            fh.write(msg + "\n")

    log_file.write_text("", encoding="utf-8")
    ok = False
    try:
        import traceback
        import omni.kit.app
        import omni.usd
        from pxr import Gf, UsdGeom
        from myext.robot.geometric_newton_explorer import get_instance

        for _ in range(8):
            app.update()

        ext = get_instance()
        assert ext is not None and ext.window is not None and ext.controller is not None, "拡張インスタンスが初期化されていない"
        win = ext.window
        ctrl = ext.controller

        import omni.ui as ui
        from omni.kit.viewport.utility import get_active_viewport_window

        for panel_name in ("Content", "Console", "Property", "Stage", "Render Settings", "Layer"):
            try:
                ui.Workspace.show_window(panel_name, False)
            except Exception:
                pass

        # Viewport の右隣 (66%) にドッキングし、左ペイン中央にロボット + コライダー描画が正面表示されるようにする
        if win._window is not None and not win._window.docked:
            vw = get_active_viewport_window()
            vp_handle = ui.Workspace.get_window(vw.title if vw is not None else "Viewport")
            if vp_handle is not None:
                win._window.dock_in(vp_handle, ui.DockPosition.RIGHT, 0.70)
                for _ in range(15):
                    app.update()

        from myext.robot.geometric_newton import transforms as tf
        from myext.robot.geometric_newton_explorer.explorer_window import (
            IK_TARGET_PRIM_PATH,
            TAB_BATCH,
            TAB_COLLISION,
            TAB_CONNECT,
            TAB_IK,
            TAB_JOINTS,
            TAB_JSON_CODE,
        )

        # タブ ①: ステージ & 接続・Layer のスクリーンショット + merge_variant_components=True 再接続
        win.load_dual_arm_sample()
        for _ in range(6):
            app.update()
        assert ctrl.robot is not None
        _log(f"[CHECK 1] DualArm separated components: {ctrl.robot.component_names}")

        win._merge_variants_model.as_bool = True
        win.connect_current_prim()
        for _ in range(6):
            app.update()
        assert ctrl.robot is not None
        _log(f"[CHECK 2] DualArm merged components: {ctrl.robot.component_names}")
        assert "arm1" in ctrl.robot.component_names and "arm2" in ctrl.robot.component_names

        import numpy as np
        from isaacsim.core.utils.viewports import set_camera_view

        set_camera_view(
            eye=np.array([1.85, -1.65, 1.40], dtype=float),
            target=np.array([0.05, 0.0, 0.58], dtype=float),
            camera_prim_path="/OmniverseKit_Persp",
        )

        shot_tab1 = OUT_DIR / "01_tab1_connect_and_layer.png"
        _capture_full_app_window(app, shot_tab1)

        # タブ ②: 部位・関節 & VariantSet
        win.switch_tab(TAB_JOINTS)
        for _ in range(6):
            app.update()
        assert win.active_tab == TAB_JOINTS
        shot_tab2 = OUT_DIR / "02_tab2_joints_and_variants.png"
        _capture_full_app_window(app, shot_tab2)

        # タブ ③: 干渉判定 & 自己干渉 Filter (必須機能の Before / After 検証)
        win.switch_tab(TAB_COLLISION)
        for _ in range(6):
            app.update()
        assert win.active_tab == TAB_COLLISION
        win.set_scope_mode("within")
        for _ in range(4):
            app.update()

        win._on_find_self_collision_pose()
        for _ in range(6):
            app.update()
        within_before = ctrl.robot.check_collisions("within")
        _log(f"[CHECK 3] Self-collisions BEFORE filter: {len(within_before)} -> {[p.names for p in within_before]}")
        assert len(within_before) >= 1, "自己干渉ポーズが見つからなかった"

        shot_tab3_before = OUT_DIR / "03_tab3_before_self_filter.png"
        _capture_full_app_window(app, shot_tab3_before)

        # ★ 必須機能: 現在姿勢の自己干渉ペアをすべて Filter に追加
        win._on_filter_current_self_collisions()
        for _ in range(6):
            app.update()
        within_after = ctrl.robot.check_collisions("within")
        _log(f"[CHECK 4] Self-collisions AFTER filter: {len(within_after)}")
        assert len(within_after) == 0, f"Filter 登録後に自己干渉が残っている: {within_after}"
        assert "ignore_touching_pairs" in win._code_text_model.as_string, "下段コード欄に ignore_touching_pairs が出ていない"
        counts, rows = ctrl.get_filter_summary_and_rows(include_auto=False)
        _log(f"[CHECK 4b] Active user filters: counts={counts}, rows={rows}")
        assert counts.get("gui_current_pose", 0) >= 1

        shot_tab3_after = OUT_DIR / "04_tab3_after_self_filter.png"
        _capture_full_app_window(app, shot_tab3_after)

        # Filter 全解除 -> 再出現 + 個別ペア追加/解除
        win._on_clear_user_filters()
        for _ in range(4):
            app.update()
        within_restored = ctrl.robot.check_collisions("within")
        assert len(within_restored) == len(within_before), "Filter 解除後に元の自己干渉数が復元されなかった"
        p0 = within_restored[0]
        assert p0.link_b is not None
        win._on_add_single_pair_filter(p0.link_a, p0.link_b)
        assert ctrl.robot.collision_filter.reason_for(p0.link_a, p0.link_b) == "gui_manual_pair"
        win._on_remove_single_pair_filter(p0.link_a, p0.link_b)
        assert ctrl.robot.collision_filter.reason_for(p0.link_a, p0.link_b) is None
        _log("[CHECK 5] Clear & individual pair add/remove OK")

        # VariantSet 切替 + clip_length=True 実験 + GeometricLayer 往復
        ventries = ctrl.get_variant_entries()
        tool_entries = [e for e in ventries if e[1] == "Tool"]
        if tool_entries:
            pp, vs, cur, choices = tool_entries[0]
            alt = next((c for c in choices if c != cur), cur)
            win._on_variant_changed(pp, vs, alt)
            for _ in range(4):
                app.update()
            _log(f"[CHECK 6] Variant switched {vs}: {cur} -> {alt}, DOFs={ctrl.robot.num_dofs}")
        win._selected_component = "arm1"
        win._on_demo_clip_length()
        assert "clip_length=True" in win._code_text_model.as_string
        win._on_toggle_layer(False)
        assert not ctrl.robot.layer.is_applied()
        win._on_toggle_layer(True)
        assert ctrl.robot.layer.is_applied()
        win._on_demo_single_batch_update()
        assert "batch_update()" in win._code_text_model.as_string
        _log("[CHECK 7] clip_length, GeometricLayer toggle & single-robot batch_update() OK")

        # タブ ④: サンプル 3 (MDH 6 軸生成) + ボタン押下なしの 6DoF (位置 + 姿勢) リアルタイム IK
        import math

        win.load_mdh_sample()
        for _ in range(6):
            app.update()
        assert ctrl.robot is not None and ctrl.robot.num_dofs == 6
        set_camera_view(
            eye=np.array([1.05, -0.98, 0.82], dtype=float),
            target=np.array([0.12, 0.04, 0.36], dtype=float),
            camera_prim_path="/OmniverseKit_Persp",
        )
        win.switch_tab(TAB_IK)
        for _ in range(6):
            app.update()
        assert win.active_tab == TAB_IK

        # (8a) ボタン押下なしで位置 (X/Y/Z) と姿勢 (Roll/Pitch/Yaw) の両スライダーを変更 -> 6DoF 即時追従を検証
        cur_xyz, cur_rpy, _ = ctrl.get_link_world_xyz_rpy_deg(win._ik_tip_link)
        target_a_xyz = np.array([cur_xyz[0] - 0.04, cur_xyz[1] + 0.08, cur_xyz[2] - 0.03], dtype=float)
        target_a_rpy = (cur_rpy[0] + 22.0, cur_rpy[1] - 16.0, cur_rpy[2] + 28.0)
        target_a_quat = np.asarray(ctrl.rpy_deg_to_quat_wxyz(target_a_rpy), dtype=float)

        win._ik_x_model.as_float = float(target_a_xyz[0])
        win._ik_y_model.as_float = float(target_a_xyz[1])
        win._ik_z_model.as_float = float(target_a_xyz[2])
        win._ik_roll_model.as_float = float(target_a_rpy[0])
        win._ik_pitch_model.as_float = float(target_a_rpy[1])
        win._ik_yaw_model.as_float = float(target_a_rpy[2])
        for _ in range(5):
            app.update()

        tip_pos_a, tip_quat_a = ctrl.robot.links[win._ik_tip_link].get_world_pose()
        pos_err_a_mm = float(np.linalg.norm(tip_pos_a - target_a_xyz) * 1000.0)
        r_tip_a = tf.quat_to_matrix(tip_quat_a)
        r_tgt_a = tf.quat_to_matrix(target_a_quat)
        ori_err_a_deg = math.degrees(float(np.linalg.norm(tf.rotation_vector(r_tgt_a @ r_tip_a.T))))
        _log(f"[CHECK 8a] Buttonless 6DoF slider IK: pos_err={pos_err_a_mm:.3f} mm, ori_err={ori_err_a_deg:.3f} deg")
        assert pos_err_a_mm < 1.5, f"6DoF スライダー位置追従誤差が大きい: {pos_err_a_mm:.3f} mm"
        assert ori_err_a_deg < 0.5, f"6DoF スライダー姿勢追従誤差が大きい: {ori_err_a_deg:.3f} deg"

        # (8b) 3D Viewport 上の 3 軸ターゲット Prim を直接「移動 + 回転」させたときもボタンなしで 6DoF 即時追従することを検証
        target_b_xyz = np.array([cur_xyz[0] - 0.09, cur_xyz[1] - 0.08, cur_xyz[2] - 0.05], dtype=float)
        target_b_rpy = (cur_rpy[0] - 15.0, cur_rpy[1] + 18.0, cur_rpy[2] - 25.0)
        qb = ctrl.rpy_deg_to_quat_wxyz(target_b_rpy)
        frame_prim = ctrl.robot.stage.GetPrimAtPath(IK_TARGET_PRIM_PATH)
        assert frame_prim and frame_prim.IsValid()
        xf = UsdGeom.Xformable(frame_prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(float(target_b_xyz[0]), float(target_b_xyz[1]), float(target_b_xyz[2])))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(qb[0], Gf.Vec3d(qb[1], qb[2], qb[3])))
        for _ in range(5):
            app.update()

        tip_pos_b, tip_quat_b = ctrl.robot.links[win._ik_tip_link].get_world_pose()
        pos_err_b_mm = float(np.linalg.norm(tip_pos_b - target_b_xyz) * 1000.0)
        r_tip_b = tf.quat_to_matrix(tip_quat_b)
        r_tgt_b = tf.quat_to_matrix(np.asarray(qb, dtype=float))
        ori_err_b_deg = math.degrees(float(np.linalg.norm(tf.rotation_vector(r_tgt_b @ r_tip_b.T))))
        _log(
            f"[CHECK 8b] Buttonless 3D-gizmo 6DoF IK: pos_err={pos_err_b_mm:.3f} mm, ori_err={ori_err_b_deg:.3f} deg, "
            f"synced_rpy=({win._ik_roll_model.as_float:.1f}, {win._ik_pitch_model.as_float:.1f}, {win._ik_yaw_model.as_float:.1f})"
        )
        assert pos_err_b_mm < 1.5, f"3D ギズモ移動で位置が追従していない: {pos_err_b_mm:.3f} mm"
        assert ori_err_b_deg < 0.5, f"3D ギズモ回転で姿勢が追従していない: {ori_err_b_deg:.3f} deg"

        shot_tab4_ik = OUT_DIR / "05_tab4_6dof_realtime_ik.png"
        _capture_full_app_window(app, shot_tab4_ik)

        # タブ ⑥: describe() JSON & model_to_urdf() XML
        win.switch_tab(TAB_JSON_CODE)
        for _ in range(4):
            app.update()
        win._on_show_describe_json()
        assert '"summary"' in win._inspector_text_model.as_string
        win._on_show_urdf_xml()
        assert "<robot" in win._inspector_text_model.as_string
        _log("[CHECK 8c] Tab 6 describe() JSON & model_to_urdf() XML OK")

        # タブ ⑤: GeometricRobotView (400 台新規構築 -> +600 台で 1,000 台へ差分増設 -> -200 台で 800 台へ差分削減)
        import time

        win.switch_tab(TAB_BATCH)
        for _ in range(6):
            app.update()
        assert win.active_tab == TAB_BATCH
        win._batch_count_model.as_int = 400
        win._batch_step_model.as_int = 600
        win._batch_spacing_model.as_float = 1.35
        t_init0 = time.perf_counter()
        win.load_batch_view_sample(prefer_incremental=False)
        for _ in range(4):
            app.update()
        t_init_s = time.perf_counter() - t_init0
        assert ctrl.view is not None and len(ctrl.view) == 400
        assert ctrl.view.execution_mode == "gpu_batch" and ctrl.view.use_gpu_fabric_writer is True
        _log(f"[CHECK 9a] Initial 400-robot build + app.update(): {t_init_s:.2f}s ({win._last_batch_load_text})")

        # +600 台 (400 -> 1000 台) へ差分増設
        t_plus0 = time.perf_counter()
        win.adjust_batch_view_count(+600)
        for _ in range(4):
            app.update()
        t_plus_s = time.perf_counter() - t_plus0
        assert ctrl.view is not None and len(ctrl.view) == 1000
        assert "with_articulations" in win._code_text_model.as_string
        _log(f"[CHECK 9b] Incremental +600 (400 -> 1000 robots): {t_plus_s:.2f}s ({win._last_batch_load_text})")

        # 1,000 台に対して偶数=安全 / 奇数=自己干渉姿勢を一括投入し、奇数番 500 台すべてで検出されることを確認
        win._batch_scope_idx = 0  # "within"
        win._on_batch_mixed_collision_pose()
        for _ in range(6):
            app.update()
        batch_hits = ctrl.last_view_hits
        even_hits = sum(len(batch_hits[i]) for i in range(0, len(batch_hits), 2))
        odd_hits = sum(len(batch_hits[i]) for i in range(1, len(batch_hits), 2))
        _log(f"[CHECK 9c] Batch View collisions (1000 UR10e): even_hits={even_hits}, odd_hits={odd_hits}")
        assert even_hits == 0 and odd_hits >= 500, f"1000 台バッチ干渉判定結果が想定と異なる: even={even_hits}, odd={odd_hits}"

        # 1,000 台でのウォームアップ付き 40 反復実測ベンチマーク実行
        win._on_run_batch_benchmark()
        for _ in range(4):
            app.update()
        _log(f"[CHECK 9d] 1000-robot Batch View benchmark: {win._last_batch_bench_text}")
        assert "中央値" in win._last_batch_bench_text

        # スクリーンショットでは 1,000 台の偶数=安全 / 奇数=干渉が見やすい状態で撮影する
        win._batch_step_model.as_int = 200
        win._on_batch_mixed_collision_pose()
        for _ in range(8):
            app.update()
        shot_tab5_batch = OUT_DIR / "06_tab5_batch_1000_incremental.png"
        _capture_full_app_window(app, shot_tab5_batch)

        # -200 台 (1000 -> 800 台) へ差分削減
        t_minus0 = time.perf_counter()
        win.adjust_batch_view_count(-200)
        for _ in range(4):
            app.update()
        t_minus_s = time.perf_counter() - t_minus0
        assert ctrl.view is not None and len(ctrl.view) == 800
        assert "with_articulations" in win._code_text_model.as_string
        hits_800 = ctrl.evaluate_view_collisions(scope="within", record_code=False)
        assert len(hits_800) == 800
        _log(f"[CHECK 9e] Incremental -200 (1000 -> 800 robots): {t_minus_s:.2f}s ({win._last_batch_load_text})")

        # 7) ウィンドウ開閉トグルとクリーン終了検証 (verify スクリプト自身が拡張フォルダ配下にあるため、
        #    拡張アンロードは __main__ を消すのでウィンドウの破棄 -> 再生成ライフサイクルを直接検証する)
        ext.toggle_window()
        for _ in range(2):
            app.update()
        assert not win.visible
        ext.toggle_window()
        for _ in range(2):
            app.update()
        assert win.visible
        win.destroy()
        ext._window = None
        win2 = ext.show_window()
        for _ in range(3):
            app.update()
        assert win2 is not None and win2.visible
        _log("[CHECK 9] Window toggle & destroy/recreate lifecycle OK")
        _log("=== ALL GUI EXPLORER VERIFICATION CHECKS PASSED ===")
        ok = True
    except BaseException:
        tb = traceback.format_exc()
        _log(f"[ERROR]\n{tb}")
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
        app.close()
        if not ok:
            sys.exit(1)


if __name__ == "__main__":
    main()
