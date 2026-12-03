"""Demo 09: GeometricRobot と PhysX 動的プリムの一方的な押し出し比較デモ（3 構成の並列実演）。

比較する 3 つのレーン（同じ UR10e・同じスイング軌道を同時再生、起動時から Show By Type > Physics > Colliders > All 有効）:
  1. 奥レーン   (黄色プレート): オプション 1 — 全体 `collision_mode="kinematic"`
                                全身のリンクに PhysX コライダー枠が表示され、赤球（前腕軌道）も青球（先端軌道）も両方弾き飛ばす。
  2. 中央レーン (紫色プレート): オプション 2A — `collision_mode="none"` + 上位 Sublayer で先端リンクの「元コライダー」のみ有効化
                                先端フランジだけに PhysX コライダー枠が表示され、前腕は赤球をすり抜け、先端だけが青球を弾き飛ばす。
  3. 手前レーン (白色プレート): オプション 2B — `collision_mode="none"` + 上位 Sublayer で先端リンクの子に「専用球コライダー」を追加
                                先端の追加球 1 個だけに PhysX コライダー枠が表示され、前腕は赤球をすり抜け、先端球だけが青球を弾き飛ばす。

なぜ本デモでは `write_target="both"` を既定にするか:
  PhysX 物理エンジン内部のキネマティック剛体は `write_target="fabric"` だけでも動いてボールを弾き飛ばすが、
  ビューポートの `Show By Type > Physics > Colliders` (`omni.physx.ui` の `DebugVisualization.cpp`) は
  `/physics/fabricEnabled=false` の環境では USD 上の Transform (`UsdGeomXformCache`) を読んで枠線を描画する。
  `write_target="both"` にして USD Sublayer 側も毎フレーム更新することで、緑色のコライダー枠線もロボットと一体で動く。

実行方法:
  C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\demo\\demo_09_tip_kinematic_physx_push.py --no-ros-env
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"

CYCLE_FRAMES = 210
WAIT_START_FRAMES = 25
SWING_END_FRAME = 80

# Show By Type > Physics > Colliders が参照する正式な carb.settings キー (0=None, 1=Selected, 2=All)
SETTING_DISPLAY_COLLIDERS = "/persistent/physics/visualizationDisplayColliders"


def _japanese_ui_args(install_root: Path = ISAAC_ROOT) -> list[str]:
    """Standalone SimulationApp (omni.ui) で日本語が '?' に文字化けしないよう同梱 Noto Sans JP を設定する。"""
    hits = sorted(
        glob.glob(str(install_root / "extscache" / "omni.kit.renderer.imgui-*" / "data" / "tests" / "fonts"))
    )
    if not hits:
        return []
    fonts = hits[-1].replace("\\", "/")
    return [
        f"--/app/font/customFontPath={fonts}/NotoSansJP-SemiBold.ttf",
        f"--/app/font/customRegionFiles=[{fonts}/japanese_all.txt]",
    ]


def _make_colored_prim_color(prim, rgb: tuple[float, float, float]) -> None:
    from pxr import Gf, UsdGeom

    UsdGeom.Gprim(prim).CreateDisplayColorAttr().Set([Gf.Vec3f(*rgb)])


def _compute_reference_targets(stage) -> tuple:
    """仮の UR10e から、q0=0.20 rad 通過時点の「前腕中央」と「先端リンク」のローカル座標オフセットを取得する。"""
    from pxr import Sdf
    from myext.robot.geometric_newton import GeometricRobot

    tmp_path = "/World/_ProbeUR10e"
    prim = stage.DefinePrim(tmp_path, "Xform")
    prim.GetReferences().AddReference(UR10E_USD.as_posix())
    robot = GeometricRobot.from_articulation(stage, tmp_path)
    robot.set_dof_positions([0.20, -0.35, 0.35, 0.0, 0.0, 0.0])
    forearm_pos = 0.5 * (
        robot.links["forearm_link"].get_world_matrix()[:3, 3]
        + robot.links["wrist_2_link"].get_world_matrix()[:3, 3]
    )
    tip_pos = robot.links["wrist_3_link"].get_world_matrix()[:3, 3].copy()
    robot.close()
    stage.RemovePrim(Sdf.Path(tmp_path))
    return forearm_pos, tip_pos


def _build_scene(stage):
    import numpy as np
    from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")

    # PhysX シーン設定 (60 Hz, 重力あり)
    ps = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    ps.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    ps.CreateGravityMagnitudeAttr().Set(9.81)
    px = PhysxSchema.PhysxSceneAPI.Apply(ps.GetPrim())
    px.CreateTimeStepsPerSecondAttr().Set(60)
    px.CreateEnableGPUDynamicsAttr().Set(False)
    px.CreateBroadphaseTypeAttr().Set("MBP")

    # 照明
    UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(2200.0)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(-48.0, 28.0, 0.0))

    # 広い床 (暗いチャコールグレーにして、黄色・紫色・白色のレーンと緑色のコライダー枠線が映えるようにする)
    floor_xf = UsdGeom.Xform.Define(stage, "/World/Floor")
    UsdGeom.Xformable(floor_xf.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0.5, 0.0, -0.04))
    floor_cube = UsdGeom.Cube.Define(stage, "/World/Floor/Geom")
    floor_cube.CreateSizeAttr().Set(2.0)
    UsdGeom.Xformable(floor_cube.GetPrim()).AddScaleOp().Set(Gf.Vec3f(4.5, 4.5, 0.04))
    _make_colored_prim_color(floor_cube.GetPrim(), (0.14, 0.15, 0.18))
    UsdPhysics.CollisionAPI.Apply(floor_cube.GetPrim())

    forearm_local, tip_local = _compute_reference_targets(stage)

    # 3 レーンは色相も明度も大きく離れた「黄色・紫色・白色」に分け、赤球・青球・緑コライダー枠とも重ならないようにする
    lanes = [
        {
            "id": "Lane1_AllKinematic",
            "short": "黄色レーン (全体 kinematic)",
            "label": "奥 [黄色]: 全体 kinematic (全身にコライダー枠)",
            "y": 1.65,
            "plate_rgb": (0.92, 0.74, 0.08),
            "mode": "all_kinematic",
        },
        {
            "id": "Lane2_TipOrigCollider",
            "short": "紫色レーン (先端・元コライダー)",
            "label": "中央 [紫色]: 先端のみ kinematic (元の手先コライダー)",
            "y": 0.0,
            "plate_rgb": (0.62, 0.20, 0.88),
            "mode": "tip_orig",
        },
        {
            "id": "Lane3_TipCustomSphere",
            "short": "白色レーン (先端・追加球)",
            "label": "手前 [白色]: 先端のみ kinematic (専用の球コライダー追加)",
            "y": -1.65,
            "plate_rgb": (0.88, 0.89, 0.92),
            "mode": "tip_sphere",
        },
    ]

    mount_z = 0.10
    ball_radius = 0.05
    ball_paths: list[str] = []
    ball_init_positions: list[np.ndarray] = []

    for lane in lanes:
        lid = lane["id"]
        ly = lane["y"]
        root_xf_path = f"/World/{lid}"
        UsdGeom.Xform.Define(stage, root_xf_path)

        # レーン識別の色プレート (床面装飾、Collision なし)
        plate = UsdGeom.Cube.Define(stage, f"{root_xf_path}/LanePlate")
        plate.CreateSizeAttr().Set(2.0)
        p_xf = UsdGeom.Xformable(plate.GetPrim())
        p_xf.AddTranslateOp().Set(Gf.Vec3d(0.45, ly, 0.002))
        p_xf.AddScaleOp().Set(Gf.Vec3f(0.85, 0.62, 0.002))
        _make_colored_prim_color(plate.GetPrim(), lane["plate_rgb"])

        # ロボット台座と UR10e 参照
        mount = UsdGeom.Xform.Define(stage, f"{root_xf_path}/Mount")
        UsdGeom.Xformable(mount.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0.0, ly, mount_z))
        base_ped = UsdGeom.Cylinder.Define(stage, f"{root_xf_path}/BasePedestal")
        base_ped.CreateRadiusAttr().Set(0.09)
        base_ped.CreateHeightAttr().Set(mount_z)
        UsdGeom.Xformable(base_ped.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0.0, ly, mount_z * 0.5))
        _make_colored_prim_color(base_ped.GetPrim(), lane["plate_rgb"])

        rob_path = f"{root_xf_path}/Mount/UR10e"
        rob_prim = stage.DefinePrim(rob_path, "Xform")
        rob_prim.GetReferences().AddReference(UR10E_USD.as_posix())
        lane["robot_path"] = rob_path

        # 前腕軌道上は「赤球」、先端軌道上は「青球」 (PhysX の緑色コライダー枠と重なっても見分けやすい色にする)
        for b_kind, local_pt, rgb in (
            ("ForearmBall", forearm_local, (0.95, 0.18, 0.18)),
            ("TipBall", tip_local, (0.14, 0.45, 1.00)),
        ):
            bx = float(local_pt[0])
            by = float(local_pt[1] + ly)
            bz = float(local_pt[2] + mount_z)
            top_z = bz - ball_radius
            ped_h = max(0.02, top_z)

            ped_xf = UsdGeom.Xform.Define(stage, f"{root_xf_path}/{b_kind}_Stand")
            UsdGeom.Xformable(ped_xf.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(bx, by, top_z - ped_h * 0.5))
            ped_geom = UsdGeom.Cylinder.Define(stage, f"{root_xf_path}/{b_kind}_Stand/Pole")
            ped_geom.CreateRadiusAttr().Set(0.014)
            ped_geom.CreateHeightAttr().Set(ped_h)
            _make_colored_prim_color(ped_geom.GetPrim(), (0.45, 0.48, 0.54))
            UsdPhysics.CollisionAPI.Apply(ped_geom.GetPrim())

            b_path = f"{root_xf_path}/{b_kind}"
            sph = UsdGeom.Sphere.Define(stage, b_path)
            sph.CreateRadiusAttr().Set(ball_radius)
            UsdGeom.Xformable(sph.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(bx, by, bz))
            _make_colored_prim_color(sph.GetPrim(), rgb)
            UsdPhysics.CollisionAPI.Apply(sph.GetPrim())
            UsdPhysics.RigidBodyAPI.Apply(sph.GetPrim())
            UsdPhysics.MassAPI.Apply(sph.GetPrim()).CreateMassAttr().Set(0.20)

            ball_paths.append(b_path)
            ball_init_positions.append(np.array([bx, by, bz], dtype=np.float32))

    # 3 レーン全体が見渡せる斜め俯瞰カメラを設定
    cam = UsdGeom.Camera.Define(stage, "/World/CompareCamera")
    cam.AddTransformOp().Set(
        Gf.Matrix4d()
        .SetLookAt(Gf.Vec3d(2.85, -3.15, 1.85), Gf.Vec3d(0.45, -0.05, 0.35), Gf.Vec3d(0.0, 0.0, 1.0))
        .GetInverse()
    )
    cam.CreateFocalLengthAttr().Set(21.0)
    try:
        from omni.kit.viewport.utility import get_active_viewport

        vp = get_active_viewport()
        if vp is not None:
            vp.camera_path = "/World/CompareCamera"
    except Exception:
        pass

    return lanes, ball_paths, np.stack(ball_init_positions, axis=0)


class KinematicCompareController:
    """3 台の GeometricRobot と PhysX 動的ボールのリセット・スイング進行・GUI パネルを管理する。"""

    def __init__(self, stage, lanes: list[dict], ball_paths: list[str], ball_init_pos, *, headless: bool) -> None:
        import carb.settings
        import numpy as np
        from pxr import Sdf, Usd, UsdGeom, UsdPhysics
        from myext.robot.geometric_newton import GeometricLayerOptions, GeometricRobot

        self.np = np
        self.stage = stage
        self.lanes = lanes
        self.ball_paths = ball_paths
        self.ball_init_pos = ball_init_pos
        self.ball_init_quat = np.tile(np.array([[1.0, 0.0, 0.0, 0.0]], dtype=np.float32), (len(ball_paths), 1))
        self.zero_vel = np.zeros((len(ball_paths), 3), dtype=np.float32)

        self.q_start = np.array([-0.22, -0.35, 0.35, 0.0, 0.0, 0.0], dtype=float)
        self.q_end = np.array([0.55, -0.35, 0.35, 0.0, 0.0, 0.0], dtype=float)

        self.robots: list[GeometricRobot] = []
        self.inspect_prim_paths: list[str] = []
        self.tip_sublayer = Sdf.Layer.CreateAnonymous("demo09_tip_kinematic_overrides.usda")

        # Show By Type > Physics > Colliders の緑色ワイヤーフレームも毎フレーム追従させるため、
        # デモでは write_target="both" (Fabric + USD Sublayer 両方更新) を使用する
        for lane in lanes:
            if lane["mode"] == "all_kinematic":
                rob = GeometricRobot.from_articulation(
                    stage,
                    lane["robot_path"],
                    layer_options=GeometricLayerOptions(collision_mode="kinematic"),
                    write_target="both",
                )
            else:
                rob = GeometricRobot.from_articulation(
                    stage,
                    lane["robot_path"],
                    write_target="both",
                )
            rob.set_dof_positions(self.q_start)
            self.robots.append(rob)

        # GeometricLayer より優先度を高くするため Session Layer の先頭 (index 0) へ差し込む
        stage.GetSessionLayer().subLayerPaths.insert(0, self.tip_sublayer.identifier)
        with Usd.EditContext(stage, self.tip_sublayer):
            for lane, rob in zip(lanes, self.robots):
                tip_link_path = rob.link_path_map["wrist_3_link"]
                tip_prim = stage.GetPrimAtPath(tip_link_path)
                if lane["mode"] == "all_kinematic":
                    self.inspect_prim_paths.append(tip_link_path)
                elif lane["mode"] == "tip_orig":
                    rb = UsdPhysics.RigidBodyAPI(tip_prim)
                    rb.CreateRigidBodyEnabledAttr().Set(True)
                    rb.CreateKinematicEnabledAttr().Set(True)
                    for col_path in rob.collider_paths["wrist_3_link"]:
                        UsdPhysics.CollisionAPI(stage.GetPrimAtPath(col_path)).CreateCollisionEnabledAttr().Set(True)
                    self.inspect_prim_paths.append(tip_link_path)
                elif lane["mode"] == "tip_sphere":
                    rb = UsdPhysics.RigidBodyAPI(tip_prim)
                    rb.CreateRigidBodyEnabledAttr().Set(True)
                    rb.CreateKinematicEnabledAttr().Set(True)
                    sph_path = f"{tip_link_path}/CustomTipSphere"
                    sph = UsdGeom.Sphere.Define(stage, sph_path)
                    sph.CreateRadiusAttr().Set(0.065)
                    UsdGeom.Imageable(sph.GetPrim()).CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
                    UsdPhysics.CollisionAPI.Apply(sph.GetPrim()).CreateCollisionEnabledAttr().Set(True)
                    self.inspect_prim_paths.append(sph_path)

        self.robots[2].reload_colliders()

        self.balls_rp = None
        self.cycle_frame = 0
        self.auto_loop = True
        self.reset_requested = False
        self.collider_vis_on = True
        carb.settings.get_settings().set_int(SETTING_DISPLAY_COLLIDERS, 2)

        self._window = None
        self._status_labels: list = []
        self._loop_btn = None
        self._vis_btn = None
        if not headless:
            self._build_ui()

    def attach_runtime_views(self) -> None:
        from isaacsim.core.experimental.prims import RigidPrim

        self.balls_rp = RigidPrim(paths=self.ball_paths)

    def _request_reset(self) -> None:
        self.reset_requested = True

    def _toggle_auto_loop(self) -> None:
        self.auto_loop = not self.auto_loop
        if self._loop_btn is not None:
            self._loop_btn.text = f"自動ループ再生: {'ON' if self.auto_loop else 'OFF'}"

    def _toggle_collider_vis(self) -> None:
        import carb.settings

        self.collider_vis_on = not self.collider_vis_on
        carb.settings.get_settings().set_int(SETTING_DISPLAY_COLLIDERS, 2 if self.collider_vis_on else 0)
        if self._vis_btn is not None:
            self._vis_btn.text = (
                f"Show By Type > Colliders: {'All (表示中)' if self.collider_vis_on else 'None (非表示)'}"
            )

    def _select_and_expand_prim(self, prim_path: str) -> None:
        """指定プリムを Stage ツリーで展開・選択状態にし、Property タブですぐ確認できるようにする。"""
        import omni.usd

        omni.usd.get_context().get_selection().set_selected_prim_paths([prim_path], True)
        try:
            import omni.kit.window.stage as stage_ext

            inst = stage_ext.get_stage_window_instance()
            if inst is not None and getattr(inst, "_stage_widget", None) is not None:
                inst._stage_widget.expand(prim_path)
        except Exception:
            pass

    def _filter_stage_text(self, text: str) -> None:
        """Stage タブのツリーに検索フィルタを直接適用する (空文字で解除)。"""
        try:
            import omni.kit.window.stage as stage_ext

            inst = stage_ext.get_stage_window_instance()
            if inst is not None and getattr(inst, "_stage_widget", None) is not None:
                sw = inst._stage_widget
                sw._stage_settings.flat_search = bool(text)
                sw.filter_by_text(text)
        except Exception:
            pass

    def _build_ui(self) -> None:
        try:
            import omni.ui as ui
        except Exception:
            return

        self._window = ui.Window("GeometricRobot × PhysX Kinematic 比較", width=560, height=390)
        with self._window.frame:
            with ui.VStack(spacing=6, style={"margin": 10}):
                ui.Label(
                    "赤球 = 前腕の通り道 / 青球 = 先端の通り道 (緑枠 = PhysX コライダー)",
                    style={"font_size": 14, "color": 0xFFE2E8F0},
                )
                ui.Separator(height=4)
                for lane in self.lanes:
                    lbl = ui.Label(lane["label"], style={"font_size": 13, "color": 0xFFCBD5E1})
                    self._status_labels.append(lbl)
                ui.Separator(height=6)
                with ui.HStack(height=30, spacing=8):
                    ui.Button("今すぐボール再配置＆スイング", clicked_fn=self._request_reset)
                    self._loop_btn = ui.Button("自動ループ再生: ON", clicked_fn=self._toggle_auto_loop)
                with ui.HStack(height=30, spacing=8):
                    self._vis_btn = ui.Button(
                        "Show By Type > Colliders: All (表示中)", clicked_fn=self._toggle_collider_vis
                    )
                ui.Separator(height=6)
                ui.Label(
                    "Stage ツリー即時ジャンプ / フィルタ (クリックで該当 Prim を展開・選択):",
                    style={"font_size": 12, "color": 0xFF94A3B8},
                )
                with ui.HStack(height=28, spacing=6):
                    for lane, path in zip(self.lanes, self.inspect_prim_paths):
                        ui.Button(
                            lane["short"],
                            clicked_fn=lambda p=path: self._select_and_expand_prim(p),
                        )
                with ui.HStack(height=28, spacing=6):
                    ui.Label("Stage 検索:", width=75, style={"font_size": 12})
                    search_model = ui.SimpleStringModel("")
                    search_model.add_value_changed_fn(lambda m: self._filter_stage_text(m.as_string.strip()))
                    ui.StringField(model=search_model)
                    ui.Button("クリア", width=65, clicked_fn=lambda m=search_model: m.set_value(""))

    def _reset_cycle(self) -> None:
        for rob in self.robots:
            rob.set_dof_positions(self.q_start)
        if self.balls_rp is not None:
            self.balls_rp.set_world_poses(positions=self.ball_init_pos, orientations=self.ball_init_quat)
            self.balls_rp.set_velocities(linear_velocities=self.zero_vel, angular_velocities=self.zero_vel)
        self.cycle_frame = 0

    def step(self) -> None:
        if self.reset_requested or (self.auto_loop and self.cycle_frame >= CYCLE_FRAMES):
            self.reset_requested = False
            self._reset_cycle()
            return

        f = self.cycle_frame
        if f < WAIT_START_FRAMES:
            q = self.q_start
        elif f <= SWING_END_FRAME:
            alpha = (f - WAIT_START_FRAMES) / float(SWING_END_FRAME - WAIT_START_FRAMES)
            q = (1.0 - alpha) * self.q_start + alpha * self.q_end
        else:
            q = self.q_end

        for rob in self.robots:
            rob.set_dof_positions(q)

        if self.balls_rp is not None and (f % 6 == 0):
            cur_pos = self.balls_rp.get_world_poses()[0].numpy()
            for i, lane in enumerate(self.lanes):
                d_red = float(self.np.linalg.norm(cur_pos[2 * i] - self.ball_init_pos[2 * i]))
                d_blu = float(self.np.linalg.norm(cur_pos[2 * i + 1] - self.ball_init_pos[2 * i + 1]))
                if i < len(self._status_labels):
                    self._status_labels[i].text = (
                        f"{lane['label']}  |  赤球: {d_red:.2f}m / 青球: {d_blu:.2f}m"
                    )

        self.cycle_frame += 1

    def close(self) -> None:
        import carb.settings

        try:
            carb.settings.get_settings().set_int(SETTING_DISPLAY_COLLIDERS, 0)
        except Exception:
            pass
        self._window = None
        sub_paths = self.stage.GetSessionLayer().subLayerPaths
        if self.tip_sublayer.identifier in sub_paths:
            sub_paths.remove(self.tip_sublayer.identifier)
        for rob in self.robots:
            rob.close()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--frames", type=int, default=0, help="0 なら GUI ウィンドウを閉じるまで実行")
    args, _ = ap.parse_known_args()

    sys.path.insert(0, str(ISAAC_ROOT / "tools" / "myext"))
    from sim_app_launcher import create_simulation_app

    extra_args = _japanese_ui_args(ISAAC_ROOT) + [
        "--/exts/isaacsim.core.simulation_manager/default_engine=physx",
        "--/exts/isaacsim.physics.newton/auto_switch_on_startup=false",
        f"--{SETTING_DISPLAY_COLLIDERS}=2",
        "--/isaac/startup/create_new_stage=false",
        "--/app/settings/persistent=false",
        "--/app/file/ignoreUnsavedOnExit=true",
    ]
    # StageWindow が本来の右ペインへドッキングするために必要な omni.kit.widget.layers や検索関連拡張も有効化する
    extra_exts = [
        "myext.robot.geometric_newton",
        "omni.usdphysics.ui",
        "omni.physx.ui",
        "omni.kit.widget.layers",
        "omni.kit.context_menu",
        "omni.kit.stage_column.variant",
        "omni.kit.stage_column.payload",
        "omni.kit.widget.extended_searchfield",
        "omni.kit.window.quicksearch",
        "isaacsim.app.setup",
    ]

    sim_app = create_simulation_app(
        {
            "headless": args.headless,
            "width": 1520,
            "height": 880,
            "extra_args": extra_args,
        },
        extra_extensions=extra_exts,
    )

    import carb.settings
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import SimulationManager
    from pxr import Usd, UsdGeom

    mgr = omni.kit.app.get_app().get_extension_manager()
    if mgr.get_extension_id_by_module("omni.kit.language.japanese") or any(
        "omni.kit.language.japanese" in str(e.get("id", "")) for e in mgr.get_extensions()
    ):
        try:
            mgr.set_extension_enabled_immediate("omni.kit.language.japanese", True)
        except Exception:
            pass

    SimulationManager.switch_physics_engine("physx")
    carb.settings.get_settings().set_int(SETTING_DISPLAY_COLLIDERS, 2)

    ctx = omni.usd.get_context()
    ctx.new_stage()
    for _ in range(3):
        sim_app.update()
    stage = ctx.get_stage()

    lanes, ball_paths, ball_init_pos = _build_scene(stage)
    for _ in range(3):
        sim_app.update()

    ctrl = KinematicCompareController(stage, lanes, ball_paths, ball_init_pos, headless=args.headless)
    carb.settings.get_settings().set_int(SETTING_DISPLAY_COLLIDERS, 2)
    for _ in range(2):
        sim_app.update()

    tl = omni.timeline.get_timeline_interface()
    tl.play()
    for _ in range(3):
        sim_app.update()
    ctrl.attach_runtime_views()

    # DebugVisualization.cpp が参照する USD XformCache 上のコライダー初期座標を記録 (自動検証用)
    xf_cache_init = UsdGeom.XformCache(Usd.TimeCode.Default())
    init_col_positions = [
        xf_cache_init.GetLocalToWorldTransform(stage.GetPrimAtPath(p)).ExtractTranslation()
        for p in ctrl.inspect_prim_paths
    ]

    print(
        "[demo_09] PhysX Kinematic 比較デモを開始しました "
        f"(colliders_vis={carb.settings.get_settings().get_as_int(SETTING_DISPLAY_COLLIDERS)})",
        flush=True,
    )
    frame = 0
    try:
        while sim_app.is_running() and (not args.frames or frame < args.frames):
            ctrl.step()
            sim_app.update()
            frame += 1
            if args.frames and frame == 90:
                xf_cache_now = UsdGeom.XformCache(Usd.TimeCode.Default())
                cur_pos = ctrl.balls_rp.get_world_poses()[0].numpy()
                for i, (lane, p) in enumerate(zip(lanes, ctrl.inspect_prim_paths)):
                    now_t = xf_cache_now.GetLocalToWorldTransform(stage.GetPrimAtPath(p)).ExtractTranslation()
                    col_move = float((now_t - init_col_positions[i]).GetLength())
                    d_red = float(ctrl.np.linalg.norm(cur_pos[2 * i] - ball_init_pos[2 * i]))
                    d_blu = float(ctrl.np.linalg.norm(cur_pos[2 * i + 1] - ball_init_pos[2 * i + 1]))
                    print(
                        f"[demo_09 verify] {lane['id']}: collider_vis_move={col_move:.3f}m, "
                        f"red_ball={d_red:.3f}m, blue_ball={d_blu:.3f}m",
                        flush=True,
                    )
    finally:
        if not tl.is_stopped():
            tl.stop()
            sim_app.update()
        ctrl.close()
        sim_app.close()


if __name__ == "__main__":
    main()
