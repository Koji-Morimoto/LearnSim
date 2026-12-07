"""ステージ上の既存ロボット探索と、GUI 学習用の 1 クリック体験ステージ構築を担当するモジュール。

設計意図:
- 空のステージからでもすぐに `GeometricRobot` の各機能を試せるよう、特徴の異なる 3 種類の体験ステージを
  1 クリックで生成できるようにする:
    1. 双腕 + 異軸数ツール VariantSet + 環境障害物 (`dual_arm_contract/robot.usda` 優先、無ければメモリ上構築)
    2. UR10e + 移動可能な障害物ボックス + `UsdPhysics.Scene` (`Play=ON` 0 フレーム遅延の比較用)
    3. 修正 DH (`MDHParameters`) から直接生成した 6 軸ロボット + IK ターゲット球 (`from_mdh` / `solve_ik` 体験用)
- すでにユーザーが自分のロボットを開いている場合は `scan_stage_robot_roots(stage)` でステージ上のルート Prim を検出し、
  コンボボックスから選んですぐ接続できるようにする。
"""

from __future__ import annotations

import os
from pathlib import Path

from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdLux, UsdPhysics, Vt

try:
    from pxr import PhysxSchema
except ImportError:
    PhysxSchema = None  # type: ignore[assignment]

from myext.robot.geometric_newton import MDHParameters, MDHRow


def _find_isaac_root() -> Path:
    # `CARB_APP_PATH` は `<ISAAC_ROOT>/kit` を指し `kit/exts` も存在するため、`extsUser` または `python.bat` の有無で判定する
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "extsUser").exists() or (parent / "python.bat").exists():
            return parent
    env_path = os.environ.get("ISAAC_PATH")
    if env_path:
        p = Path(env_path).resolve()
        if (p / "exts").exists():
            return p
    return Path(r"C:\isaacsim-6.2.0")


def _has_isaac_robot_api(prim: Usd.Prim) -> bool:
    if not prim or not prim.IsValid():
        return False
    try:
        if prim.HasAPI("IsaacRobotAPI") or "IsaacRobotAPI" in prim.GetAppliedSchemas():
            return True
    except Exception:
        pass
    api_op = prim.GetMetadata("apiSchemas")
    if api_op is not None:
        items = list(api_op.explicitItems) + list(api_op.prependedItems) + list(api_op.appendedItems)
        if "IsaacRobotAPI" in items:
            return True
    rel = prim.GetRelationship("isaac:physics:robotLinks")
    return bool(rel and rel.GetTargets())


def scan_stage_robot_roots(stage: Usd.Stage | None) -> list[str]:
    """ステージ上のロボットルート候補 Prim パス一覧を返す。

    入れ子のサブロボット (`arm1`, `arm1/tool` 等) が乱立してルート選択を迷わせないよう、
    上位の祖先がすでに `IsaacRobotAPI` または `ArticulationRootAPI` として登録されている場合は
    最上位のロボットルートを優先して先頭に並べる。
    """
    if stage is None:
        return []
    candidates: list[str] = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if path.startswith("/World/_GeometricExplorer"):
            continue
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI) or _has_isaac_robot_api(prim):
            candidates.append(path)
    if not candidates:
        return []
    candidates_sorted = sorted(set(candidates), key=len)
    top_roots: list[str] = []
    for path in candidates_sorted:
        if not any(path.startswith(root + "/") for root in top_roots):
            top_roots.append(path)
    return top_roots


def _prepare_clean_world(stage: Usd.Stage, *, with_physics_scene: bool = True) -> None:
    """標準的な Z-up・1.0 m 単位の照明・床・障害物ボックス付きステージ土台を整える。"""
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")

    # Kit 既定カメラの near clip (1.0 = cm ステージ想定) が 1.0 m 単位ステージで近接ズーム時にロボットを切り落とすのを防ぐ
    persp = stage.GetPrimAtPath("/OmniverseKit_Persp")
    if persp and persp.IsValid():
        UsdGeom.Camera(persp).CreateClippingRangeAttr().Set(Gf.Vec2f(0.01, 1000.0))

    if with_physics_scene:
        scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
        if PhysxSchema is not None:
            physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
            physx_scene.CreateEnableGPUDynamicsAttr(False)

    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(2400.0)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(-48.0, 25.0, 0.0))

    # 床プレート (ロボット基部と不要に接触しないよう z = -0.06 m に配置し、CollisionAPI は付けない視覚床にする)
    floor = UsdGeom.Cube.Define(stage, "/World/VisualFloor")
    floor.CreateSizeAttr(1.0)
    floor.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.06))
    floor.AddScaleOp().Set(Gf.Vec3d(3.0, 3.0, 0.02))
    floor.CreateDisplayColorAttr([Gf.Vec3f(0.24, 0.26, 0.30)])


def ensure_obstacle_box(
    stage: Usd.Stage,
    prim_path: str = "/World/ObstacleBox",
    position: tuple[float, float, float] = (0.38, 0.0, 0.42),
    scale: tuple[float, float, float] = (0.16, 0.16, 0.24),
) -> str:
    """環境干渉 (`scope="environment"` / `"all"`) を試すためのコライダー付き障害物箱を配置・移動する。"""
    cube = UsdGeom.Cube.Define(stage, prim_path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*position))
    xf.AddScaleOp().Set(Gf.Vec3d(*scale))
    cube.CreateDisplayColorAttr([Gf.Vec3f(0.88, 0.42, 0.18)])
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return prim_path


def ensure_ik_target_frame(
    stage: Usd.Stage,
    prim_path: str = "/World/_GeometricExplorerIkTarget",
    position: tuple[float, float, float] = (0.35, 0.15, 0.45),
    quat_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0),
) -> str:
    """IK 目標の位置と 3 軸姿勢 (赤=+X / 緑=+Y / 青=+Z / 黄=原点) を Viewport で確認・ギズモ操作できる座標枠 Prim を配置・更新する。

    `CollisionAPI` は付与しないため干渉判定を汚染せず、Viewport 上で移動ギズモ (`W`) と回転ギズモ (`E`) の
    両方を使って 6 自由度の目標姿勢を直接ドラッグ操作できる。
    """
    xform = UsdGeom.Xform.Define(stage, prim_path)
    prim = xform.GetPrim()
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(float(position[0]), float(position[1]), float(position[2])))
    w, x, y, z = (float(quat_wxyz[0]), float(quat_wxyz[1]), float(quat_wxyz[2]), float(quat_wxyz[3]))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(w, Gf.Vec3d(x, y, z)))

    # 子形状が未作成のときだけ 1 回生成する (毎フレームの再定義コストを避ける)
    hub_path = f"{prim_path}/hub"
    if not stage.GetPrimAtPath(hub_path).IsValid():
        hub = UsdGeom.Sphere.Define(stage, hub_path)
        hub.CreateRadiusAttr(0.022)
        hub.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.86, 0.15)])

        axis_specs = (
            ("axis_x", (0.055, 0.0, 0.0), (0.11, 0.012, 0.012), (0.96, 0.24, 0.24)),
            ("axis_y", (0.0, 0.055, 0.0), (0.012, 0.11, 0.012), (0.24, 0.90, 0.36)),
            ("axis_z", (0.0, 0.0, 0.055), (0.012, 0.012, 0.11), (0.26, 0.56, 1.00)),
        )
        for name, offset, scale, color in axis_specs:
            bar = UsdGeom.Cube.Define(stage, f"{prim_path}/{name}")
            bar.CreateSizeAttr(1.0)
            bxf = UsdGeom.Xformable(bar.GetPrim())
            bxf.ClearXformOpOrder()
            bxf.AddTranslateOp().Set(Gf.Vec3d(*offset))
            bxf.AddScaleOp().Set(Gf.Vec3d(*scale))
            bar.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    return prim_path


def ensure_ik_target_sphere(
    stage: Usd.Stage,
    prim_path: str = "/World/_GeometricExplorerIkTarget",
    position: tuple[float, float, float] = (0.35, 0.15, 0.45),
) -> str:
    """後方互換エイリアス (`ensure_ik_target_frame` を単位姿勢で呼び出す)。"""
    return ensure_ik_target_frame(stage, prim_path=prim_path, position=position, quat_wxyz=(1.0, 0.0, 0.0, 0.0))


def _build_fallback_dual_arm_variant_stage(stage: Usd.Stage, root_path: str = "/robot") -> str:
    """外部アセットが無い環境でも同じ体験ができるよう、双腕 + VariantSet ツール付きロボットをインメモリ構築する。"""
    root = UsdGeom.Xform.Define(stage, root_path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    root.AddAppliedSchema("IsaacRobotAPI")

    # 台座 link0 -> 旋回胴 link1 (joint1)
    l0 = UsdGeom.Xform.Define(stage, f"{root_path}/link0").GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(l0)
    c0 = UsdGeom.Cylinder.Define(stage, f"{root_path}/link0/geom")
    c0.CreateRadiusAttr(0.12)
    c0.CreateHeightAttr(0.16)
    c0.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.08))
    c0.CreateDisplayColorAttr([Gf.Vec3f(0.45, 0.50, 0.58)])
    UsdPhysics.CollisionAPI.Apply(c0.GetPrim())

    fj_world = UsdPhysics.FixedJoint.Define(stage, f"{root_path}/root_joint")
    fj_world.CreateBody1Rel().SetTargets([Sdf.Path(f"{root_path}/link0")])

    l1 = UsdGeom.Xform.Define(stage, f"{root_path}/link1")
    l1.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.18))
    UsdPhysics.RigidBodyAPI.Apply(l1.GetPrim())
    c1 = UsdGeom.Box.Define(stage, f"{root_path}/link1/geom") if hasattr(UsdGeom, "Box") else UsdGeom.Cube.Define(stage, f"{root_path}/link1/geom")
    c1.CreateSizeAttr(1.0)
    c1.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.12))
    c1.AddScaleOp().Set(Gf.Vec3d(0.14, 0.36, 0.22))
    c1.CreateDisplayColorAttr([Gf.Vec3f(0.55, 0.60, 0.68)])
    UsdPhysics.CollisionAPI.Apply(c1.GetPrim())

    j_base = UsdPhysics.RevoluteJoint.Define(stage, f"{root_path}/joint1")
    j_base.CreateAxisAttr("Z")
    j_base.CreateLowerLimitAttr(-180.0)
    j_base.CreateUpperLimitAttr(180.0)
    j_base.CreateBody0Rel().SetTargets([Sdf.Path(f"{root_path}/link0")])
    j_base.CreateBody1Rel().SetTargets([Sdf.Path(f"{root_path}/link1")])
    j_base.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.18))
    j_base.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))

    for side_idx, (arm_name, y_off, color) in enumerate(
        (("arm1", 0.20, Gf.Vec3f(0.25, 0.62, 0.92)), ("arm2", -0.20, Gf.Vec3f(0.28, 0.78, 0.52)))
    ):
        ap = f"{root_path}/link1/{arm_name}"
        arm_xf = UsdGeom.Xform.Define(stage, ap)
        arm_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, y_off, 0.20))
        arm_prim = arm_xf.GetPrim()
        arm_prim.AddAppliedSchema("IsaacRobotAPI")

        prev_link = f"{root_path}/link1"
        for k in range(3):
            lk_path = f"{ap}/link{k}"
            lk = UsdGeom.Xform.Define(stage, lk_path)
            if k > 0:
                lk.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.18))
            UsdPhysics.RigidBodyAPI.Apply(lk.GetPrim())
            cap = UsdGeom.Capsule.Define(stage, f"{lk_path}/geom")
            cap.CreateRadiusAttr(0.04)
            cap.CreateHeightAttr(0.12)
            cap.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.08))
            cap.CreateDisplayColorAttr([color])
            UsdPhysics.CollisionAPI.Apply(cap.GetPrim())

            if k == 0:
                mj = UsdPhysics.FixedJoint.Define(stage, f"{ap}/mount_joint")
                mj.CreateBody0Rel().SetTargets([Sdf.Path(prev_link)])
                mj.CreateBody1Rel().SetTargets([Sdf.Path(lk_path)])
                mj.CreateLocalPos0Attr(Gf.Vec3f(0.0, float(y_off), 0.20))
                mj.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
            else:
                rj = UsdPhysics.RevoluteJoint.Define(stage, f"{ap}/joint{k}")
                rj.CreateAxisAttr("Y" if k == 1 else "X")
                rj.CreateLowerLimitAttr(-150.0)
                rj.CreateUpperLimitAttr(150.0)
                rj.CreateBody0Rel().SetTargets([Sdf.Path(prev_link)])
                rj.CreateBody1Rel().SetTargets([Sdf.Path(lk_path)])
                rj.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.18))
                rj.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
            prev_link = lk_path

        # 3 軸目を追加して先端 link3 を作る
        lk3_path = f"{ap}/link3"
        lk3 = UsdGeom.Xform.Define(stage, lk3_path)
        lk3.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.18))
        UsdPhysics.RigidBodyAPI.Apply(lk3.GetPrim())
        cap3 = UsdGeom.Capsule.Define(stage, f"{lk3_path}/geom")
        cap3.CreateRadiusAttr(0.035)
        cap3.CreateHeightAttr(0.10)
        cap3.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.06))
        cap3.CreateDisplayColorAttr([color])
        UsdPhysics.CollisionAPI.Apply(cap3.GetPrim())
        rj3 = UsdPhysics.RevoluteJoint.Define(stage, f"{ap}/joint3")
        rj3.CreateAxisAttr("Y")
        rj3.CreateLowerLimitAttr(-150.0)
        rj3.CreateUpperLimitAttr(150.0)
        rj3.CreateBody0Rel().SetTargets([Sdf.Path(prev_link)])
        rj3.CreateBody1Rel().SetTargets([Sdf.Path(lk3_path)])
        rj3.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.18))
        rj3.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))

        # Tool VariantSet ("Tool2" = 2 軸グリッパ, "Tool0" = 0 軸ノズル, "None" = ツール無し)
        vset = arm_prim.GetVariantSets().AddVariantSet("Tool")
        for vname in ("Tool2", "Tool0", "None"):
            vset.AddVariant(vname)
        vset.SetVariantSelection("Tool2" if side_idx == 0 else "Tool0")
        with vset.GetVariantEditContext():
            pass

        vset.SetVariantSelection("Tool2")
        with vset.GetVariantEditContext():
            tp = f"{lk3_path}/tool"
            t_xf = UsdGeom.Xform.Define(stage, tp)
            t_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.14))
            t_xf.GetPrim().AddAppliedSchema("IsaacRobotAPI")
            UsdPhysics.RigidBodyAPI.Apply(t_xf.GetPrim())
            palm = UsdGeom.Cube.Define(stage, f"{tp}/palm_geom")
            palm.CreateSizeAttr(1.0)
            palm.AddScaleOp().Set(Gf.Vec3d(0.06, 0.10, 0.04))
            palm.CreateDisplayColorAttr([Gf.Vec3f(0.90, 0.75, 0.25)])
            UsdPhysics.CollisionAPI.Apply(palm.GetPrim())
            tmj = UsdPhysics.FixedJoint.Define(stage, f"{tp}/tool_mount")
            tmj.CreateBody0Rel().SetTargets([Sdf.Path(lk3_path)])
            tmj.CreateBody1Rel().SetTargets([Sdf.Path(tp)])
            tmj.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.14))
            for fi, fy in ((1, 0.03), (2, -0.03)):
                fp = f"{tp}/finger{fi}"
                f_xf = UsdGeom.Xform.Define(stage, fp)
                f_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, fy, 0.05))
                UsdPhysics.RigidBodyAPI.Apply(f_xf.GetPrim())
                fg = UsdGeom.Cube.Define(stage, f"{fp}/geom")
                fg.CreateSizeAttr(1.0)
                fg.AddScaleOp().Set(Gf.Vec3d(0.02, 0.015, 0.07))
                fg.CreateDisplayColorAttr([Gf.Vec3f(0.95, 0.82, 0.30)])
                UsdPhysics.CollisionAPI.Apply(fg.GetPrim())
                pj = UsdPhysics.PrismaticJoint.Define(stage, f"{tp}/grip_joint{fi}")
                pj.CreateAxisAttr("Y")
                pj.CreateLowerLimitAttr(-0.03)
                pj.CreateUpperLimitAttr(0.03)
                pj.CreateBody0Rel().SetTargets([Sdf.Path(tp)])
                pj.CreateBody1Rel().SetTargets([Sdf.Path(fp)])
                pj.CreateLocalPos0Attr(Gf.Vec3f(0.0, float(fy), 0.05))

        vset.SetVariantSelection("Tool0")
        with vset.GetVariantEditContext():
            tp0 = f"{lk3_path}/tool"
            t0_xf = UsdGeom.Xform.Define(stage, tp0)
            t0_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.14))
            t0_xf.GetPrim().AddAppliedSchema("IsaacRobotAPI")
            UsdPhysics.RigidBodyAPI.Apply(t0_xf.GetPrim())
            noz = UsdGeom.Cone.Define(stage, f"{tp0}/nozzle_geom")
            noz.CreateRadiusAttr(0.03)
            noz.CreateHeightAttr(0.09)
            noz.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.50, 0.90)])
            UsdPhysics.CollisionAPI.Apply(noz.GetPrim())
            tmj0 = UsdPhysics.FixedJoint.Define(stage, f"{tp0}/tool_mount")
            tmj0.CreateBody0Rel().SetTargets([Sdf.Path(lk3_path)])
            tmj0.CreateBody1Rel().SetTargets([Sdf.Path(tp0)])
            tmj0.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.14))

        vset.SetVariantSelection("Tool2" if side_idx == 0 else "Tool0")
    return root_path


def build_dual_arm_variant_sample_stage(ctx) -> tuple[Usd.Stage, str]:
    """サンプル 1: 双腕 + 異軸数ツール VariantSet + 環境障害物ステージを新規構築して `(stage, robot_prim_path)` を返す。"""
    isaac_root = _find_isaac_root()
    contract_usda = (
        isaac_root
        / "extsUser"
        / "Extentions"
        / "myext.robot.assembly_pipeline"
        / "examples"
        / "out"
        / "dual_arm_contract"
        / "robot.usda"
    )
    ctx.new_stage()
    stage = ctx.get_stage()
    _prepare_clean_world(stage, with_physics_scene=True)

    if contract_usda.exists():
        robot_path = "/World/DualArm"
        prim = stage.DefinePrim(robot_path, "Xform")
        prim.GetReferences().AddReference(contract_usda.as_posix())
    else:
        robot_path = _build_fallback_dual_arm_variant_stage(stage, "/World/DualArm")

    ensure_obstacle_box(stage, "/World/ObstacleBox", position=(0.28, 0.18, 0.42), scale=(0.14, 0.14, 0.22))
    ensure_ik_target_sphere(stage, "/World/_GeometricExplorerIkTarget", position=(0.26, 0.20, 0.52))
    return stage, robot_path


def build_ur10e_obstacle_sample_stage(ctx) -> tuple[Usd.Stage, str]:
    """サンプル 2: Isaac Sim 同梱 UR10e + 環境障害物ステージを新規構築して `(stage, robot_prim_path)` を返す。"""
    isaac_root = _find_isaac_root()
    ur10e_usd = isaac_root / "exts" / "isaacsim.asset.transformer.rules" / "data" / "tests" / "ur10e" / "ur10e.usd"
    ctx.new_stage()
    stage = ctx.get_stage()
    _prepare_clean_world(stage, with_physics_scene=True)

    if ur10e_usd.exists():
        robot_path = "/World/UR10e"
        prim = stage.DefinePrim(robot_path, "Xform")
        prim.GetReferences().AddReference(ur10e_usd.as_posix())
        ensure_obstacle_box(stage, "/World/ObstacleBox", position=(0.55, 0.15, 0.35), scale=(0.20, 0.20, 0.35))
        ensure_ik_target_sphere(stage, "/World/_GeometricExplorerIkTarget", position=(0.50, 0.20, 0.48))
        return stage, robot_path

    # 同梱テスト用 UR10e が無い環境では双腕フォールバックを使う
    robot_path = _build_fallback_dual_arm_variant_stage(stage, "/World/FallbackRobot")
    ensure_obstacle_box(stage, "/World/ObstacleBox", position=(0.28, 0.18, 0.42), scale=(0.14, 0.14, 0.22))
    return stage, robot_path


def make_six_axis_mdh_parameters() -> MDHParameters:
    """サンプル 3 用の 6 軸マニピュレータ修正 DH パラメータを返す (`GeometricRobot.from_mdh` コードサンプル)。"""
    import math

    p = math.pi / 2.0
    return MDHParameters(
        rows=(
            MDHRow(a=0.0, alpha=0.0, d=0.16, theta=0.0, name="j1_waist", lower_limit=-math.pi, upper_limit=math.pi),
            MDHRow(a=0.0, alpha=-p, d=0.0, theta=-p, name="j2_shoulder", lower_limit=-2.4, upper_limit=2.4),
            MDHRow(a=0.32, alpha=0.0, d=0.0, theta=0.0, name="j3_elbow", lower_limit=-2.6, upper_limit=2.6),
            MDHRow(a=0.26, alpha=0.0, d=0.10, theta=p, name="j4_wrist1", lower_limit=-math.pi, upper_limit=math.pi),
            MDHRow(a=0.0, alpha=-p, d=0.10, theta=0.0, name="j5_wrist2", lower_limit=-math.pi, upper_limit=math.pi),
            MDHRow(a=0.0, alpha=p, d=0.10, theta=0.0, name="j6_flange", lower_limit=-math.pi, upper_limit=math.pi),
        ),
        name="mdh_six_axis",
    )


def prepare_mdh_sample_stage(ctx) -> tuple[Usd.Stage, str]:
    """サンプル 3: USD アセット無しで `GeometricRobot.from_mdh()` を試すための土台ステージを準備する。"""
    ctx.new_stage()
    stage = ctx.get_stage()
    _prepare_clean_world(stage, with_physics_scene=False)  # Newton 干渉判定は UsdPhysics.Scene 無しでも動作する！
    ensure_obstacle_box(stage, "/World/ObstacleBox", position=(0.36, 0.12, 0.34), scale=(0.14, 0.14, 0.24))
    ensure_ik_target_frame(stage, "/World/_GeometricExplorerIkTarget", position=(0.38, 0.18, 0.42))
    return stage, "/World/MdhArm"


def compute_auto_grid_dims(count: int) -> tuple[int, int]:
    """台数 `count` (`>= 1`) から正方形に近い `(cols, rows)` を自動決定する (上限なし)。"""
    import math

    n = max(1, int(count))
    cols = max(1, int(math.ceil(math.sqrt(n))))
    rows = int(math.ceil(n / cols))
    return cols, rows


def normalize_usd_asset_path(raw_path: str) -> str:
    """ユーザー入力の USD / USDA パス文字列から前後空白・引用符を除去し、実在する POSIX パス (または URL) へ正規化する。"""
    cleaned = (raw_path or "").strip().strip('"').strip("'")
    if not cleaned:
        raise ValueError("USD / USDA ファイルパスが空です。パスを入力するか「参照...」から選択してください。")
    if "://" in cleaned:
        return cleaned
    p = Path(cleaned).expanduser()
    if not p.is_absolute():
        cand = (_find_isaac_root() / p).resolve()
        p = cand if cand.exists() else p.resolve()
    else:
        p = p.resolve()
    if not p.exists():
        raise FileNotFoundError(f"指定された USD / USDA ファイルが見つかりません: {p}")
    if p.is_dir():
        raise IsADirectoryError(f"フォルダではなく .usd / .usda / .usdc ファイルを指定してください: {p}")
    return p.as_posix()


def _derive_robot_prefix_from_path(asset_posix: str, fallback_name: str = "CustomRobot") -> str:
    """ファイル名 (`robot.usda` のように汎用名なら親フォルダ名) から有効な USD Prim 識別子を生成する。"""
    clean_url = asset_posix.split("?", 1)[0].rstrip("/")
    p = Path(clean_url)
    stem = p.stem
    if stem.lower() in ("robot", "model", "asset", "scene", "main") and p.parent.name:
        raw = p.parent.name
    else:
        raw = stem or fallback_name
    ident = Tf.MakeValidIdentifier(raw)
    if not ident or ident.startswith("_") and len(ident.strip("_")) == 0:
        return fallback_name
    return ident


def _pick_robot_container_prim_from_world(world_prim: Usd.Prim, stage: Usd.Stage) -> Sdf.Path | None:
    """`/World` コンテナ丸ごとのステージ USD から、ライトや PhysicsScene を除いたロボット本体 Prim パスを特定する。"""
    roots = scan_stage_robot_roots(stage)
    for r_path in roots:
        prim = stage.GetPrimAtPath(r_path)
        if not prim or not prim.IsValid():
            continue
        # UR10e の `/World/UR10e/root_joint` のように Joint 自身に ArticulationRootAPI が付いている場合は親 Xform を採用する
        while prim and prim.IsValid() and (prim.IsA(UsdPhysics.Joint) or prim.HasAPI(UsdPhysics.RigidBodyAPI)):
            parent = prim.GetParent()
            if not parent or parent.IsPseudoRoot() or parent == world_prim:
                break
            prim = parent
        if prim and prim.IsValid() and prim != world_prim:
            return prim.GetPath()
    return None


def resolve_custom_usd_reference(usd_path: str) -> tuple[Sdf.Reference, str, str]:
    """任意の `.usd` / `.usda` / `.usdc` / `.usdz` アセットから `(Sdf.Reference, prim_prefix, asset_posix)` を解決する。

    対応する USD 構造:
        1. `defaultPrim` が設定された標準ロボットアセット (`defaultPrim = "robot"` / `"ur10e"` 等) -> 標準 `Sdf.Reference(asset_posix)`
        2. `defaultPrim = "World"` のシーン保存ファイル -> `/World` 配下のロボットルート Prim を自動抽出してピンポイント参照
        3. `defaultPrim` が未設定の手書き `.usda` -> ルート定義 Prim を自動検出して明示ターゲット参照
    """
    asset_posix = normalize_usd_asset_path(usd_path)
    lyr = Sdf.Layer.FindOrOpen(asset_posix)
    if lyr is None:
        raise ValueError(f"USD レイヤーとして開けませんでした: {asset_posix}")

    probe = Usd.Stage.Open(lyr)
    if probe is None:
        raise ValueError(f"USD ステージとして開けませんでした: {asset_posix}")

    prefix = _derive_robot_prefix_from_path(asset_posix)
    def_prim = probe.GetDefaultPrim()
    if def_prim and def_prim.IsValid():
        is_world_container = (
            def_prim.GetName().lower() == "world"
            and not def_prim.HasAPI(UsdPhysics.ArticulationRootAPI)
            and not _has_isaac_robot_api(def_prim)
        )
        if is_world_container:
            sub_target = _pick_robot_container_prim_from_world(def_prim, probe)
            if sub_target is not None:
                sub_prefix = Tf.MakeValidIdentifier(sub_target.name) or prefix
                return Sdf.Reference(asset_posix, sub_target), sub_prefix, asset_posix
        return Sdf.Reference(asset_posix), prefix, asset_posix

    # `defaultPrim` 未設定ファイル: カメラ・ライト・PhysicsScene を除くルート Prim から探す
    candidates = [
        ch
        for ch in probe.GetPseudoRoot().GetChildren()
        if ch.IsDefined()
        and not ch.IsA(UsdGeom.Camera)
        and not ch.IsA(UsdPhysics.Scene)
        and not ch.GetTypeName().endswith("Light")
    ]
    if not candidates:
        raise ValueError(f"USD ファイル内に参照可能なルート Prim が見つかりません (defaultPrim も未設定): {asset_posix}")
    chosen = candidates[0]
    if chosen.GetName().lower() == "world" and not chosen.HasAPI(UsdPhysics.ArticulationRootAPI) and not _has_isaac_robot_api(chosen):
        sub_target = _pick_robot_container_prim_from_world(chosen, probe)
        if sub_target is not None:
            sub_prefix = Tf.MakeValidIdentifier(sub_target.name) or prefix
            return Sdf.Reference(asset_posix, sub_target), sub_prefix, asset_posix
    chosen_prefix = Tf.MakeValidIdentifier(chosen.GetName()) or prefix
    return Sdf.Reference(asset_posix, chosen.GetPath()), chosen_prefix, asset_posix


def load_custom_usd_robot_stage(
    ctx,
    usd_path: str,
    *,
    new_stage: bool = True,
    with_obstacle: bool = True,
) -> tuple[Usd.Stage, str]:
    """ユーザー指定の `.usd` / `.usda` / `.usdc` ファイルを単体検証用ステージへ読み込み、`(stage, connect_prim_path)` を返す。

    ファイル検証 (`resolve_custom_usd_reference`) を `ctx.new_stage()` より前に実行するため、
    パス誤入力時に現在開いているステージを誤って白紙化しない。
    """
    sdf_ref, prefix, _asset_posix = resolve_custom_usd_reference(usd_path)

    stage = ctx.get_stage()
    if new_stage or stage is None:
        ctx.new_stage()
        stage = ctx.get_stage()
        _prepare_clean_world(stage, with_physics_scene=True)
    else:
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        if not stage.GetPrimAtPath("/World").IsValid():
            UsdGeom.Xform.Define(stage, "/World")

    base_path = f"/World/{prefix}"
    robot_path = base_path
    suffix = 1
    while stage.GetPrimAtPath(robot_path).IsValid():
        robot_path = f"{base_path}_{suffix}"
        suffix += 1

    prim = stage.DefinePrim(robot_path, "Xform")
    prim.GetReferences().AddReference(sdf_ref)

    # 読み込んだロボットの実寸バウンディングボックスから、床・環境障害物・IK ターゲット・far clip を自動調整する
    rx_half, ry_half, rz_min, rz_max = 0.45, 0.45, 0.0, 0.85
    try:
        purposes = [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy]
        bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), purposes)
        aligned = bbox_cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if not aligned.IsEmpty():
            bmin = aligned.GetMin()
            bmax = aligned.GetMax()
            rx_half = max(0.20, 0.5 * float(bmax[0] - bmin[0]), abs(float(bmax[0])), abs(float(bmin[0])))
            ry_half = max(0.20, 0.5 * float(bmax[1] - bmin[1]), abs(float(bmax[1])), abs(float(bmin[1])))
            rz_min = float(bmin[2])
            rz_max = max(float(bmin[2]) + 0.25, float(bmax[2]))
    except Exception:
        pass

    span = max(1.5, rx_half * 2.4, ry_half * 2.4, rz_max * 1.8)
    if new_stage:
        persp = stage.GetPrimAtPath("/OmniverseKit_Persp")
        if persp and persp.IsValid():
            UsdGeom.Camera(persp).CreateClippingRangeAttr().Set(Gf.Vec2f(0.01, max(1000.0, float(span * 15.0))))
        floor_prim = stage.GetPrimAtPath("/World/VisualFloor")
        if floor_prim and floor_prim.IsValid():
            fxf = UsdGeom.Xformable(floor_prim)
            fxf.ClearXformOpOrder()
            fxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, min(-0.04, rz_min - 0.03)))
            fxf.AddScaleOp().Set(Gf.Vec3d(max(3.0, span * 2.2), max(3.0, span * 2.2), 0.02))

    if with_obstacle and new_stage:
        obs_x = min(1.2, max(0.28, rx_half * 0.72))
        obs_y = min(0.8, max(0.16, ry_half * 0.45))
        obs_z = rz_min + max(0.22, 0.48 * (rz_max - rz_min))
        ensure_obstacle_box(stage, "/World/ObstacleBox", position=(obs_x, obs_y, obs_z), scale=(0.16, 0.16, 0.24))
        ensure_ik_target_frame(
            stage,
            "/World/_GeometricExplorerIkTarget",
            position=(obs_x * 0.92, obs_y * 1.05, obs_z + 0.10),
        )

    return stage, robot_path


def _resolve_batch_asset(
    asset_kind: str,
    custom_usd_path: str | None = None,
) -> tuple[Sdf.Reference | None, str]:
    """バッチ駆動用の参照 `Sdf.Reference` と Prim 名接頭辞を解決する (`custom_usd` / `ur10e` / `dual_arm` 対応)。"""
    if asset_kind == "custom_usd" or (custom_usd_path and asset_kind not in ("ur10e", "dual_arm")):
        if not custom_usd_path or not custom_usd_path.strip():
            raise ValueError("任意の USD / USDA でバッチ構築するには、USD / USDA ファイルパスを指定してください。")
        sdf_ref, prefix, _ = resolve_custom_usd_reference(custom_usd_path)
        return sdf_ref, prefix

    isaac_root = _find_isaac_root()
    ur10e_usd = isaac_root / "exts" / "isaacsim.asset.transformer.rules" / "data" / "tests" / "ur10e" / "ur10e.usd"
    contract_usda = (
        isaac_root
        / "extsUser"
        / "Extentions"
        / "myext.robot.assembly_pipeline"
        / "examples"
        / "out"
        / "dual_arm_contract"
        / "robot.usda"
    )
    use_ur10e = (asset_kind == "ur10e" and ur10e_usd.exists()) or (not contract_usda.exists() and ur10e_usd.exists())
    ref_asset = ur10e_usd if use_ur10e else (contract_usda if contract_usda.exists() else None)
    prefix = "UR" if use_ur10e else "DualArm"
    return (Sdf.Reference(ref_asset.as_posix()) if ref_asset is not None else None), prefix


def _update_batch_world_bounds(stage: Usd.Stage, *, cols: int, rows: int, spacing: float) -> None:
    """グリッドの列数・行数・間隔に合わせてカメラ far clip・視覚床・共有環境障害物バーの寸法を更新する。"""
    span_x = (cols - 1) * spacing
    span_y = (rows - 1) * spacing
    max_span = max(span_x, span_y, spacing)

    persp = stage.GetPrimAtPath("/OmniverseKit_Persp")
    if persp and persp.IsValid():
        UsdGeom.Camera(persp).CreateClippingRangeAttr().Set(Gf.Vec2f(0.01, max(1000.0, float(max_span * 12.0))))

    floor_prim = stage.GetPrimAtPath("/World/VisualFloor")
    if floor_prim and floor_prim.IsValid():
        fxf = UsdGeom.Xformable(floor_prim)
        fxf.ClearXformOpOrder()
        fxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.06))
        fxf.AddScaleOp().Set(Gf.Vec3d(max(3.0, span_x + spacing * 1.8), max(3.0, span_y + spacing * 1.8), 0.02))

    # 最前列ロボットの手前 (台座と重ならない位置) に共有環境障害物バーを配置する
    front_y = -0.5 * span_y - min(0.50, max(0.28, 0.42 * spacing))
    bar_len = max(1.0, span_x + min(1.2, spacing))
    ensure_obstacle_box(
        stage,
        "/World/SharedObstacleBar",
        position=(0.0, front_y, 0.36),
        scale=(bar_len, 0.14, 0.24),
    )


def build_multi_robot_batch_sample_stage(
    ctx,
    *,
    count: int = 8,
    spacing: float = 1.5,
    asset_kind: str = "ur10e",
    custom_usd_path: str | None = None,
) -> tuple[Usd.Stage, list[str]]:
    """指定された `count` (台数・上限なし)・`spacing` (間隔 [m])・任意の USD / USDA アセットから、
    原点 `(0, 0, 0)` を中心に整列したグリッドステージを自動構築する。

    `ctx.new_stage()` の前にアセット存在検証を行うため、パス誤入力時に既存ステージを破壊しない。
    """
    count = max(1, int(count))
    spacing = max(0.05, float(spacing))
    # ステージを白紙化する前に参照先 USD を検証・解決する
    _resolve_batch_asset(asset_kind, custom_usd_path=custom_usd_path)

    ctx.new_stage()
    stage = ctx.get_stage()
    _prepare_clean_world(stage, with_physics_scene=False)
    paths = resize_multi_robot_batch_sample_stage(
        stage,
        [],
        count=count,
        spacing=spacing,
        asset_kind=asset_kind,
        custom_usd_path=custom_usd_path,
    )
    return stage, paths


def resize_multi_robot_batch_sample_stage(
    stage: Usd.Stage,
    existing_paths: list[str],
    *,
    count: int,
    spacing: float,
    asset_kind: str = "ur10e",
    custom_usd_path: str | None = None,
) -> list[str]:
    """既存ステージ上のロボット Prim を維持したまま、`+N` 追加・`-N` 削除・グリッド間隔再整列を 1 回の `Sdf.ChangeBlock` で行う。"""
    count = max(1, int(count))
    spacing = max(0.05, float(spacing))
    cols, rows = compute_auto_grid_dims(count)
    sdf_ref, prefix = _resolve_batch_asset(asset_kind, custom_usd_path=custom_usd_path)
    target_paths = [f"/World/{prefix}_{i:04d}" for i in range(count)]
    target_set = set(target_paths)
    existing_set = set(existing_paths)
    to_remove = [p for p in existing_paths if p not in target_set]

    if sdf_ref is not None:
        root_layer = stage.GetRootLayer()
        op_order = Vt.TokenArray(["xformOp:translate"])
        with Sdf.ChangeBlock():
            world_spec = Sdf.CreatePrimInLayer(root_layer, "/World")
            for rem_path in to_remove:
                ps_rem = root_layer.GetPrimAtPath(rem_path)
                if ps_rem is not None:
                    rem_name = Sdf.Path(rem_path).name
                    if rem_name in world_spec.nameChildren:
                        del world_spec.nameChildren[rem_name]
            for i, prim_path in enumerate(target_paths):
                r, c = divmod(i, cols)
                x = (c - 0.5 * (cols - 1)) * spacing
                y = (r - 0.5 * (rows - 1)) * spacing
                ps = root_layer.GetPrimAtPath(prim_path)
                if ps is None:
                    ps = Sdf.CreatePrimInLayer(root_layer, prim_path)
                    ps.specifier = Sdf.SpecifierDef
                    ps.typeName = "Xform"
                    ps.referenceList.prependedItems.append(sdf_ref)
                t_spec = ps.attributes.get("xformOp:translate") or Sdf.AttributeSpec(
                    ps, "xformOp:translate", Sdf.ValueTypeNames.Double3
                )
                t_spec.default = Gf.Vec3d(float(x), float(y), 0.0)
                ord_spec = ps.attributes.get("xformOpOrder") or Sdf.AttributeSpec(
                    ps, "xformOpOrder", Sdf.ValueTypeNames.TokenArray
                )
                ord_spec.default = op_order
    else:
        for rem_path in to_remove:
            stage.RemovePrim(rem_path)
        for i, prim_path in enumerate(target_paths):
            r, c = divmod(i, cols)
            x = (c - 0.5 * (cols - 1)) * spacing
            y = (r - 0.5 * (rows - 1)) * spacing
            if prim_path not in existing_set or not stage.GetPrimAtPath(prim_path).IsValid():
                _build_fallback_dual_arm_variant_stage(stage, prim_path)
            pxf = UsdGeom.Xformable(stage.GetPrimAtPath(prim_path))
            pxf.ClearXformOpOrder()
            pxf.AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), 0.0))

    _update_batch_world_bounds(stage, cols=cols, rows=rows, spacing=spacing)
    return target_paths
