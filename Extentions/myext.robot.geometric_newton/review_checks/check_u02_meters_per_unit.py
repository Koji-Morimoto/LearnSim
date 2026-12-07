"""U-02 実機確認スクリプト: metersPerUnit=0.01 (cm) ステージでのクリアランス・直動関節・表示半径の挙動測定。

実行方法:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat C:\\isaacsim-6.2.0\\extsUser\\Extentions\\myext.robot.geometric_newton\\review_checks\\check_u02_meters_per_unit.py
"""
from __future__ import annotations

import sys

sys.path.insert(0, r"C:/isaacsim-6.2.0/tools/myext")
from sim_app_launcher import create_simulation_app  # noqa: E402

simulation_app = create_simulation_app(
    {"headless": True},
    extra_extensions=("myext.robot.geometric_newton",),
)

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, UsdGeom, UsdPhysics  # noqa: E402

from myext.robot.geometric_newton import (  # noqa: E402
    GeometricRobot,
    GeometricVisualStyle,
    MDHParameters,
    MDHRow,
)

ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 0.01)  # 1 ステージ単位 = 1 cm
UsdGeom.Xform.Define(stage, "/World")

# (b) GeometricVisualStyle(link_radius=2.5) で直動関節つきロボットを作成
# link0 -> (prismatic along +Z, d=0, a=0) -> link1 (radius=2.5) -> tool_fixed (z=10)
params = MDHParameters(
    rows=[
        MDHRow(alpha=0.0, a=0.0, theta=0.0, d=0.0, joint_type="prismatic", lower_limit=-50.0, upper_limit=50.0, name="slider"),
    ],
    tool=np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 10.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    ),
    name="cm_slider",
)
style = GeometricVisualStyle(link_radius=2.5, joint_radius=3.5, joint_length=9.0, collisions=True)
robot = GeometricRobot.from_mdh(stage, params, "/World/CmRobot", style=style)

# (b) 生成されたリンク可視化プリムの radius を実測
radii = []
for p in stage.Traverse():
    pstr = str(p.GetPath())
    if pstr.startswith("/World/CmRobot") and p.IsA(UsdGeom.Capsule):
        r_attr = UsdGeom.Capsule(p).GetRadiusAttr().Get()
        radii.append((pstr, float(r_attr)))
    elif pstr.startswith("/World/CmRobot") and p.IsA(UsdGeom.Cylinder):
        r_attr = UsdGeom.Cylinder(p).GetRadiusAttr().Get()
        radii.append((pstr, float(r_attr)))
    elif pstr.startswith("/World/CmRobot") and p.IsA(UsdGeom.Sphere):
        r_attr = UsdGeom.Sphere(p).GetRadiusAttr().Get()
        radii.append((pstr, float(r_attr)))
print("(b) Generated prim radii:", radii)

# (a) 直動関節を 0 -> 5 にしたときの移動量
robot.set_dof_positions([0.0])
pos0, _ = robot.get_link_world_poses()
robot.set_dof_positions([5.0])
pos5, _ = robot.get_link_world_poses()
delta = pos5 - pos0
print("(a) Link positions at q=0:", pos0.tolist())
print("(a) Link positions at q=5:", pos5.tolist())
print("(a) Delta (q=5 - q=0):", delta.tolist())

# (main) リンク表面に 5 ステージ単位 (= 5 cm) 離れた位置へ障害物 Cube を配置して compute_clearances(max_distance=10)
# リンク 1 は Z=[5, 15] に中心軸があり半径 2.5 のカプセル (X 方向の側面は X = +2.5)。
# Cube size=10 (半幅 5) を X = 2.5 + 5.0 (表面間距離) + 5.0 (Cube半幅) = 12.5, Z = 10.0 に置くと
# リンク側面 (X=2.5) と Cube 側面 (X=7.5) の距離は厳密に 5.0 ステージ単位 (= 5 cm)。
cube = UsdGeom.Cube.Define(stage, "/World/ObstacleBox")
cube.CreateSizeAttr(10.0)
xf = UsdGeom.Xformable(cube.GetPrim())
xf.AddTranslateOp().Set(Gf.Vec3d(12.5, 0.0, 10.0))
UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

# 環境を再認識させるためロボットを close せず新しい GeometricScene か reload を使う
robot.scene.add_environment("/World/ObstacleBox")
robot.scene.finalize()

pairs = robot.compute_clearances(scope="environment", max_distance=10.0)
print("(main) compute_clearances(max_distance=10.0) count:", len(pairs))
for pair in pairs:
    print(f"  pair={pair.names}, sep={pair.separation}, pt_a={pair.point_a}, pt_b={pair.point_b}")

# 念のため max_distance=100 でも確認 (もし 100 倍換算されていたらここで出る)
pairs_100 = robot.compute_clearances(scope="environment", max_distance=100.0)
print("(main) compute_clearances(max_distance=100.0) count:", len(pairs_100))
for pair in pairs_100:
    print(f"  pair={pair.names}, sep={pair.separation}")

robot.close()
print("U-02 CHECK COMPLETED.")
simulation_app.close()
