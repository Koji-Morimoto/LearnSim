"""`myext.robot.geometric_newton_moreclean` の純粋単体テスト (Kit 非起動: NumPy + OpenUSD + Newton)。"""

from __future__ import annotations

import inspect
import os
import sys
import tempfile
import unittest
from pathlib import Path


def _bootstrap_isaac_bundles() -> None:
    sys.path[:] = [p for p in sys.path if "BuiltOpenUSD" not in p]
    ext_root = Path(__file__).resolve().parents[1]
    for root in (ext_root.parents[2], Path(r"C:\isaacsim-6.2.0")):
        if not (root / "exts" / "isaacsim.pip.newton" / "pip_prebundle").exists():
            continue
        extra: list[Path] = [
            root / "exts" / "isaacsim.pip.newton" / "pip_prebundle",
            root / "exts" / "omni.pip.compute" / "pip_prebundle",
        ]
        for pattern in ("omni.kit.pip_archive-*", "omni.warp.core-*", "omni.usd.libs-*"):
            for match in sorted((root / "extscache").glob(pattern)):
                if (match / "pip_prebundle").is_dir():
                    extra.append(match / "pip_prebundle")
                extra.append(match)
                bin_dir = match / "bin"
                if pattern.startswith("omni.usd.libs") and bin_dir.is_dir():
                    try:
                        os.add_dll_directory(str(bin_dir))
                    except Exception:
                        pass
                    os.environ["PATH"] = str(bin_dir) + os.pathsep + os.environ.get("PATH", "")
        for p in reversed(extra):
            sp = str(p)
            if p.exists() and sp not in sys.path:
                sys.path.insert(0, sp)
        break


_bootstrap_isaac_bundles()

import numpy as np  # noqa: E402
import warp as wp  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

if os.environ.get("WARP_CACHE_PATH"):
    wp.config.kernel_cache_dir = os.environ["WARP_CACHE_PATH"]

EXT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if EXT_ROOT not in sys.path:
    sys.path.insert(0, EXT_ROOT)

from myext.robot.geometric_newton_moreclean import (  # noqa: E402
    CpuFabricPipeline,
    GeometricRobot,
    GeometricVisualStyle,
    GpuFabricPipeline,
    IKSolverConfig,
    MDHParameters,
    MDHRow,
    UsdOnlyPipeline,
)
from myext.robot.geometric_newton_moreclean import transforms as tf  # noqa: E402


def _six_axis_mdh() -> MDHParameters:
    pi = np.pi
    lim = dict(lower_limit=-pi, upper_limit=pi)
    return MDHParameters(
        rows=[
            MDHRow(alpha=0.0, a=0.0, theta=0.0, d=0.40, **lim),
            MDHRow(alpha=-pi / 2, a=0.05, theta=-pi / 2, d=0.0, **lim),
            MDHRow(alpha=0.0, a=0.45, theta=0.0, d=0.0, **lim),
            MDHRow(alpha=-pi / 2, a=0.04, theta=0.0, d=0.42, **lim),
            MDHRow(alpha=pi / 2, a=0.0, theta=0.0, d=0.0, **lim),
            MDHRow(alpha=-pi / 2, a=0.0, theta=0.0, d=0.10, **lim),
        ],
        tool=tf.translation(z=0.08),
        name="six_axis",
    )


class TestCleanArchitectureAndPureRuntime(unittest.TestCase):
    def test_constructor_flags_consolidated_and_physx_removed(self) -> None:
        """旧版の 5 つの実行・干渉フラグと PhysX バックエンドが物理的に消えていることを検証する。"""
        import myext.robot.geometric_newton_moreclean as pkg
        from myext.robot.geometric_newton_moreclean.runtime.robot_view import GeometricRobotView

        robot_params = set(inspect.signature(GeometricRobot.__init__).parameters)
        view_params = set(inspect.signature(GeometricRobotView.__init__).parameters)

        removed_flags = {"collision_backend", "execution_mode", "fk_backend", "use_gpu_fabric_writer", "write_target"}
        self.assertTrue(removed_flags.isdisjoint(robot_params), f"旧フラグが残存: {removed_flags & robot_params}")
        self.assertTrue(removed_flags.isdisjoint(view_params), f"View に旧フラグが残存: {removed_flags & view_params}")
        self.assertIn("pipeline", robot_params)
        self.assertIn("pipeline", view_params)
        self.assertNotIn("GeometricCollisionChecker", pkg.__all__)
        self.assertNotIn("GeometricContactMonitor", pkg.__all__)

    def test_usd_only_pipeline_fk_ik_limits_and_binder(self) -> None:
        """Kit 外の独立 `Usd.Stage` 上で `pipeline='usd_only'`・入力正規化・IK・Binder が動作することを検証する。"""
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)

        robot = GeometricRobot.from_mdh(
            stage,
            _six_axis_mdh(),
            "/World/Robot",
            style=GeometricVisualStyle(collisions=True),
            pipeline="usd_only",
        )
        self.assertEqual(robot.pipeline, "usd_only")
        self.assertIsInstance(robot.pipeline_instance, UsdOnlyPipeline)

        # 辞書入力・ignore_unknown・clip_length・limit_policy
        robot.set_dof_positions({"joint1": 0.4, "unknown_axis": 9.9}, ignore_unknown=True)
        self.assertAlmostEqual(float(robot.get_dof_positions(dof_names="joint1")[0]), 0.4, places=7)

        robot.set_dof_positions([0.1, -0.2, 0.3], clip_length=True)
        np.testing.assert_allclose(robot.get_dof_positions()[:3], [0.1, -0.2, 0.3], atol=1e-7)

        binder = robot.bind_dofs(["joint1", "nonexistent", "joint3"], ignore_unknown=True)
        binder.set_positions([0.25, 1.23, -0.35])
        self.assertAlmostEqual(float(robot.get_dof_positions(dof_names="joint1")[0]), 0.25, places=7)
        self.assertAlmostEqual(float(robot.get_dof_positions(dof_names="joint3")[0]), -0.35, places=7)

        # リミット超過検出
        robot.limit_policy = "clip"
        robot.set_dof_positions([4.5], dof_names="joint1")
        violations = robot.get_limit_violations(include_at_limit=True)
        self.assertTrue(any(v.dof_name == "joint1" and v.exceeded and v.side == "upper" for v in violations))

        # IK ソルバー
        robot.reset_to_default_state()
        solver = robot.create_ik_solver("jacobian", robot.link_names[0], robot.link_names[-1], IKSolverConfig(max_iterations=120))
        target_q = np.array([0.3, -0.4, 0.5, -0.2, 0.3, 0.1])
        target_mat = robot.model.forward_kinematics(target_q)[-1]
        res = robot.solve_ik(solver, target_mat[:3, 3], tf.matrix_to_quat(target_mat[:3, :3]), apply=True)
        self.assertTrue(res.success)
        np.testing.assert_allclose(robot.get_link_world_matrices()[-1][:3, 3], target_mat[:3, 3], atol=1e-3)

        robot.close()
        self.assertFalse(robot.layer.is_applied())

    def test_newton_collision_and_collider_sublayer_manager(self) -> None:
        """Newton 0フレーム干渉判定およびカスタムコライダー Sublayer の挿抜・Mute/Unmute を検証する。"""
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)

        robot = GeometricRobot.from_mdh(
            stage,
            _six_axis_mdh(),
            "/World/Robot",
            style=GeometricVisualStyle(collisions=True),
            pipeline="usd_only",
        )
        robot.ignore_touching_pairs()

        tip_pos = robot.get_link_world_matrices()[-1][:3, 3]
        obs = UsdGeom.Sphere.Define(stage, "/World/Obstacle")
        obs.CreateRadiusAttr(0.12)
        obs.AddTranslateOp().Set(Gf.Vec3d(float(tip_pos[0]), float(tip_pos[1]), float(tip_pos[2])))
        UsdPhysics.CollisionAPI.Apply(obs.GetPrim())
        robot.scene.invalidate()

        hits = robot.check_collisions(scope="environment")
        self.assertGreater(len(hits), 0)

        # カスタムコライダー Sublayer でコライダー保有リンクのコライダーを無効化 -> Mute -> Detach
        target_link = next(ln for ln, cps in robot.collider_paths.items() if cps)
        target_colliders = robot.collider_paths[target_link]
        self.assertGreater(len(target_colliders), 0)

        with tempfile.TemporaryDirectory() as tmpdir:
            sub_path = os.path.join(tmpdir, "disable_tip.usda")
            sub_layer = Sdf.Layer.CreateNew(sub_path)
            sub_stage = Usd.Stage.Open(sub_layer)
            for cp in target_colliders:
                over = sub_stage.OverridePrim(cp)
                UsdPhysics.CollisionAPI.Apply(over).CreateCollisionEnabledAttr(False)
            sub_layer.Save()

            robot.attach_collider_layer(sub_path)
            self.assertEqual(len(robot.collider_paths[target_link]), 0)

            robot.set_collider_layer_enabled(sub_path, False)
            self.assertGreater(len(robot.collider_paths[target_link]), 0)

            robot.detach_collider_layer(sub_path)
            self.assertEqual(len(robot.collider_layers), 0)

        # パイプライン型の確認
        self.assertIsInstance(CpuFabricPipeline(), CpuFabricPipeline)
        self.assertIsInstance(GpuFabricPipeline(), GpuFabricPipeline)
        robot.close()

    def test_excessive_defenses_removed_and_component_unified(self) -> None:
        """`moreclean` で暗黙フォールバック・旧 kinematic モード・ダックタイピング防衛が除去され、Component 正規化が動作することを検証する。"""
        import ast
        from typing import get_args
        from myext.robot.geometric_newton_moreclean import CollisionMode, GeometricRobotModel

        # 1. パイプラインに暗黙の多段フォールバック属性が無いこと
        cpu_pipe = CpuFabricPipeline()
        gpu_pipe = GpuFabricPipeline()
        self.assertFalse(hasattr(cpu_pipe, "_fabric_failed"))
        self.assertFalse(hasattr(gpu_pipe, "_cpu_fallback"))
        self.assertFalse(hasattr(gpu_pipe, "_gpu_failed"))

        # 2. 削除済み PhysX ContactReport 専用の `"kinematic"` が `CollisionMode` から消えていること
        self.assertEqual(get_args(CollisionMode), ("none", "static"))

        # 3. `collision/` と `runtime/` から `hasattr` / `getattr` ダックタイピング防衛が 0 件になっていること
        pkg_dir = Path(EXT_ROOT) / "myext" / "robot" / "geometric_newton_moreclean"
        for sub in ("collision", "runtime"):
            for py_file in (pkg_dir / sub).glob("*.py"):
                tree = ast.parse(py_file.read_text(encoding="utf-8"))
                ducks = [
                    n.lineno
                    for n in ast.walk(tree)
                    if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in ("hasattr", "getattr")
                ]
                self.assertEqual(ducks, [], f"{py_file.name} に hasattr/getattr が残存: {ducks}")

        # 4. 統合された `GeometricRobotComponent.set_dof_positions` が辞書・dof_names・配列すべてで正しく動くこと
        base_m = _six_axis_mdh().to_model()
        comp_model = GeometricRobotModel(
            name="split_arm",
            links=base_m.links,
            joints=base_m.joints,
            root_link=base_m.root_link,
            components={
                "shoulder": tuple(lk.name for lk in base_m.links[1:4]),
                "wrist": tuple(lk.name for lk in base_m.links[4:]),
            },
        )
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        robot = GeometricRobot.from_model(stage, comp_model, "/World/SplitArm", pipeline="usd_only")
        wrist = robot.get_component("wrist")
        wrist.set_dof_positions({"joint4": 0.35, "joint1": 9.9}, ignore_unknown=True)
        self.assertAlmostEqual(float(robot.get_dof_positions(dof_names="joint4")[0]), 0.35, places=7)
        self.assertAlmostEqual(float(robot.get_dof_positions(dof_names="joint1")[0]), 0.0, places=7)
        wrist.set_dof_positions([0.15, -0.25, 0.45, 9.9], dof_names=["joint4", "joint5", "joint6"], clip_length=True)
        np.testing.assert_allclose(wrist.get_dof_positions(), [0.15, -0.25, 0.45], atol=1e-7)
        robot.close()


if __name__ == "__main__":
    unittest.main()
