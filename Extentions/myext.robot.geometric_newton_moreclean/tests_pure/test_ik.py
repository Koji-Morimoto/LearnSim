"""IK ソルバーのテスト(numpy だけ)。ikpy が入っていれば IKPySolver も試す(無ければそのテストだけ飛ばす)。"""

from __future__ import annotations

import unittest

import numpy as np
from helpers import FRANKA_URDF, six_axis_mdh

from myext.robot.geometric_newton_moreclean.model import (
    ChainIKSolver,
    GeometricJointSpec,
    GeometricLinkSpec,
    GeometricMimicSpec,
    GeometricRobotModel,
    IKResult,
    IKSolver,
    IKSolverConfig,
    JacobianIKSolver,
    UrdfSource,
    available_ik_solvers,
    create_ik_solver,
    register_ik_solver,
)
from myext.robot.geometric_newton_moreclean.model import transforms as tf

try:
    import ikpy  # noqa: F401

    HAS_IKPY = True
except ImportError:
    HAS_IKPY = False


def mimic_arm() -> GeometricRobotModel:
    """5 関節のうち 3 番目が 2 番目に従う腕(鎖の途中に mimic がある)。"""
    links = tuple(GeometricLinkSpec(f"l{i}") for i in range(6))
    lim = dict(lower_limit=-2.0, upper_limit=2.0)
    joints = (
        GeometricJointSpec("j1", "revolute", "l0", "l1", parent_frame=tf.translation(z=0.2), axis=(0, 0, 1), **lim),
        GeometricJointSpec("j2", "revolute", "l1", "l2", parent_frame=tf.translation(z=0.1), axis=(0, 1, 0), **lim),
        GeometricJointSpec("j3", "revolute", "l2", "l3", parent_frame=tf.translation(x=0.3), axis=(0, 1, 0), mimic=GeometricMimicSpec("j2", -1.5, 0.2), **lim),
        GeometricJointSpec("j4", "revolute", "l3", "l4", parent_frame=tf.translation(x=0.3), axis=(1, 0, 0), **lim),
        GeometricJointSpec("j5", "prismatic", "l4", "l5", parent_frame=tf.translation(x=0.1), axis=(1, 0, 0), lower_limit=0.0, upper_limit=0.2),
    )
    return GeometricRobotModel("mimic_arm", links, joints)


class JacobianSolverTest(unittest.TestCase):
    def test_reaches_reachable_poses(self) -> None:
        chain = six_axis_mdh().to_model().get_kinematic_chain("link0", "tool")
        solver = JacobianIKSolver(chain)
        rng = np.random.default_rng(0)
        for _ in range(25):
            truth = rng.uniform(-2.5, 2.5, size=6)
            target = chain.forward_kinematics(truth)
            result = solver.solve(target[:3, 3], tf.matrix_to_quat(target[:3, :3]), seed=np.zeros(6))
            self.assertTrue(result.success, f"pos {result.position_error} rot {result.orientation_error}")
            reached = chain.forward_kinematics(result.dof_positions)
            np.testing.assert_allclose(reached[:3, 3], target[:3, 3], atol=2e-5)
            self.assertTrue(np.all(result.dof_positions >= chain.lower_limits - 1e-12))
            self.assertTrue(np.all(result.dof_positions <= chain.upper_limits + 1e-12))

    def test_same_input_gives_same_answer(self) -> None:
        chain = six_axis_mdh().to_model().get_kinematic_chain("link0", "tool")
        target = chain.forward_kinematics(np.array([0.4, -0.8, 1.1, 0.3, 0.9, -0.2]))
        a = JacobianIKSolver(chain).solve(target[:3, 3], target[:3, :3])
        b = JacobianIKSolver(chain).solve(target[:3, 3], target[:3, :3])
        np.testing.assert_array_equal(a.dof_positions, b.dof_positions)

    def test_unreachable_reports_failure(self) -> None:
        chain = six_axis_mdh().to_model().get_kinematic_chain("link0", "tool")
        result = JacobianIKSolver(chain, IKSolverConfig(num_restarts=1)).solve(np.array([5.0, 0.0, 0.0]))
        self.assertFalse(result.success)
        self.assertGreater(result.position_error, 3.0)

    def test_position_only(self) -> None:
        chain = six_axis_mdh().to_model().get_kinematic_chain("link0", "tool")
        target = chain.forward_kinematics(np.array([0.2, -0.5, 0.8, 0.1, 0.4, 0.0]))
        for solver in (
            JacobianIKSolver(chain, IKSolverConfig(orientation_mode="none")),
            JacobianIKSolver(chain),  # 向きを渡さなければ位置だけになる
        ):
            result = solver.solve(target[:3, 3], None if solver.config.orientation_mode == "full" else target[:3, :3])
            self.assertTrue(result.success)
            self.assertEqual(result.orientation_error, 0.0)

    def test_inactive_dofs_keep_seed(self) -> None:
        chain = six_axis_mdh().to_model().get_kinematic_chain("link0", "tool")
        seed = np.array([0.1, -0.4, 0.6, 0.77, 0.3, -0.55])
        truth = seed + np.array([0.3, -0.2, 0.25, 0.0, 0.0, 0.0])
        target = chain.forward_kinematics(truth)
        solver = JacobianIKSolver(chain, IKSolverConfig(active_dof_mask=[True, True, True, False, False, False], orientation_mode="none"))
        self.assertEqual(solver.get_active_dofs(), [True, True, True, False, False, False])
        result = solver.solve(target[:3, 3], seed=seed)
        self.assertTrue(result.success)
        np.testing.assert_array_equal(result.dof_positions[3:], seed[3:])
        # 後から名前で変える
        solver.set_active_dofs(["joint1", "joint2", "joint3", "joint5"])
        self.assertEqual(solver.get_active_dofs(), [True, True, True, False, True, False])
        result = solver.solve(target[:3, 3], seed=seed)
        self.assertEqual(result.dof_positions[3], seed[3])
        self.assertEqual(result.dof_positions[5], seed[5])
        with self.assertRaises(KeyError):
            solver.set_active_dofs(["nope"])
        with self.assertRaises(ValueError):
            solver.set_active_dofs([True, False])

    def test_mimic_inside_chain_is_satisfied_exactly(self) -> None:
        model = mimic_arm()
        chain = model.get_kinematic_chain("l0", "l5")
        self.assertEqual(chain.variable_names, ("j1", "j2", "j4", "j5"))
        solver = JacobianIKSolver(chain, IKSolverConfig(orientation_mode="none"))
        rng = np.random.default_rng(1)
        for _ in range(15):
            truth = rng.uniform(chain.lower_limits, chain.upper_limits)
            target = chain.forward_kinematics(truth)
            result = solver.solve(target[:3, 3], seed=np.zeros(4))
            self.assertTrue(result.success, result.position_error)
            # 解をモデルの全 DOF に戻すと、従動軸は必ず mimic の式どおりで、手先も目標に来ている
            full = np.zeros(model.num_dofs)
            full[chain.dof_indices] = result.dof_positions
            full = model.resolve_mimic(full)
            self.assertAlmostEqual(full[2], -1.5 * full[1] + 0.2, places=12)
            np.testing.assert_allclose(model.forward_kinematics(full)[model.get_link_index("l5")][:3, 3], target[:3, 3], atol=2e-5)

    def test_registry(self) -> None:
        chain = six_axis_mdh().to_model().get_kinematic_chain("link0", "tool")
        self.assertIsInstance(create_ik_solver("jacobian", chain), JacobianIKSolver)

        class Dummy(ChainIKSolver):
            def solve(self, target_position, target_orientation=None, *, seed=None):
                return self._result(self._seed(seed), self._target_matrix(target_position, target_orientation), 0, False)

        register_ik_solver("dummy", Dummy)
        self.assertIn("dummy", available_ik_solvers())
        self.assertIsInstance(create_ik_solver("dummy", chain), Dummy)
        with self.assertRaises(KeyError):
            create_ik_solver("nope", chain)


@unittest.skipUnless(HAS_IKPY, "ikpy が入っていない")
class IKPySolverTest(unittest.TestCase):
    def test_reaches_reachable_poses(self) -> None:
        chain = UrdfSource(FRANKA_URDF).to_model().get_kinematic_chain("panda_link0", "panda_hand")
        solver = create_ik_solver("ikpy", chain, IKSolverConfig(position_tolerance=1e-3, orientation_tolerance=1e-2))
        rng = np.random.default_rng(0)
        ok = 0
        for _ in range(10):
            truth = rng.uniform(chain.lower_limits, chain.upper_limits)
            target = chain.forward_kinematics(truth)
            result = solver.solve(target[:3, 3], target[:3, :3], seed=truth + rng.normal(scale=0.2, size=7))
            ok += result.success
        self.assertGreaterEqual(ok, 8)

    def test_mask_keeps_seed(self) -> None:
        chain = six_axis_mdh().to_model().get_kinematic_chain("link0", "tool")
        seed = np.array([0.1, -0.4, 0.6, 0.77, 0.3, -0.55])
        target = chain.forward_kinematics(seed + np.array([0.3, -0.2, 0.25, 0.0, 0.0, 0.0]))
        solver = create_ik_solver("ikpy", chain, IKSolverConfig(active_dof_mask=[True, True, True, False, False, False], orientation_mode="none", position_tolerance=1e-3))
        result = solver.solve(target[:3, 3], seed=seed)
        self.assertTrue(result.success, result.position_error)
        np.testing.assert_array_equal(result.dof_positions[3:], seed[3:])

    def test_rejects_mimic_inside_chain(self) -> None:
        with self.assertRaises(ValueError):
            create_ik_solver("ikpy", mimic_arm().get_kinematic_chain("l0", "l5"))


class CustomNonChainIKAdapterTest(unittest.TestCase):
    """`KinematicChain` を一切使わない自前 IK アダプタ (外部 DLL 風 / SciPy / NVIDIA Lula) の汎用 IF 検証。"""

    def _import_demo(self):
        import sys
        from pathlib import Path

        demo_dir = Path(__file__).resolve().parents[1] / "demo"
        if demo_dir.as_posix() not in sys.path:
            sys.path.insert(0, demo_dir.as_posix())
        import demo_07_custom_ik_adapters as mod

        return mod

    def test_external_dll_analytic_adapter_without_kinematic_chain(self) -> None:
        mod = self._import_demo()
        model = mod.build_demo_3r_model()
        ee_idx = model.get_link_index("ee")
        q_truth = np.array([0.45, -0.55, 0.90])
        target_pos = model.forward_kinematics(q_truth)[ee_idx][:3, 3]

        solver = mod.ExternalDllAnalyticIKSolver(
            mod._make_simulated_vendor_dll_func(),
            base_link="base",
            dof_names=("j1", "j2", "j3"),
            elbow_up=False,
        )
        self.assertIsInstance(solver, IKSolver)
        self.assertFalse(hasattr(solver, "chain"))
        self.assertIsNone(solver.dof_indices)
        self.assertIsNone(solver.structure_source)
        res = solver.solve(target_pos)
        self.assertTrue(res.success)
        reached = model.forward_kinematics(res.dof_positions)[ee_idx][:3, 3]
        np.testing.assert_allclose(reached, target_pos, atol=1e-10)

        # 到達不能点は failure を返す
        fail = solver.solve(np.array([5.0, 0.0, 0.0]), seed=np.array([0.1, 0.2, 0.3]))
        self.assertFalse(fail.success)
        np.testing.assert_allclose(fail.dof_positions, [0.1, 0.2, 0.3])

    def test_scipy_least_squares_adapter_without_kinematic_chain(self) -> None:
        try:
            import scipy.optimize  # noqa: F401
        except ImportError:
            self.skipTest("scipy が入っていない")
        mod = self._import_demo()
        model = mod.build_demo_3r_model()
        ee_idx = model.get_link_index("ee")
        q_truth = np.array([-0.6, -0.35, 0.8])
        target_pos = model.forward_kinematics(q_truth)[ee_idx][:3, 3]

        solver = mod.SciPyLeastSquaresIKSolver(
            fk_fn=lambda q: model.forward_kinematics(q)[ee_idx],
            base_link="base",
            dof_names=("j1", "j2", "j3"),
            lower_limits=model.dof_lower_limits,
            upper_limits=model.dof_upper_limits,
        )
        self.assertIsInstance(solver, IKSolver)
        res = solver.solve(target_pos, seed=np.zeros(3))
        self.assertTrue(res.success, res.message)
        self.assertLess(res.position_error, 1e-4)

    def test_lula_adapter_without_kinematic_chain(self) -> None:
        try:
            import lula  # noqa: F401
        except ImportError:
            self.skipTest("lula が入っていない")
        mod = self._import_demo()
        model = mod.build_demo_3r_model()
        ee_idx = model.get_link_index("ee")
        q_truth = np.array([0.45, -0.55, 0.90])
        target_pos = model.forward_kinematics(q_truth)[ee_idx][:3, 3]

        solver = mod.LulaIKSolver(
            urdf_xml=model.to_urdf(),
            robot_description_yaml=mod.build_lula_yaml_for_3r(),
            target_frame="ee",
            ignore_orientation=True,
        )
        self.assertIsInstance(solver, IKSolver)
        self.assertEqual(solver.base_link, "base")
        self.assertEqual(solver.dof_names, ("j1", "j2", "j3"))
        res = solver.solve(target_pos, seed=np.zeros(3))
        self.assertTrue(res.success, res.message)
        reached = model.forward_kinematics(res.dof_positions)[ee_idx][:3, 3]
        np.testing.assert_allclose(reached, target_pos, atol=1e-3)

    def test_robot_solve_ik_accepts_non_chain_adapters_with_base_and_world_frames(self) -> None:
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest("pxr が入っていない")
        from myext.robot.geometric_newton_moreclean.runtime.robot import GeometricRobot

        mod = self._import_demo()
        model = mod.build_demo_3r_model()
        stage = Usd.Stage.CreateInMemory()
        base_tf = tf.make_transform(tf.rotation_about_axis((0, 0, 1), 0.5), np.array([1.2, -0.4, 0.3]))
        robot = GeometricRobot.from_model(stage, model, "/World/Arm", base_transform=base_tf, pipeline="usd_only")
        try:
            q_truth = np.array([0.4, -0.5, 0.85])
            ee_idx = model.get_link_index("ee")
            target_world = (base_tf @ model.forward_kinematics(q_truth)[ee_idx])[:3, 3]

            # base_link="base": GeometricRobot.solve_ik がワールド→base 変換と dof_names 解決を自動実行
            dll_solver = mod.ExternalDllAnalyticIKSolver(
                mod._make_simulated_vendor_dll_func(),
                base_link="base",
                dof_names=("j1", "j2", "j3"),
                elbow_up=False,
            )
            res = robot.solve_ik(dll_solver, target_world, apply=True)
            self.assertTrue(res.success)
            actual_ee, _ = robot.links["ee"].get_world_pose()
            np.testing.assert_allclose(actual_ee, target_world, atol=1e-6)

            # base_link=None: ワールド座標そのまま受け取る外部ソルバーもそのまま動作
            class WorldFrameStub(IKSolver):
                @property
                def base_link(self):
                    return None

                @property
                def dof_names(self):
                    return ("j3", "j1", "j2")  # あえてロボットと異なる順で返しても名前で正しく割り当てられる

                def solve(self, target_position, target_orientation=None, *, seed=None):
                    # ワールド座標が未変換のまま届くことを確認
                    np.testing.assert_allclose(target_position, target_world, atol=1e-12)
                    return IKResult(np.array([q_truth[2], q_truth[0], q_truth[1]]), True, 0.0, 0.0)

            res_w = robot.solve_ik(WorldFrameStub(), target_world, apply=True)
            self.assertTrue(res_w.success)
            np.testing.assert_allclose(robot.get_dof_positions(), q_truth, atol=1e-12)
        finally:
            robot.close()


if __name__ == "__main__":
    unittest.main()

