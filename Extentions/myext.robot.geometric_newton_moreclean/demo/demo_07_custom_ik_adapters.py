"""Demo 07: KinematicChain を使わない自前 IK アダプタ 3 種の実装サンプル (Strategy + Adapter パターン)。

このサンプルが実証すること:
    `GeometricRobot.solve_ik(solver, target_position, target_orientation)` は
    抽象基底 `IKSolver` の最小契約 (`base_link` / `dof_names` / `solve()`) だけに依存している。
    そのため、`KinematicChain` を全く使わない外部ライブラリ・外部 DLL・解析解ソルバーでも、
    ライブラリ固有の事情 (C ABI / 単位 / 軸符号 / YAML・URDF / 分岐選択 / 最適化ハイパーパラメータ) を
    各アダプタクラスの内部へ完全にカプセル化したまま、同一の `robot.solve_ik(...)` で差し替えて使える。

収録する 3 つのアダプタ実装 (すべて `KinematicChain` 不使用):
    1. `ExternalDllAnalyticIKSolver` : ロボット構造が内部に焼き込まれた外部 C DLL (`ctypes` ABI 相当) の解析 IK
       - 固有事情 (DLL 側が度 [deg]・符号反転・elbow_up 分岐フラグを要求) をクラス内へ隠蔽
    2. `LulaIKSolver`                : NVIDIA Lula (`lula.compute_ik_ccd`) の C++ CCD IK アダプタ
       - 固有事情 (URDF + Lula YAML 読込・`lula.Pose3` / `Rotation3`・`CyclicCoordDescentIkConfig`) をクラス内へ隠蔽
    3. `SciPyLeastSquaresIKSolver`   : `scipy.optimize.least_squares` (TRF 信頼領域法) の数値 IK アダプタ
       - 固有事情 (`method` / `ftol` / `xtol` / `gtol` / 残差ベクトル化 / 境界制約) をクラス内へ隠蔽

実行方法 (純 Python / Isaac Sim どちらでも動作):
    C:\\isaacsim-6.2.0\\python.bat extsUser\\Extentions\\myext.robot.geometric_newton_moreclean\\demo\\demo_07_custom_ik_adapters.py --no-ros-env
"""

from __future__ import annotations

import ctypes
import math
import sys
from pathlib import Path
from typing import Callable, Sequence

import numpy as np

# スクリプト単体実行時にも `myext.robot.geometric_newton_moreclean` を解決できるようにする
_EXT_ROOT = Path(__file__).resolve().parents[1]
if _EXT_ROOT.as_posix() not in sys.path:
    sys.path.insert(0, _EXT_ROOT.as_posix())

from myext.robot.geometric_newton_moreclean.model import (
    GeometricJointSpec,
    GeometricLinkSpec,
    GeometricRobotModel,
    IKResult,
    IKSolver,
    transforms as tf,
)


# ==============================================================================
# サンプル 1: 外部 C DLL 風ブラックボックス解析 IK (`KinematicChain` 不使用)
# ==============================================================================

# 外部ベンダー DLL の C 関数シグネチャを模擬:
#   int vendor_solve_3r_ik_deg(double tx, double ty, double tz, int elbow_up, double* out_q_deg)
_VENDOR_C_FUNC_TYPE = ctypes.CFUNCTYPE(
    ctypes.c_int,
    ctypes.c_double,
    ctypes.c_double,
    ctypes.c_double,
    ctypes.c_int,
    ctypes.POINTER(ctypes.c_double),
)


def _make_simulated_vendor_dll_func(d1: float = 0.20, l1: float = 0.35, l2: float = 0.30):
    """ロボット寸法 `(d1, l1, l2)` がすでに内部へ埋め込まれた外部 DLL 関数を `ctypes` C コールバックで模擬する。

    ベンダー固有のクセ (意図的に `GeometricRobot` 規約と異なる仕様にしている):
        - 出力角度がラジアンではなく **度 [deg]**
        - 第 2 関節の回転符号がロボット USD と **逆符号** (`q2_vendor = -q2_robot`)
        - 姿勢の分岐を整数フラグ `elbow_up` (0 or 1) で選ぶ
    """

    @_VENDOR_C_FUNC_TYPE
    def _c_solve_3r_deg(tx: float, ty: float, tz: float, elbow_up: int, out_deg) -> int:
        r = math.hypot(tx, ty)
        z = tz - d1
        dist2 = r * r + z * z
        cos_q3 = (dist2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
        if cos_q3 < -1.0 - 1e-9 or cos_q3 > 1.0 + 1e-9:
            return 0  # 到達不能
        cos_q3 = max(-1.0, min(1.0, cos_q3))
        sin_q3 = math.sqrt(max(0.0, 1.0 - cos_q3 * cos_q3))
        if elbow_up:
            sin_q3 = -sin_q3
        q1 = math.atan2(ty, tx)
        q3 = math.atan2(sin_q3, cos_q3)
        # Y 軸まわり回転 (右ねじ) で X-Z 平面の目標 (r, z) へ到達する角度:
        #   tip = (l1*cos(q2) + l2*cos(q2+q3), 0, -l1*sin(q2) - l2*sin(q2+q3))
        #   → -z = (l1 + l2*cos(q3))*sin(q2) + (l2*sin(q3))*cos(q2)
        q2 = math.atan2(-z, r) - math.atan2(l2 * sin_q3, l1 + l2 * cos_q3)
        # ベンダー固有規約: 度 [deg] かつ第 2 軸のみ符号反転
        out_deg[0] = math.degrees(q1)
        out_deg[1] = -math.degrees(q2)
        out_deg[2] = math.degrees(q3)
        return 1

    return _c_solve_3r_deg


class ExternalDllAnalyticIKSolver(IKSolver):
    """外部 DLL (`ctypes.CDLL`) をラップする `KinematicChain` 不使用の IK アダプタ。

    呼び出し側 (`robot.solve_ik(solver, target_pos)`) は DLL の存在・度↔ラジアン変換・
    第 2 軸の符号反転・`elbow_up` 分岐フラグを一切意識せずに使える。
    """

    def __init__(
        self,
        dll_solve_fn,
        *,
        base_link: str | None = "base",
        dof_names: Sequence[str] = ("j1", "j2", "j3"),
        elbow_up: bool = True,
    ) -> None:
        self._dll_fn = dll_solve_fn
        self._base_link = base_link
        self._dof_names = tuple(dof_names)
        self._elbow_up = bool(elbow_up)
        # 出力バッファを事前確保し、毎回の ctypes 確保コストを抑える
        self._out_buf = (ctypes.c_double * 3)()

    @property
    def base_link(self) -> str | None:
        return self._base_link

    @property
    def dof_names(self) -> tuple[str, ...]:
        return self._dof_names

    @property
    def elbow_up(self) -> bool:
        """DLL 固有の解分岐フラグ (このアダプタ固有の設定)。"""
        return self._elbow_up

    @elbow_up.setter
    def elbow_up(self, value: bool) -> None:
        self._elbow_up = bool(value)

    def solve(
        self,
        target_position: np.ndarray,
        target_orientation: np.ndarray | None = None,
        *,
        seed: np.ndarray | None = None,
    ) -> IKResult:
        p = np.asarray(target_position, dtype=float).reshape(3)
        ok = bool(self._dll_fn(float(p[0]), float(p[1]), float(p[2]), 1 if self._elbow_up else 0, self._out_buf))
        if not ok:
            fallback = np.zeros(3) if seed is None else np.asarray(seed, dtype=float).reshape(3)
            return IKResult(fallback, False, float("inf"), 0.0, iterations=1, message="DLL: target unreachable")
        # ベンダー固有規約 (deg + 第 2 軸反転) をロボット標準規約 (rad) へ内部変換して返す
        q_rad = np.array(
            [
                math.radians(self._out_buf[0]),
                -math.radians(self._out_buf[1]),
                math.radians(self._out_buf[2]),
            ],
            dtype=float,
        )
        return IKResult(q_rad, True, 0.0, 0.0, iterations=1, message="DLL analytic OK")


# ==============================================================================
# サンプル 2: NVIDIA Lula (`lula.compute_ik_ccd`) アダプタ (`KinematicChain` 不使用)
# ==============================================================================


class LulaIKSolver(IKSolver):
    """Isaac Sim 同梱の NVIDIA Lula C++ CCD IK (`lula.compute_ik_ccd`) をラップするアダプタ。

    Lula 固有の事情 (URDF / RobotDescription YAML の読込、`lula.Pose3` / `lula.Rotation3` 変換、
    `CyclicCoordDescentIkConfig`、C-Space 座標名) をすべてこのクラス内部へカプセル化する。
    """

    def __init__(
        self,
        urdf_xml: str,
        robot_description_yaml: str,
        target_frame: str,
        *,
        base_link: str | None = None,
        dof_names: Sequence[str] | None = None,
        position_tolerance: float = 1e-4,
        orientation_tolerance: float = 1e-3,
        max_num_descents: int = 12,
        ccd_position_weight: float = 1.0,
        ccd_orientation_weight: float = 1.0,
        ignore_orientation: bool = False,
    ) -> None:
        import xml.etree.ElementTree as ET
        import lula

        self._lula = lula
        # Lula 固有の事情をアダプタ内部に隠蔽する例:
        # `GeometricRobotModel.to_urdf()` は動力学を持たないため `velocity="0"` を出力するが、
        # Lula は `velocity > 0` を厳格に要求するため、読み込み前にここで正値へ補正する。
        root = ET.fromstring(urdf_xml)
        for lim in root.findall(".//limit"):
            if float(lim.attrib.get("velocity", "0")) <= 0.0:
                lim.attrib["velocity"] = "1.0"
            if float(lim.attrib.get("effort", "0")) <= 0.0:
                lim.attrib["effort"] = "1.0"
        sanitized_urdf = ET.tostring(root, encoding="unicode")

        self._robot_desc = lula.load_robot_from_memory(robot_description_yaml, sanitized_urdf)
        self._kin = self._robot_desc.kinematics()
        self._target_frame = str(target_frame)
        self._base_link = self._kin.base_frame_name() if base_link is None else base_link
        # Lula 側の C-space 座標名とロボット側 DOF 名の対応付けもクラス内で完結させる
        n_cspace = self._robot_desc.num_c_space_coords()
        lula_names = tuple(self._robot_desc.c_space_coord_name(i) for i in range(n_cspace))
        self._dof_names = lula_names if dof_names is None else tuple(dof_names)
        if len(self._dof_names) != n_cspace:
            raise ValueError(f"dof_names の長さ ({len(self._dof_names)}) が Lula の C-space 数 ({n_cspace}) と一致しません")

        cfg = lula.CyclicCoordDescentIkConfig()
        cfg.position_tolerance = float(position_tolerance)
        cfg.orientation_tolerance = float(orientation_tolerance)
        cfg.max_num_descents = int(max_num_descents)
        cfg.ccd_position_weight = float(ccd_position_weight)
        cfg.ccd_orientation_weight = 0.0 if ignore_orientation else float(ccd_orientation_weight)
        cfg.bfgs_orientation_weight = 0.0 if ignore_orientation else 100.0
        self._ik_config = cfg
        self._ori_tol = float(orientation_tolerance)
        self._ignore_orientation = bool(ignore_orientation)

    @property
    def base_link(self) -> str | None:
        return self._base_link

    @property
    def dof_names(self) -> tuple[str, ...]:
        return self._dof_names

    def solve(
        self,
        target_position: np.ndarray,
        target_orientation: np.ndarray | None = None,
        *,
        seed: np.ndarray | None = None,
    ) -> IKResult:
        lula = self._lula
        target = self._target_matrix(target_position, target_orientation)
        use_rot = (not self._ignore_orientation) and (target_orientation is not None)
        rot = lula.Rotation3(target[:3, :3])
        pose = lula.Pose3(rot, target[:3, 3])

        # `CyclicCoordDescentIkConfig` の初期シードと姿勢重みをこの呼び出し用に反映。
        # Lula は CCD 段と BFGS 段の 2 段階で姿勢重みを持つ (`bfgs_orientation_weight` 既定=100.0) ため、
        # 位置のみ IK では両方の重みを 0 に落とす必要がある (この Lula 固有仕様もアダプタ内へ隠蔽)。
        cfg = self._ik_config
        cfg.ccd_orientation_weight = 0.05 if use_rot else 0.0
        cfg.bfgs_orientation_weight = 100.0 if use_rot else 0.0
        cfg.orientation_tolerance = float(self._ori_tol) if use_rot else 1e6
        if seed is not None:
            cfg.cspace_seeds = [np.asarray(seed, dtype=float).reshape(-1)]

        res = lula.compute_ik_ccd(self._kin, pose, self._target_frame, cfg)
        q = np.asarray(res.cspace_position, dtype=float).reshape(-1)
        return IKResult(
            dof_positions=q,
            success=bool(res.success),
            position_error=float(res.position_error),
            orientation_error=float(res.orientation_error) if use_rot else 0.0,
            iterations=int(res.num_descents),
            message="Lula CCD OK" if res.success else "Lula CCD failed",
        )


# ==============================================================================
# サンプル 3: SciPy `scipy.optimize.least_squares` アダプタ (`KinematicChain` 不使用)
# ==============================================================================


class SciPyLeastSquaresIKSolver(IKSolver):
    """`scipy.optimize.least_squares` (TRF / Dogbox) を使う汎用数値 IK アダプタ (`KinematicChain` 不使用)。

    任意の順運動学関数 `fk_fn(q) -> 4x4 同次変換行列` と可動範囲だけで動作し、
    SciPy 固有の引数 (`method`, `ftol`, `xtol`, `gtol`, `max_nfev`, 姿勢重み) をクラス内部へ閉じ込める。
    """

    def __init__(
        self,
        fk_fn: Callable[[np.ndarray], np.ndarray],
        *,
        base_link: str | None,
        dof_names: Sequence[str],
        lower_limits: Sequence[float] | None = None,
        upper_limits: Sequence[float] | None = None,
        method: str = "trf",
        orientation_weight: float = 0.5,
        position_tolerance: float = 1e-4,
        orientation_tolerance: float = 1e-3,
        max_nfev: int = 200,
    ) -> None:
        self._fk_fn = fk_fn
        self._base_link = base_link
        self._dof_names = tuple(dof_names)
        n = len(self._dof_names)
        self._lower = np.full(n, -np.inf, dtype=float) if lower_limits is None else np.asarray(lower_limits, dtype=float)
        self._upper = np.full(n, np.inf, dtype=float) if upper_limits is None else np.asarray(upper_limits, dtype=float)
        self._method = str(method)
        self._ori_weight = float(orientation_weight)
        self._pos_tol = float(position_tolerance)
        self._ori_tol = float(orientation_tolerance)
        self._max_nfev = int(max_nfev)

    @property
    def base_link(self) -> str | None:
        return self._base_link

    @property
    def dof_names(self) -> tuple[str, ...]:
        return self._dof_names

    def solve(
        self,
        target_position: np.ndarray,
        target_orientation: np.ndarray | None = None,
        *,
        seed: np.ndarray | None = None,
    ) -> IKResult:
        from scipy.optimize import least_squares

        target = self._target_matrix(target_position, target_orientation)
        use_rot = target_orientation is not None
        n = len(self._dof_names)
        x0 = np.clip(np.zeros(n) if seed is None else np.asarray(seed, dtype=float).reshape(n), self._lower, self._upper)

        def _residual(q: np.ndarray) -> np.ndarray:
            cur = self._fk_fn(q)
            pos_err = target[:3, 3] - cur[:3, 3]
            if not use_rot:
                return pos_err
            rot_err = tf.rotation_vector(target[:3, :3] @ cur[:3, :3].T)
            return np.concatenate([pos_err, rot_err * self._ori_weight])

        res = least_squares(
            _residual,
            x0,
            bounds=(self._lower, self._upper),
            method=self._method,
            ftol=1e-10,
            xtol=1e-10,
            gtol=1e-10,
            max_nfev=self._max_nfev,
        )
        final_t = self._fk_fn(res.x)
        pos_err = float(np.linalg.norm(target[:3, 3] - final_t[:3, 3]))
        rot_err = float(np.linalg.norm(tf.rotation_vector(target[:3, :3] @ final_t[:3, :3].T))) if use_rot else 0.0
        ok = pos_err <= self._pos_tol and rot_err <= self._ori_tol
        return IKResult(
            dof_positions=np.asarray(res.x, dtype=float),
            success=ok,
            position_error=pos_err,
            orientation_error=rot_err,
            iterations=int(res.nfev),
            message=f"SciPy({self._method}): {res.message}",
        )


# ==============================================================================
# デモ用 3 軸ロボットモデルと実行確認
# ==============================================================================


def build_demo_3r_model(d1: float = 0.20, l1: float = 0.35, l2: float = 0.30) -> GeometricRobotModel:
    """`ExternalDllAnalyticIKSolver` と幾何寸法が一致する 3 軸空間アームモデル。"""
    links = tuple(GeometricLinkSpec(name) for name in ("base", "l1", "l2", "tip"))
    joints = (
        GeometricJointSpec("j1", "revolute", "base", "l1", parent_frame=tf.translation(z=d1), axis=(0, 0, 1), lower_limit=-math.pi, upper_limit=math.pi),
        GeometricJointSpec("j2", "revolute", "l1", "l2", parent_frame=tf.identity(), axis=(0, 1, 0), lower_limit=-math.pi, upper_limit=math.pi),
        GeometricJointSpec("j3", "revolute", "l2", "tip", parent_frame=tf.translation(x=l1), axis=(0, 1, 0), lower_limit=-math.pi, upper_limit=math.pi),
    )
    # 末尾に長さ l2 の固定ツールリンクを足す
    links = links + (GeometricLinkSpec("ee"),)
    joints = joints + (GeometricJointSpec("ee_fixed", "fixed", "tip", "ee", parent_frame=tf.translation(x=l2)),)
    return GeometricRobotModel("demo_3r_arm", links, joints)


def build_lula_yaml_for_3r() -> str:
    return (
        "api_version: 1.0\n"
        "cspace:\n"
        "  - j1\n"
        "  - j2\n"
        "  - j3\n"
        "root_link: base\n"
        "default_q: [0.0, 0.0, 0.0]\n"
    )


def run_demo() -> None:
    model = build_demo_3r_model()
    ee_idx = model.get_link_index("ee")
    q_truth = np.array([0.45, -0.55, 0.90])
    target_t = model.forward_kinematics(q_truth)[ee_idx]
    target_pos = target_t[:3, 3]

    print(f"Target TCP position (base frame): {np.round(target_pos, 5).tolist()}")

    # 1. 外部 DLL 風解析 IK (KinematicChain 不使用)
    dll_solver = ExternalDllAnalyticIKSolver(_make_simulated_vendor_dll_func(), base_link="base", dof_names=("j1", "j2", "j3"), elbow_up=False)
    r_dll = dll_solver.solve(target_pos)
    err_dll = float(np.linalg.norm(model.forward_kinematics(r_dll.dof_positions)[ee_idx][:3, 3] - target_pos))
    print(f"[1] ExternalDllAnalyticIKSolver : success={r_dll.success}, fk_pos_err={err_dll:.2e} m, q={np.round(r_dll.dof_positions, 4).tolist()}")

    # 2. SciPy least_squares IK (KinematicChain 不使用)
    scipy_solver = SciPyLeastSquaresIKSolver(
        fk_fn=lambda q: model.forward_kinematics(q)[ee_idx],
        base_link="base",
        dof_names=("j1", "j2", "j3"),
        lower_limits=model.dof_lower_limits,
        upper_limits=model.dof_upper_limits,
    )
    r_sp = scipy_solver.solve(target_pos, seed=np.zeros(3))
    print(f"[2] SciPyLeastSquaresIKSolver   : success={r_sp.success}, pos_err={r_sp.position_error:.2e} m, nfev={r_sp.iterations}, q={np.round(r_sp.dof_positions, 4).tolist()}")

    # 3. NVIDIA Lula C++ CCD IK (KinematicChain 不使用)
    try:
        lula_solver = LulaIKSolver(
            urdf_xml=model.to_urdf(),
            robot_description_yaml=build_lula_yaml_for_3r(),
            target_frame="ee",
            ignore_orientation=True,
        )
        r_lula = lula_solver.solve(target_pos, seed=np.zeros(3))
        err_lula = float(np.linalg.norm(model.forward_kinematics(r_lula.dof_positions)[ee_idx][:3, 3] - target_pos))
        print(f"[3] LulaIKSolver                : success={r_lula.success}, fk_pos_err={err_lula:.2e} m, descents={r_lula.iterations}, q={np.round(r_lula.dof_positions, 4).tolist()}")
    except ImportError as exc:
        print(f"[3] LulaIKSolver skipped: {exc}")


if __name__ == "__main__":
    run_demo()

