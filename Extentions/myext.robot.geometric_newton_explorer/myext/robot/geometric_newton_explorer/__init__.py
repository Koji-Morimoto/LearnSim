"""`myext.robot.geometric_newton` を GUI 操作と生成 Python コードで体験・学習するための拡張機能パッケージ。"""

from __future__ import annotations

from .robot_session_controller import ConnectConfig, RobotSessionController
from .stage_sample_builder import (
    build_dual_arm_variant_sample_stage,
    build_multi_robot_batch_sample_stage,
    build_ur10e_obstacle_sample_stage,
    ensure_ik_target_frame,
    prepare_mdh_sample_stage,
    scan_stage_robot_roots,
)

# `omni.ext` はモジュール読込直後に `__dict__` から `omni.ext.IExt` サブクラスを探すため、
# Kit 実行時は即時 import し、Kit 外の純 Python テスト環境でのみフォールバックする。
try:
    from .explorer_window import GeometricRobotExplorerWindow
    from .extension import GeometricRobotExplorerExtension, get_instance
except ImportError:
    GeometricRobotExplorerWindow = None  # type: ignore[assignment,misc]
    GeometricRobotExplorerExtension = None  # type: ignore[assignment,misc]

    def get_instance():  # type: ignore[misc]
        return None


__all__ = [
    "ConnectConfig",
    "GeometricRobotExplorerExtension",
    "GeometricRobotExplorerWindow",
    "RobotSessionController",
    "build_dual_arm_variant_sample_stage",
    "build_ur10e_obstacle_sample_stage",
    "get_instance",
    "prepare_mdh_sample_stage",
    "scan_stage_robot_roots",
]
