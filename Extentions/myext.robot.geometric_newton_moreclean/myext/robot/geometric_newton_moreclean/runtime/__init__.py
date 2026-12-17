"""ユーザー向けロボットランタイム層 (Layer 3: `model/`・`usd/`・`collision/` に依存)。

責務別モジュール構成:
    - `execution_pipeline.py`       : 順運動学 + Fabric / GPU Fabric / USD 書き込みの Strategy パイプライン群
    - `dof_input_normalizer.py`     : DOF 入力正規化・単位換算・可動範囲ポリシー・名前バインダー
    - `usd_structure_watcher.py`    : USD 構造監視・指紋比較・VariantSet 切り替え
    - `collider_sublayer_manager.py`: カスタムコライダー Sublayer 挿抜・Mute/Unmute
    - `robot_part_handles.py`       : 関節・リンク・構成要素ハンドル
    - `robot.py`                    : 単体ロボット `GeometricRobot`
    - `robot_view.py`               : 複数台バッチビュー `GeometricRobotView`
"""

from .collider_sublayer_manager import ColliderSublayerManager
from .dof_input_normalizer import GeometricDofBinder, GeometricLimitViolation, LimitPolicy
from .execution_pipeline import (
    BatchCpuFabricPipeline,
    BatchExecutionPipeline,
    BatchGpuFabricPipeline,
    BatchUsdOnlyPipeline,
    CpuFabricPipeline,
    GpuFabricPipeline,
    PipelineKind,
    SingleExecutionPipeline,
    UsdOnlyPipeline,
    create_batch_pipeline,
    create_single_pipeline,
)
from .robot import GeometricRobot
from .robot_part_handles import (
    GeometricJoint,
    GeometricLink,
    GeometricRobotComponent,
    GeometricStructureChangedError,
)
from .robot_view import GeometricRobotView
from .usd_structure_watcher import StructureListener, UsdStructureWatcher

__all__ = [
    "PipelineKind",
    "SingleExecutionPipeline",
    "CpuFabricPipeline",
    "GpuFabricPipeline",
    "UsdOnlyPipeline",
    "BatchExecutionPipeline",
    "BatchCpuFabricPipeline",
    "BatchGpuFabricPipeline",
    "BatchUsdOnlyPipeline",
    "create_single_pipeline",
    "create_batch_pipeline",
    "LimitPolicy",
    "StructureListener",
    "GeometricStructureChangedError",
    "GeometricLimitViolation",
    "GeometricDofBinder",
    "ColliderSublayerManager",
    "UsdStructureWatcher",
    "GeometricJoint",
    "GeometricLink",
    "GeometricRobot",
    "GeometricRobotComponent",
    "GeometricRobotView",
]
