"""幾何モードのロボット API リファクタリング版 (`myext.robot.geometric_newton_clean`)。

特徴:
    1. Newton 1.6.1 自前コリジョン空間 (`GeometricScene` / `BatchedNewtonScene`) へ一本化し、PhysX 干渉分岐を廃止。
    2. 5 つの実行・書込・干渉フラグを 1 つの `pipeline` 引数 (`"cpu_fabric"` | `"gpu_fabric"` | `"usd_only"`) へ統合。
    3. `runtime/` を実行パイプライン (`execution_pipeline.py`)・DOF 入力正規化 (`dof_input_normalizer.py`)・
       USD 構造監視 (`usd_structure_watcher.py`)・コライダー Sublayer 管理 (`collider_sublayer_manager.py`)・
       部位ハンドル (`robot_part_handles.py`) へ責務分割。
    4. `model/` は純 NumPy 完結のまま即時公開し、USD / Kit / Newton 依存シンボルは `__getattr__` で遅延公開する。
"""

from .model import *  # noqa: F401,F403
from .model import __all__ as _model_all

_LAZY = {
    "UsdArticulationSource": "usd.reader",
    "UsdRobotInfo": "usd.reader",
    "read_articulation": "usd.reader",
    "GeometricLayer": "usd.layer",
    "GeometricLayerOptions": "usd.layer",
    "GeometricLayerReport": "usd.layer",
    "CollisionMode": "usd.layer",
    "LayerTarget": "usd.layer",
    "LocalPoseSolver": "usd.writer",
    "GeometricTransformWriter": "usd.writer",
    "GeometricUsdWriter": "usd.writer",
    "GeometricFabricWriter": "usd.writer",
    "GeometricGpuFabricWriter": "usd.writer",
    "GeometricVisualStyle": "usd.builder",
    "build_robot_prims": "usd.builder",
    "CollisionScope": "collision.types",
    "PairKind": "collision.types",
    "PairFilter": "collision.types",
    "GeometricCollisionPair": "collision.types",
    "GeometricLinkSet": "collision.types",
    "find_colliders": "collision.types",
    "GeometricScene": "collision.newton_scene",
    "BatchedNewtonScene": "collision.newton_batched",
    "PipelineKind": "runtime.execution_pipeline",
    "SingleExecutionPipeline": "runtime.execution_pipeline",
    "CpuFabricPipeline": "runtime.execution_pipeline",
    "GpuFabricPipeline": "runtime.execution_pipeline",
    "UsdOnlyPipeline": "runtime.execution_pipeline",
    "BatchExecutionPipeline": "runtime.execution_pipeline",
    "BatchCpuFabricPipeline": "runtime.execution_pipeline",
    "BatchGpuFabricPipeline": "runtime.execution_pipeline",
    "BatchUsdOnlyPipeline": "runtime.execution_pipeline",
    "create_single_pipeline": "runtime.execution_pipeline",
    "create_batch_pipeline": "runtime.execution_pipeline",
    "LimitPolicy": "runtime.dof_input_normalizer",
    "GeometricLimitViolation": "runtime.dof_input_normalizer",
    "GeometricDofBinder": "runtime.dof_input_normalizer",
    "StructureListener": "runtime.usd_structure_watcher",
    "GeometricStructureChangedError": "runtime.robot_part_handles",
    "GeometricJoint": "runtime.robot_part_handles",
    "GeometricLink": "runtime.robot_part_handles",
    "GeometricRobotComponent": "runtime.robot_part_handles",
    "GeometricRobot": "runtime.robot",
    "GeometricRobotView": "runtime.robot_view",
}

__all__ = list(_model_all) + list(_LAZY)


def __getattr__(name: str):
    if name in _LAZY:
        import importlib

        module = importlib.import_module(f"{__name__}.{_LAZY[name]}")
        value = getattr(module, name)
        globals()[name] = value
        return value
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
