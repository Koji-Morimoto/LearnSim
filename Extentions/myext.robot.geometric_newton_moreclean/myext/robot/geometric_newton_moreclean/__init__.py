"""幾何モードのロボット API 過剰防衛除去・読解特化版 (`myext.robot.geometric_newton_moreclean`)。

`myext.robot.geometric_newton_clean` から、ソースコード読解の妨げになっていた過剰防衛コードを除去し、
「指定したパイプラインが、書かれているとおりに一直線で動く」構造へ整理したパッケージ。

`clean` からさらに削ぎ落とした過剰防衛コード:
    1. パイプライン内の暗黙の多段自動フォールバック (`GpuFabric -> CpuFabric -> UsdWriter`) と例外握りつぶしを廃止。
       指定したパイプラインが環境非対応ならその場で明快に例外を出す (Fail-Fast)。
    2. 廃止済み PhysX ContactReport 専用の残骸だった `collision_mode="kinematic"` と `FilteredPairsAPI` 再構築分岐を廃止。
    3. `GeometricScene` / `BatchedNewtonScene` に散在していた 16 箇所の `hasattr` / `getattr` ダックタイピング防衛を全廃。
    4. `GeometricRobotComponent.set_dof_positions` に重複していた 60 行の入力解析を `normalize_dof_positions_input` へ一本化。
    5. `GeometricGpuFabricWriter._ensure_capacity` の構造上到達しない配列再確保、および毎フレーム `_on_update` の例外握りつぶしを廃止。
    6. `GeometricRobotView` のテンプレート複製条件を `_RobotCloneTemplate` データクラスへ構造化。
"""

from .model import *  # noqa: F401,F403
from .model import __all__ as _model_all

# 純 NumPy の `model/` だけを即時 import し、OpenUSD (`pxr`) / Kit (`usdrt`) / Newton (`warp`) に依存するクラスは
# 実際に名前が参照された瞬間に `__getattr__` で遅延ロードする (軽量スクリプトの import 時間を抑えるため)。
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
    """`_LAZY` に登録された公開クラス・関数を初回アクセス時に import し、以降はモジュール属性としてキャッシュする。"""
    if name in _LAZY:
        import importlib

        module = importlib.import_module(f"{__name__}.{_LAZY[name]}")
        value = getattr(module, name)
        globals()[name] = value
        return value
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
