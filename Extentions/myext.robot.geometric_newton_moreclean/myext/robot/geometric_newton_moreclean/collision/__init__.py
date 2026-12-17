"""Newton 1.6.1 専用コリジョンエンジン層 (Layer 2: `model/` と `usd/` に依存)。

PhysX の `overlap_shape` バックエンドは廃止し、0 フレーム遅延で動作する `GeometricScene` (単体・共有空間) と
`BatchedNewtonScene` (複数台 multi-world GPU 空間) のみに一本化している。
"""

from .newton_batched import BatchedNewtonScene
from .newton_scene import GeometricScene
from .newton_shapes import resolve_newton_device
from .types import (
    CollisionScope,
    GeometricCollisionPair,
    GeometricLinkSet,
    PairFilter,
    PairKind,
    find_colliders,
)

__all__ = [
    "CollisionScope",
    "PairKind",
    "PairFilter",
    "GeometricCollisionPair",
    "GeometricLinkSet",
    "find_colliders",
    "resolve_newton_device",
    "GeometricScene",
    "BatchedNewtonScene",
]
