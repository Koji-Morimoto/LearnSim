# MyExt Geometric Robot — Newton Clean 版（`myext.robot.geometric_newton_clean`）

対象環境：Isaac Sim 6.2.0 / Newton 1.6.1 / Warp 1.17.0 / OpenUSD（`metersPerUnit = 1.0` のステージ専用）

`myext.robot.geometric_newton_clean` は、物理ソルバーや Joint Drive を使わずに関節角度から全リンクの姿勢を計算して描画しつつ、Newton 1.6.1 の自前コリジョン空間（`GeometricScene` / `BatchedNewtonScene`）で 0 フレーム遅延の干渉判定・クリアランス計測を行う `myext.robot.geometric_newton` のリファクタリング版拡張機能です。

## `myext.robot.geometric_newton` からの整理点

| 項目 | `myext.robot.geometric_newton`（旧構成） | `myext.robot.geometric_newton_clean`（本拡張） |
|---|---|---|
| 干渉判定バックエンド | `"newton"` と `"physx"` の二重実装（`collision_mode="none"` と `"physx"` の不整合例外あり） | **Newton 1.6.1 専用**（`physx.py` を廃止し、Stop / Play=ON ともに常に 0 フレーム遅延で動作） |
| 実行・書込系の引数 | `collision_backend`, `execution_mode`, `fk_backend`, `use_gpu_fabric_writer`, `write_target` の 5 引数 | **`pipeline="cpu_fabric" \| "gpu_fabric" \| "usd_only"` の 1 引数**（作成後の `set_pipeline()` 動的切替にも対応） |
| `runtime/` のファイル構成 | `robot.py`（2,325 行・221 `if` 分岐）と `handles.py` に全責務が同居 | 7 つの責務別モジュールへ分離（`robot.py` は 1,418 行・98 `if` 分岐へ半減、本体内のバックエンド分岐は 0 個） |

## ドキュメント一覧（ブラウザ閲覧用 HTML）

- `docs/index.html`：全体ポータル・クイックスタート・リファクタリング前後の構造比較グラフ
- `docs/explanation_architecture.html`：4 層一方向依存アーキテクチャと 3 種の `ExecutionPipeline`（Strategy 分離）・1 フレーム巻き戻り防止の解説
- `docs/api_reference.html`：全公開クラス・メソッドのシグネチャ、引数デフォルトと未指定時の適用値、配列形状、単位、ホットパス区分、自己完結コード例を収録した API リファレンス

## 最短クイックスタート

```python
import numpy as np
import omni.usd
from myext.robot.geometric_newton_clean import GeometricRobot, GeometricRobotView

# 現在開いている USD ステージ（metersPerUnit=1.0）を取得する
stage = omni.usd.get_context().get_stage()

# 1. 単体ロボット: CPU NumPy 順運動学 + Fabric 書込 + Newton 0フレーム干渉判定
robot = GeometricRobot.from_articulation(stage, "/World/UR10e", pipeline="cpu_fabric")
robot.ignore_touching_pairs()
robot.set_dof_positions(np.array([0.0, -1.57, -1.20, -1.57, 1.57, 0.0]))
hits = robot.check_collisions()

# 2. 複数台バッチ: Newton GPU 順運動学 + GPU 直接 Fabric 書込 + CUDA Graph 一括干渉判定
view = GeometricRobotView.from_articulations(
    stage,
    ["/World/UR_0", "/World/UR_1", "/World/UR_2", "/World/UR_3"],
    pipeline="gpu_fabric",
)
view.set_dof_positions(np.zeros((4, view.num_dofs)))
batch_hits = view.check_collisions_batch()

# Sublayer を外して元の Articulation 構成へ非破壊復元する
view.close()
robot.close()
```

## 自動テストの実行方法

```powershell
powershell -ExecutionPolicy Bypass -File C:\isaacsim-6.2.0\extsUser\Extentions\myext.robot.geometric_newton_clean\run_tests.ps1
```
