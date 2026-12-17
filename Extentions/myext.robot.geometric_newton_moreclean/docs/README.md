# MyExt Geometric Robot — Newton MoreClean 版（`myext.robot.geometric_newton_moreclean`）

対象環境：Isaac Sim 6.2.0 / Newton 1.6.1 / Warp 1.17.0 / OpenUSD（`metersPerUnit = 1.0` のステージ専用）

`myext.robot.geometric_newton_moreclean` は、物理ソルバーや Joint Drive を使わずに関節角度から全リンクの姿勢を計算して描画しつつ、Newton 1.6.1 の自前コリジョン空間（`GeometricScene` / `BatchedNewtonScene`）で 0 フレーム遅延の干渉判定・クリアランス計測を行う拡張機能の **過剰防衛除去・読解特化版** です。

## `myext.robot.geometric_newton_clean` からさらに除去した過剰防衛コード

| 分類 | `clean` 版に残っていた過剰防衛 | `moreclean` 版での整理（単一経路・Fail-Fast） |
|---|---|---|
| パイプラインの暗黙フォールバック | `GpuFabricPipeline` が `_cpu_fallback` を抱え、さらに `CpuFabricPipeline` が `_fabric_failed` で USD 書き込みへ暗黙降格していた | **暗黙の多段自動フォールバックを全廃**。指定した `pipeline` が環境非対応ならその場で例外を送出する（Kit 外では明示的に `"usd_only"` を指定） |
| 毎フレームの例外握りつぶし | `on_frame_update` や `_on_update` が `try ... except Exception:` で書き込み・再構築エラーを握りつぶしていた | **広域 `except Exception` の握りつぶしを撤去**。USD→Fabric 1 フレーム巻き戻り防止の状態遷移を `_FabricSyncTracker` 1 箇所へ集約 |
| 廃止済み PhysX 用モード残骸 | PhysX 干渉を廃止したにもかかわらず `collision_mode="kinematic"` と `FilteredPairsAPI` 再構築分岐が残存していた | **`CollisionMode = Literal["none", "static"]` の 2 値へ整理**（約 100 行の死んだ分岐を削除） |
| ダックタイピング防衛 | `collision/` 内に `hasattr` / `getattr` が 16 箇所散在していた | `_ModelProxy` と `GeometricRobot` のインターフェースを揃え、**`collision/`・`runtime/` 内の `hasattr` / `getattr` を 0 箇所に統一** |
| 部位ハンドルの重複入力解析 | `GeometricRobotComponent.set_dof_positions` に 60 行の辞書・軸名解析が重複していた | `normalize_dof_positions_input()` を 1 回呼んで全体軸番号へ写像する実装へ一本化 |
| 到達不能な配列再確保と変数散乱 | `GeometricGpuFabricWriter._ensure_capacity` の不要な再確保、および `robot_view.py` の 9 個の `nonlocal tmpl_*` 変数 | 到達不能な再確保を削除し、テンプレート複製を不変データクラス `_RobotCloneTemplate` へ構造化 |

## ドキュメント一覧（ブラウザ閲覧用 HTML）

- `docs/index.html`：全体ポータル・クイックスタート・`original` / `clean` / `moreclean` 3 世代の構造比較グラフ
- `docs/explanation_architecture.html`：4 層アーキテクチャ、`ExecutionPipeline` と `_FabricSyncTracker`、除去した過剰防衛と残した実機ハード制約の境界解説
- `docs/api_reference.html`：全公開クラス・メソッドのシグネチャ、引数デフォルトと未指定時の適用値、配列形状、単位、ホットパス区分、自己完結コード例を収録した API リファレンス

## 最短クイックスタート

```python
import numpy as np
import omni.usd
from myext.robot.geometric_newton_moreclean import GeometricRobot, GeometricRobotView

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
powershell -ExecutionPolicy Bypass -File C:\isaacsim-6.2.0\extsUser\Extentions\myext.robot.geometric_newton_moreclean\run_tests.ps1
```
