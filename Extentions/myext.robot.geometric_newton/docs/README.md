# MyExt Geometric Robot — Newton 統合版（`myext.robot.geometric_newton`）

対象環境：Isaac Sim 6.2.0 / Newton 1.6.1 / Warp 1.17.0

`myext.robot.geometric_newton` は、物理ソルバーや Drive を使わず、**関節値からリンクの Transform を計算して動かす**ロボット API 拡張機能です。既存の `myext.robot.geometric` とは独立した別拡張・別モジュール名（`myext.robot.geometric_newton`）として実装されており、同じ Isaac Sim 環境で共存できます。

## `myext.robot.geometric` に対する主な強化点

| 機能領域 | `myext.robot.geometric`（従来） | `myext.robot.geometric_newton`（本拡張） |
|---|---|---|
| 干渉判定エンジン（既定） | PhysX `overlap_shape`（`UsdPhysics.Scene` 必須） | Newton 1.6.1 自前コリジョン空間 `GeometricScene`（`UsdPhysics.Scene` 不要） |
| `Play=ON` × Fabric 駆動の遅延 | 1 フレーム遅延（BVH 置き去り）／`GeometricContactMonitor` は 2 update 遅延 | **0 フレーム遅延**（`flush_to_usd()` 不要で Frame 0 から全組を検出） |
| 取得できる干渉情報 | 重なりの有無（2 値） | 符号付き距離 `separation`（めり込み量・クリアランス）、接触点 `point_a` / `point_b`、法線 `normal` |
| 動的環境コライダーの追従 | USD 反映・再同期が必要 | `sync_environment()` / `set_obstacle_pose()` によるモデル再構築なし・0 フレーム遅延のその場更新 |
| カスタムコライダー Sublayer 切替 | 手動再読込が必要 | `attach_collider_layer()` / `set_collider_layer_enabled()` / `detach_collider_layer()` と `Usd.Notice.ObjectsChanged` 自動検知で 0 フレーム遅延切替 |
| 複数台並列評価 | NumPy バッチ順運動学 + CPU Fabric 書き込み | `execution_mode="gpu_batch"` により `BatchedNewtonScene`（multi-world + CUDA Graph）+ `GeometricGpuFabricWriter`（GPU 直接 Fabric 書き込み）を一括有効化 |
| PhysX コライダーの既定扱い | `collision_mode="static"`（PhysX に静的コライダーが残る） | **`collision_mode="none"`（既定）**で PhysX ロボットコライダーを完全無効化し、Newton のみで判定（`layer.remove()` で完全復元） |
| 除外ペアの Broad Phase 反映 | Python 側での後処理 | `robot.collision_filter` 全体を Newton Broad Phase へ自動登録し、Narrow Phase の無駄計算をゼロ化 |
| 軸リミット・Variant・IK 拡張 | クランプのみ・`KinematicChain` 固定 | `limit_policy="clip"` / `"reject"`＋超過リンク取得、`describe()` の JSON 出力、VariantSet 同一値ガード、`merge_variant_components`、`set_dof_positions(..., clip_length=True)`、`bind_dofs()`、`KinematicChain` 非依存の独自 `IKSolver` アダプタ対応 |
| 実行モードと互換切替 | — | `execution_mode="safe"`（CPU NumPy 順運動学＋通常 Fabric 書込・既定） / `"gpu_batch"`。PhysX 互換が必要な場合は `collision_backend="physx"`（`collision_mode="static"` 併用）へ切替可能 |

## クイックスタート

起動中の Isaac Sim 6.2.0 の Script Editor にそのまま貼り付けて動く最小例です（事前ステージ準備不要、先頭の `ISAAC_ROOT` のみ環境に合わせて変更してください）。

```python
import asyncio
from pathlib import Path
import omni.kit.app
import omni.usd
from pxr import UsdGeom

ISAAC_ROOT = Path(r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"

mgr = omni.kit.app.get_app().get_extension_manager()
mgr.add_path((ISAAC_ROOT / "extsUser/Extentions").as_posix())
mgr.set_extension_enabled_immediate("myext.robot.geometric_newton", True)
from myext.robot.geometric_newton import GeometricRobot


async def quickstart():
    app = omni.kit.app.get_app()
    ctx = omni.usd.get_context()
    await ctx.new_stage_async()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    stage.DefinePrim("/World/UR10e", "Xform").GetReferences().AddReference(UR10E_USD.as_posix())
    await app.next_update_async()

    robot = GeometricRobot.from_articulation(stage, "/World/UR10e")   # collision_backend="newton", write_target="fabric"
    robot.set_dof_positions([1.57, -0.5, 2.95, -1.57, -1.57, 0.0])    # Fabric のみに書き込み（USD 書き出し不要）

    pairs = robot.check_collisions("all")                             # Frame 0 から 0 フレーム遅延で検出
    for p in pairs:
        print(p.names, f"sep={p.separation * 1e3:.1f} mm")            # 負の値がめり込み量

    near = robot.compute_clearances("all", max_distance=0.05)         # 5 cm 以内の近接ペアとクリアランス
    print("近接組数:", len(near))
    robot.close()                                                     # Sublayer と GeometricScene を解放


asyncio.ensure_future(quickstart())
```

## Demo カタログ（事前準備不要・Script Editor / CLI 両対応）

`demo/demo_01_*.py`〜`demo/demo_07_*.py` は、すべて**ステージ自動構築・照明・カメラ・ローカル同梱アセット参照を完結させた自己完結デモ**です。

- **Script Editor 実行**：ファイル全体を Script Editor に貼り付けて実行（開いているステージは新規ステージに置き換わります）。
- **コマンドライン単独起動**：`C:\isaacsim-6.2.0\tools\myext\run_sim.bat demo\<ファイル名>`（`--headless --frames 120` オプション対応）。`tools\myext\sim_app_launcher.py` の `create_simulation_app()` 経由で HUD FPS 表示・必須拡張・UTF-8 コンソールを有効化して起動します。
- 別のフォルダに Isaac Sim 6.2.0 を配置している場合は、各デモ先頭の `ISAAC_ROOT`（または環境変数 `ISAAC_PATH`）を書き換えてください。

| デモファイル | テーマ | 主に体験できる API |
|---|---|---|
| `demo/demo_01_playon_ur10e_zero_lag.py` | `Play=ON` × UR10e × 0 フレーム遅延干渉判定 | `GeometricRobot.from_articulation`, `write_target="fabric"`, `compute_clearances`（1 パス貫通＋近接）, PhysX 動的剛体との共存 |
| `demo/demo_02_geometric_scene_moving_env.py` | `UsdPhysics.Scene` なしの動的環境・双腕干渉 | `GeometricScene`, `add_environment`, `sync_environment`, `set_obstacle_pose`, `check_between` |
| `demo/demo_03_collider_sublayer_toggle.py` | カスタムコライダー `.usda` Sublayer の実行時 ON/OFF | `attach_collider_layer`, `set_collider_layer_enabled`, `detach_collider_layer`, `collider_paths`, `collider_version` |
| `demo/demo_04_dh_mdh_screw_ik_dual_arm.py` | DH / 修正 DH / スクリュー軸 / URDF + 双腕 `attach()` + IK | `from_dh`, `from_mdh`, `from_screw`, `from_urdf`, `attach()`, `get_component`, `create_ik_solver`, `solve_ik`, `set_active_dofs` |
| `demo/demo_05_gpu_batch_view.py` | 16 台 UR10e の GPU バッチ FK・干渉・GPU 直接 Fabric | `GeometricRobotView.from_articulations`, `execution_mode="gpu_batch"`, `BatchedNewtonScene` (`use_cuda_graph=True`), `check_collisions_batch`, `compute_clearances_batch` |
| `demo/demo_06_variant_deg_converter.py` | VariantSet 切替・角度単位 `"deg"`・`CommandConverter` | `set_variant`, `get_variant_choices`, `add_structure_listener`, `angle_unit="deg"`, `LinearCommandConverter(..., when=...)`, `apply_command`, `read_command` |
| `demo/demo_07_custom_ik_adapters.py` | `KinematicChain` を使わない独自 IK アダプタ（外部 DLL / 解析解 / SciPy 想定） | `IKSolver` 直接継承、ライブラリ固有事情のカプセル化、`robot.solve_ik()` との統一連携 |
| `demo/demo_all_api_inspector.py` | 任意ロボットの全公開 API 実機確認・デバッガ検査 | `--usd` / `--prim` で任意ロボットを受け取り、`[1, 2, 3, ...]` [deg] を設定して全 API 結果をフラット変数へ格納・一覧出力 |

従来のデモ、Red → Green 実測比較スクリプト、およびテスト実行コマンドの一覧です。

| 用途 | コマンド |
|---|---|
| `Play=ON` × Newton 簡易デモ（単独起動） | `C:\isaacsim-6.2.0\tools\myext\run_sim.bat demo\demo_playon_newton.py`（`--headless --frames 120` 可） |
| IK + Articulation 切替デモ（従来互換） | `try_geometric_robot_newton.bat` または `C:\isaacsim-6.2.0\tools\myext\run_sim.bat demo\demo_geometric_robot.py` |
| Script Editor 簡易デモ（従来互換） | `demo\demo_script_editor.py` を Script Editor に貼って実行 |
| 任意ロボット全 API インスペクタ | `C:\isaacsim-6.2.0\tools\myext\run_sim.bat demo\demo_all_api_inspector.py --headless` |
| Red → Green 実測知見ログ（6 組比較） | [../tests_red_green/BENCHMARKS_AND_FINDINGS.md](../tests_red_green/BENCHMARKS_AND_FINDINGS.md)（WinMerge 比較用 `*_Red.py` / `*_Green.py`） |
| CPU 順運動学 要因分解・境界探索・行別メモリ確保診断 | `python tests_red_green/fk_ablation_benchmark.py`（再利用 vs 新規確保・行別確保インスペクタ・少軸直列〜多軸分岐） |
| CPU / GPU 順運動学・メモリ・GUI 定常 FPS・干渉ペア数別実測ログ | [empirical_logs/2026-11-29_fk_cpu_gpu_memory_and_multiarm_fps.md](empirical_logs/2026-11-29_fk_cpu_gpu_memory_and_multiarm_fps.md) |
| 全テスト実行（pure + Kit） | `powershell -ExecutionPolicy Bypass -File run_tests.ps1` |
| pure テストのみ実行 | `powershell -ExecutionPolicy Bypass -File run_tests.ps1 -Pure` |
| Kit テスト（Newton 項目のみ） | `powershell -ExecutionPolicy Bypass -File run_tests.ps1 -Kit -Only newton` |

## ドキュメント案内（HTML 自己完結スイート推奨）

ブラウザでそのまま開ける自己完結 HTML ドキュメント（全 14 ページ、公式ドキュメント出典・検索フィルタ・相互ハイライト図解・SVG グラフ付き）を推奨エントリポイントとして用意しています。

| ドキュメント | 類型 | 読む対象・内容 |
|---|---|---|
| [index.html](index.html) | ポータル | 全ドキュメントへの入口、クイックスタート、目的別ガイド、実測ベンチマーク一覧 |
| [benchmarks_findings.html](benchmarks_findings.html) | 実測知見（HTML / SVG グラフ） | Isaac Sim 6.2.0 での Red → Green 検証 6 組、CPU / GPU 順運動学・メモリ比較、GUI 定常 FPS・`app.update()` 内訳、干渉ペア数別コスト、Variant 再構築内訳、凹メッシュ精度をインライン SVG グラフで視覚化 |
| [explanation_architecture.html](explanation_architecture.html) | 解説（Explanation） | コード編集者向け。4 層一方向依存図（`runtime/` → `collision/` → `usd/` → `model/`）、データフロー図、座標系・四元数・行列規約、`execution_mode`・`IKSolver` 分離・VariantSet 同一値ガード・明示 `draw_colliders()`・`carb.profiler` 計測ゾーンの設計理由、編集箇所ガイド |
| [official_spec_explanation.html](official_spec_explanation.html) | 解説（Explanation・公開 Web 公式出典限定） | OpenUSD・NVIDIA Newton・NVIDIA Warp・Isaac Sim 6.2.0・NumPy の公開 Web 公式仕様（HTTP 200 確認済み）のみを根拠とした仕様解説と、公開 Web 未記載の固有仕様の分離一覧 |
| [backend_constraints_reference.html](backend_constraints_reference.html) | リファレンス（Reference・制約辞書） | 設計・最適化前に確認すべき 4 層・全 22 項目のハード制約（CPU 整数配列添字コピー・1 MB 確保境界・`out=` 重複罠、CUDA Graph 固定アドレス、Newton `shape_flags` 構築時固定・複数腕 Variant 組合せ爆発、USD / Fabric 同期規則）と切り分け道具箱 |
| [play_simulations_pipeline_explanation.html](play_simulations_pipeline_explanation.html) | 解説（Explanation） | Isaac Sim 標準パイプラインにおいて `playSimulations = False` が停止する範囲、`update_articulations_kinematic()` + `pf.force_update()`（定石 1）で動く処理と動かない処理（`ContactReport` 停止・`Mimic` 未解決）を同梱 C++ / Python ソースと実測で解説 |
| [empty_scene_120fps_bottleneck_explanation.html](empty_scene_120fps_bottleneck_explanation.html) | 解説（Explanation） | RTX 5090 でも起動直後の空シーンで 105〜110 FPS に頭打ちする直接原因（OS スリープ起床遅延 `+1.15 ms`）、GUI 表示時に乗る CPU 固定コスト（約 `6〜8 ms`）と 3D ゲームとの設計差、Headless でオフスクリーン Viewport 更新を止めて 1,000 FPS 超を出す手順を Tracy 実測グラフと自己完結コード付きで解説 |
| [howto_recipes.html](howto_recipes.html) | ハウツー / レシピ（How-to） | 実装者向け。`Play=ON` 0 フレーム遅延駆動、`IsaacRobotAPI` 自動コンポーネント＋`batch_update()`、`convex_meshes=False` 凹メッシュ、明示 `draw_colliders()` 可視化、`GeometricScene`、`GeometricRobotView` GPU バッチ、独自 IK アダプタ、軸リミット超過リンク取得・異軸数 Variant 対応（`bind_dofs()`）までの全 12 レシピ |
| [api/index.html](api/index.html) | リファレンス（Reference） | API 目次・逆引き表・性能ティアガイド・`config/extension.toml` 全 12 設定キー・カテゴリ別型エイリアス一覧。個別仕様書：[robot_api.html](api/robot_api.html) / [collision_newton_api.html](api/collision_newton_api.html) / [view_batch_api.html](api/view_batch_api.html) / [model_ik_command_api.html](api/model_ik_command_api.html) / [layer_writer_internals.html](api/layer_writer_internals.html) |

従来の Markdown 版（[old/explanation_architecture.md](old/explanation_architecture.md)・[old/howto_recipes.md](old/howto_recipes.md)・[old/reference_api.md](old/reference_api.md)）も参照用に残していますが、最新の完全仕様は HTML 版を参照してください。
