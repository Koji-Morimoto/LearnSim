# MyExt Geometric Robot Explorer (`myext.robot.geometric_newton_explorer`)

`myext.robot.geometric_newton` の全容を **6 つの機能別タブ GUI 操作** と **その場で出力される実行 Python API コード** の両面から把握するための対話型拡張機能です。

## 起動ファイル一覧（通常起動・Tracy・Nsight Systems）

### 1. 通常起動（体験ステージ＋日本語フォント＋HUD FPS 付き）

```bat
C:\isaacsim-6.2.0\extsUser\Extentions\myext.robot.geometric_newton_explorer\try_geometric_newton_explorer.bat
```

### 2. Tracy プロファイラ接続起動（CPU + RTX GPU ゾーン有効）

```bat
C:\isaacsim-6.2.0\extsUser\Extentions\myext.robot.geometric_newton_explorer\try_geometric_newton_explorer_tracy.bat
```

- `ISAAC_TRACY_PROFILE=1` を有効にして Explorer を起動し、同時に Isaac Sim 同梱の `Tracy.exe` も開きます。
- `Tracy.exe` の **[Connect]** を押し、`Find Zone` で `[GeometricExplorer]` または `GeometricRobotView` を検索すると各操作の所要時間をフレーム単位で追跡できます。

### 3. Nsight Systems プロファイラ接続・録画起動（CUDA + NVTX 有効）

```bat
C:\isaacsim-6.2.0\extsUser\Extentions\myext.robot.geometric_newton_explorer\try_geometric_newton_explorer_nsight.bat
```

- 直接実行すると `nsys.exe profile --trace=cuda,nvtx` 経由で録画を開始し、ウィンドウを閉じると `C:\isaacsim-6.2.0\nsight_traces\geometric_explorer_latest.nsys-rep` を保存して `nsys-ui.exe` を自動で開きます。
- `nsys-ui.exe` の Target Application にこの `.bat` を指定した場合（または `--nvtx-only` 指定時）は、二重録画を避けて NVTX 有効のまま直接起動します。

---

## 6 つの機能タブとコードサンプル対応表

| タブ | 主に体験できる操作・API | コードサンプル箇所 |
| :--- | :--- | :--- |
| **① 接続 & Layer** | 3 種の体験ステージ生成、`from_articulation` 設定（`collision_mode`, `write_target`, `execution_mode`, `merge_variant_components`, `convex_meshes`）、`layer.apply()` / `remove()`、`flush_to_usd()` | `stage_sample_builder.py` / `robot_session_controller.py` |
| **② 部位・関節 & Variant** | `get_component()`、部位別スライダー駆動、Mimic 自動追従、`angle_unit`、`limit_policy`、`set_dof_positions(..., clip_length=True)`、`get_variant_choices()` / `set_variant()` | `robot_session_controller.py` |
| **③ 干渉 & 自己干渉 Filter** | `check_collisions` / `compute_clearances` / `scene.check_between` / `touching_pairs`、**現在姿勢の自己干渉ペア一括 Filter 追加**（`ignore_touching_pairs()`）、個別追加・解除、`draw_colliders()` | `robot_session_controller.py` |
| **④ 6DoF 即時 IK (位置+姿勢)** | **位置 (X/Y/Z) ＋ 姿勢 (Roll/Pitch/Yaw & 四元数 `wxyz`) のボタン押下不要リアルタイム追従**: GUI スライダーおよび 3D Viewport の 3 軸ターゲット（`/World/_GeometricExplorerIkTarget`）の移動（`W`）・回転（`E`）に即座追従。`orientation_mode` (`"full"` / `"none"`)・`orientation_weight`・`active_dof_mask` 対応 | `explorer_window.py` / `robot_session_controller.py` |
| **⑤ バッチ駆動 (View)** | 任意の**台数（上限なし）**と**間隔 [m]** を指定して原点中心グリッドへ自動整列配置し、`GeometricRobotView.from_articulations` + `BatchedNewtonScene` で一括 FK・GPU 直接 Fabric 書込・`check_collisions_batch` / `compute_clearances_batch`・実測レイテンシ計測を実行、および単体 `with robot.batch_update():` | `stage_sample_builder.py` / `robot_session_controller.py` |
| **⑥ JSON・URDF & 履歴** | `robot.describe(indent=2)`、`collision_filter.to_json()`、`model_to_urdf(robot.model)`、および実行された Python API コード履歴の閲覧・コピー | `robot_session_controller.py` |
