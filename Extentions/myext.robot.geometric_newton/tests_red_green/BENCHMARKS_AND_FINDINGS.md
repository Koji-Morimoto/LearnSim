# 実測ベンチマーク・Red → Green 検証知見ログ

このファイルは、`myext.robot.geometric_newton` の各設計・最適化・不具合修正について、**公式ドキュメントからの推測ではなく Isaac Sim 6.2.0 実機で Red（問題・劣化の再現）→ Green（解消・改善の確認）を計測した知見**を記録するものです。

- 検証環境: Windows 11 Pro / Intel Core i7-13700K / NVIDIA GeForce RTX 3060 (12 GiB) / Isaac Sim 6.2.0 / Newton 1.6.1 / Warp 1.17.0
- 比較スクリプト配置先: `tests_red_green/`（各組の `*_Red.py` と `*_Green.py` は切替フラグ 1 行のみが異なるため、WinMerge で差分を直接比較できます）
- 実行コマンド: `C:\isaacsim-6.2.0\tools\myext\run_sim.bat extsUser\Extentions\myext.robot.geometric_newton\tests_red_green\<スクリプト名> --headless`

---

## 01. USD 書込直後の Fabric 1 フレーム戻り（ちらつき）検証

- **比較ペア**: `01_fabric_repush_flicker_Red.py` vs `01_fabric_repush_flicker_Green.py`
- **差分箇所**: `ENABLE_REPUSH_GUARD = False`（Red）vs `True`（Green）
- **対象ロボット**: UR10e（＋`Gripper` VariantSet `Robotiq_2F_85`）

| ケース | Red（ガード無効） | 修正前（`_repush_frames` のみ） | Green（`_usd_sync_pending` ＋ `_repush_frames`） |
|---|---|---|---|
| **Case A**: `flush_to_usd()` → 直後に Fabric 移動 | frame +1〜+4: **`1.323236 m`**（旧姿勢へ戻って固着） | frame +1 のみ **`1.323236 m`**、frame +2〜+4: `0.000000 m` | frame +0〜+4: **全フレーム `0.000000 m`** |
| **Case B**: `set_variant()` → 直後に Fabric 移動 | frame +1〜+4: **`1.323236 m`**（旧姿勢へ戻って固着） | frame +1 のみ **`1.323236 m`**、frame +2〜+4: `0.000000 m` | frame +0〜+4: **全フレーム `0.000000 m`** |
| **Case C**: `layer.apply()` → 直後に Fabric 移動 | frame +1〜+4: **`1.477654 m`**（旧姿勢へ戻って固着） | frame +1 のみ **`1.477654 m`**、frame +2〜+4: `0.000000 m` | frame +0〜+4: **全フレーム `0.000000 m`** |

### 得られた知見
1. USD Sublayer へ姿勢を書いた直後に `write_target="fabric"` で新姿勢を書き込むと、次の `app.update()` で走る USD→Fabric 同期が Fabric 側の新姿勢を旧 USD 値で上書きしてしまい、**ガードなしでは旧姿勢へ戻ったまま永続的に固着します**。
2. `_repush_frames` による `_on_update` 再送だけでは、Kit の `update_event_stream`（`order=0`）が USD→Fabric 同期より先に実行されるため、**frame +1 の 1 フレームだけ `1.32〜1.48 m` のちらつきが残っていた**ことが実測で判明しました。
3. `_usd_sync_pending` フラグを導入し、「USD 側がすでに dirty で次フレームに同期が予定されている同フレーム内」に限り `_push()` で最新姿勢を USD Sublayer へも追随させることで、**定常フレームの USD 書込 0 回を維持したまま frame +0〜+4 のすべてで誤差 `0.000000 m`** を達成しました。

---

## 02. Newton Broad Phase への `collision_filter` 事前登録（焼き込み）

- **比較ペア**: `02_newton_broadphase_filter_Red.py` vs `02_newton_broadphase_filter_Green.py`
- **差分箇所**: `BAKE_FILTER_IN_BROADPHASE = False`（Red）vs `True`（Green・既定）
- **対象ロボット**: UR10e ＋ `Robotiq_2F_85`（17 リンク、`ignore_touching_pairs()` 適用済み、200 反復平均）

| 指標 | Red（Broad Phase 未登録） | Green（Broad Phase 登録済み・既定） | 差分・効果 |
|---|---:|---:|---|
| Newton 登録済み除外ペア数 | `0` | `21` | `robot.collision_filter` の 17 組を全コライダー組へ展開 |
| Broad Phase 候補ペア数（`shape_pairs_filtered`） | `151` | `130` | 除外ペアが事前リストから完全削除 |
| Narrow Phase 生接触数（`rigid_contact_count`） | **`42`**（無駄計算） | **`0`** | Narrow Phase の無駄な接触計算が完全にゼロ |
| ユーザーへの報告ヒット数 | `0` | `0` | 結果一致 |
| `set_dof_positions` ＋ `check_collisions` 平均時間 | `2.709 ms/iter` | **`2.188 ms/iter`** | `-0.521 ms/iter`（約 20% 高速化） |

### 得られた知見
1. 単体ロボット 1 台（17 形状・単純凸包）では、固定費（Fabric 書込約 `0.38 ms` ＋ GPU 起動および CPU-GPU 同期約 `1.8 ms` = 約 `2.19 ms`）が支配的なため全体では約 20% の短縮ですが、**Narrow Phase の無駄計算分（約 `0.52 ms`）は 100% 削減**されています。
2. 凹メッシュ（`convex_meshes=False`）や多軸複合ロボット、あるいは `BatchedNewtonScene` で 64〜1024 台を並列評価する場面では固定費が薄まり、未登録だと `42 接触 × 1024 台 = 43,008 件/step` の無駄接触が Narrow Phase と接触バッファを圧迫するため、Broad Phase 段階での除外が必須です。

---

## 03. Session Sublayer の `collision_mode="none"` vs `"static"`

- **比較ペア**: `03_collision_mode_none_vs_static_Red.py` vs `03_collision_mode_none_vs_static_Green.py`
- **差分箇所**: `COLLISION_MODE = "static"`（Red）vs `"none"`（Green・既定）
- **対象ロボット**: UR10e（instanceable な `collisions` prim を含む）＋ 環境障害物 `/World/Obs`

| 指標 | Red（`collision_mode="static"`） | Green（`collision_mode="none"`・既定） |
|---|---:|---:|
| PhysX 空間の有効ロボットコライダー数（`overlap_sphere` 照会） | **`7`**（PhysX に残存） | **`0`**（PhysX コライダー生成ゼロ） |
| Newton が認識するロボットコライダー数 | `7` | `7` |
| Newton 環境干渉検知数 | `3` | `3` |

### 得られた知見
1. UR10e のように `collisions` prim が `instanceable=True` のアセットでは、そのままでは `physics:collisionEnabled` を上書きできません。`GeometricLayer` が Session Sublayer 上のみ一時的に `instanceable=False` へ展開して `physics:collisionEnabled=False` を書くことで、PhysX のロボットコライダーを確実に 0 個にできます。
2. Newton 側は `is_collision_enabled_ignoring_geometric_layer()` で `LAYER_MARKER` 付き Sublayer の上書きだけを無視するため、元のコライダー構成（ユーザーが Root Layer 等で無効化したものは除外）をそのまま読み取れます。
3. `layer.remove()`（または Stop 中に GUI の Layers パネルで無名 Sublayer をミュート）により、instanceable 状態を含め 100% 元の Articulation 構成へ復元されます。

---

## 04. 毎フレーム書込先 `write_target="usd"` vs `"fabric"`

- **比較ペア**: `04_write_target_usd_vs_fabric_Red.py` vs `04_write_target_usd_vs_fabric_Green.py`
- **差分箇所**: `WRITE_TARGET = "usd"`（Red）vs `"fabric"`（Green・既定）
- **対象ロボット**: UR10e ＋ `Robotiq_2F_85`（120 フレーム平均）

| 指標 | Red（`write_target="usd"`） | Green（`write_target="fabric"`・既定） | 差分・効果 |
|---|---:|---:|---|
| USD 書込回数 / 120 フレーム | `120 回` | **`0 回`** | 定常フレームで USD 非書込 |
| `set_dof_positions()` 平均時間 | `0.847 ms/frame` | **`0.380 ms/frame`** | **2.23 倍高速** |
| `app.update()` 平均時間 | `4.725 ms/frame` | `4.686 ms/frame` | — |
| 合計（`set + update`） | `5.573 ms/frame` | **`5.066 ms/frame`** | `-0.507 ms/frame` |

---

## 05. 54 DOF 4 アームロボットでの一括配列 vs `with robot.batch_update():` 部位別セット

- **比較ペア**: `05_batch_update_components_Red.py` vs `05_batch_update_components_Green.py`
- **差分箇所**: `USE_BATCH_UPDATE = False`（Red）vs `True`（Green）
- **対象ロボット**: `multi_arm`（54 DOF・59 リンク・台車＋並列 4 アーム＋各アーム先端 VariantSet、300 フレーム平均）

| 書き込み方式 | FK ＋ Fabric 書込回数 / frame | 平均時間 / frame | 一括配列との差 |
|---|---:|---:|---|
| 一括フラット配列（54 DOF を 1 回渡し） | `1 回` | **`0.527〜0.560 ms`** | 基準（`1.00x`） |
| **Red**: `batch_update()` なしで 5 Component 個別セット | **`5 回`** | **`2.700 ms`** | **`+2.173 ms`（`5.13x` 遅い）** |
| **Green**: `with robot.batch_update():` ＋ 5 Component セット | **`1 回`** | **`0.627 ms`** | **`+0.067 ms`（`1.12x`）** |
| **Green**: `with robot.batch_update():` ＋ 5 `GeometricDofBinder` | **`1 回`** | **`0.615 ms`** | **`+0.055 ms`（`1.10x`）** |
| 参考: 54 キー辞書を 1 回渡し（`set_dof_positions(dict)`） | `1 回` | `0.548〜0.553 ms` | `+0.01〜0.03 ms` |

### 得られた知見
1. 並列複数アームではロボット全体の `dof_names` が幅優先（階層順）で入り組むため、長い 1 本の配列を組み立てる負担が大きくなります。
2. `robot.get_component(...)` で部位ごとに取り出して **`with robot.batch_update():`** の中でセットすれば、一括配列との速度差はわずか **`+0.055〜0.067 ms/frame`**（60 fps 予算 16.6 ms の 0.4% 未満）に収まり、書きやすさと速度を両立できます。
3. VariantSet 切替でアームごとに軸数が変わる場合も、ダミー軸（`lower==upper`）でモデルや IK を汚さず、部位ごとの `robot.bind_dofs(..., ignore_unknown=True)` を `with robot.batch_update():` 内で呼ぶことで **`0.615 ms/frame`** のまま安全に駆動できます。
4. 逆に `with robot.batch_update():` を付け忘れると FK と Fabric 書込が部位数ぶん（5 回）重複実行され、**5.13 倍遅く**なります。

---

## 06. 凹メッシュ精度実測（`convex_meshes=True` vs `False`）

- **対象形状**: 穴や隙間のない閉じた U 字型凹メッシュ対（`watertight`、28 三角形、溝幅 0.4 m、溝内への小球配置および 5 cm 貫通、CUDA）
- `convex_meshes=True`（単一凸包・既定）: 溝内の非接触位置で誤検知 `1 件`、5 cm 貫通時の符号付き距離 `-0.45 m`、処理時間 `2.35 ms`
- `convex_meshes=False`（元の三角形メッシュ）: 溝内の非接触位置で `0 件`、5 cm 貫通時の符号付き距離 **`-0.0500 m`**（誤差 4 nm）、処理時間 `2.39 ms`

---

## 07. 空シーン Play=ON の挙動と `app.update()` の処理内訳解剖（2026-12-01 追記）

- **再現スクリプト・生データ**: `docs/empirical_logs/ablation_2026-12-01/ablation_3axes_and_app_update.py` / `.json`
- **検証内容**:
  1. ステージ上に `RigidBody` も `Collider` も（さらには `PhysicsScene` すら）1 つも無い状態で `timeline.play()` にしたとき、物理エンジンが動くかとその負荷。
  2. `SimulationApp({"headless": True})` で `app.update()` に 4.6〜8.5 ms かかる原因と削減方法。

| 対象シーン・設定条件 | 物理ステップ発火数 / frame | `app.update()` 中央値 [ms/frame] | 備考 |
|---|---:|---:|---|
| 空シーン（`PhysicsScene` なし）・Stop | `0.0 回` | `4.610 ms` | — |
| 空シーン（`PhysicsScene` なし）・Play=ON | `1.0 回` | `4.609 ms` | ステップは発火するが計算対象 0 個のため差 `0.00 ms` |
| `physx.update_simulation()` + `update_transformations()` 単体（空シーン） | `1.0 回` | `0.147 ms` | 空吹き単体の純粋な呼び出しコスト |
| 空シーン・Stop・`MinimalRendering`（`mode=4`: No Rendering） | `0.0 回` | `3.459 ms` | ビューポート更新自体は継続 |
| 空シーン・Stop・**`viewport.updates_enabled = False`**（`disable_viewport_updates=True`） | `0.0 回` | **`0.581 ms`** | **裏で動いていた 1280×720 `RealTimePathTracing`（`4.05 ms`・87.4%）が停止** |
| UR10e 64 台移動中・Play=ON・Viewport 更新 ON（既定） | `1.0 回` | `8.542 ms` | 姿勢更新 `1.19 ms` と合わせて合計 `9.74 ms/frame` |
| UR10e 64 台移動中・Play=ON・**Viewport 更新 OFF** | `1.0 回` | **`3.885 ms`** | **-4.657 ms 短縮**（合計 `5.07 ms/frame`・約 197 FPS） |

### 得られた知見
1. `RigidBody` と `Collider` が 0 個のステージでも、Play=ON にすると `omni.physx` のステップは毎フレーム 1 回発火しますが、ほぼ空吹き（単体 `0.15 ms`）で終わります。負荷が膨らむのはロボットを PhysX Articulation として載せたときです（UR10e 64 台で `app.update()` が `47.46 ms`）。
2. `SimulationApp({"headless": True})` の既定値（`renderer="RealTimePathTracing"`, `disable_viewport_updates=False`）ではウィンドウ非表示でも毎フレーム裏で RTX 描画が走っています。画面出力が不要なヘッドレス実行では `"disable_viewport_updates": True` を指定することで `4.0〜4.7 ms/frame` 削減できます。

---

## 08. Isaac Sim 標準構成を基準とした 3 軸整理と単独要因分離（UR10e × 64 台・Play=ON）

- **再現スクリプト**: `docs/empirical_logs/ablation_2026-12-01/ablation_3axes_and_app_update.py`
- **比較方針**:
  - **第 1 軸（本丸）**: Isaac Sim の標準構成（PhysX Articulation）を基準とし、1 要因ずつ単独で変えたときの差分を測定する。
  - **第 2 軸（トレードオフ）**: 干渉立体の種類（カプセル vs 単一凸包 vs 元の三角形メッシュ）など、精度と速度の交換条件を別軸で比較する。
  - **第 3 軸（API 退化防止ガード）**: `with robot.batch_update():` や `bind_dofs()` は「一括配列渡しに対して部位分割等で書いても遅くならないための内部ガード」であり、第 1 軸からは分離する。

| 構成（UR10e × 64 台＝384 軸・768 リンク、Play=ON、Viewport 更新 ON） | `set_dof` 中央値 | `app.update()` 中央値 | 1 フレーム合計中央値 | 直前段からの差分 |
|---|---:|---:|---:|---|
| **基準**: Isaac Sim 標準（CPU PhysX Articulation） | `0.356 ms` | `47.458 ms` | **`47.832 ms`** | 基準 |
| 参考: Isaac Sim 標準（GPU PhysX `enableGPUDynamics=True`） | `0.358 ms` | `51.914 ms` | `52.280 ms` | `+4.448 ms` |
| ① PhysX から切り離し＋`GeometricRobotView` 一括（`write_target="usd"`, `collision_mode="static"`） | `20.247 ms` | `13.068 ms` | `33.118 ms` | `-14.714 ms` |
| ② ＋ **`write_target="fabric"`** へ変更（`collision_mode="static"` のまま） | **`1.225 ms`** | **`8.769 ms`** | **`10.016 ms`** | **`-23.102 ms`（最大寄与）** |
| ③ ＋ **`collision_mode="none"`** へ変更（既定構成） | `1.187 ms` | `8.757 ms` | **`9.948 ms`** | `-0.068 ms`（ほぼ 0） |
| ④ ＋ `disable_viewport_updates=True`（Viewport 更新 OFF） | `1.201 ms` | `4.306 ms` | **`5.521 ms`** | `-4.427 ms` |

### 得られた知見
1. `write_target`（`"usd"` / `"fabric"`）と `collision_mode`（`"static"` / `"none"`）を 2×2 で単独分離した結果、**64 台での約 `-23.1 ms` の短縮はほぼ 100% が `write_target="fabric"`（毎フレーム USD へ書き込まないこと）単独の効果**でした。
2. PhysX はもともと静的コライダー同士の衝突判定を行わないため、動的剛体が無いステージでは `collision_mode="none"` 単独の速度寄与はほぼゼロ（`-0.07 ms`）です。`collision_mode="none"` の役割は、同じステージ上の動的剛体とロボットが PhysX 側で干渉しないように隔離することにあります。

---

## 09. 干渉立体の種類別トレードオフ（基本プリミティブ vs 単一凸包 vs 元の三角形メッシュ）

- **再現スクリプト**: `docs/empirical_logs/ablation_2026-12-01/ablation_3axes_and_app_update.py`
- **条件**: 同一の UR10e 運動学構造（1 台および 16 台）に対し、コライダー表現のみを 3 通りに切り替えて Newton の `check_collisions("within")` / `check_collisions_batch("within")` 単体時間を 120 フレーム計測。

| 対象・指標 | 基本プリミティブ（カプセル 7 個/台） | 単一凸包（`convex_meshes=True`・既定） | 元の三角形メッシュ（`convex_meshes=False`） |
|---|---:|---:|---:|
| UR10e 1 台・中央値 | **`0.965 ms`**（`1.00x`） | `1.186 ms`（`1.23x`） | `2.021 ms`（`2.09x`） |
| UR10e + `Robotiq_2F_85`（17 リンク密集）1 台・中央値 | — | `2.046 ms`（`1.00x`） | `4.461 ms`（`2.18x`） |
| UR10e 16 台・接近時 95 パーセンタイル（`p95`） | **`1.121 ms`**（`1.00x`） | `3.409 ms`（`3.04x`） | `5.928 ms`（`5.29x`） |

---

## 10. `app.update()` なし連続ループの実測検算・接触ありスケーリング・外部ライブラリとの住み分け

- **再現スクリプト・生データ**: `docs/empirical_logs/ablation_2026-12-01/verify_pure_loop_and_scaling.py` / `.json`
- **厳密検算（`N=64` 台・`app.update()` 呼び出し 0 回・連続 200 ステップ＝計 12,800 姿勢評価）**:
  - 偶数ステップと奇数ステップで、32 台を「自己干渉姿勢（5 ペア貫通）」、残り 32 台を「非干渉姿勢」へ交互に入れ替え、微小揺動も加えて計測。
  - 全 200 ステップで手先（`wrist_3_link`）がステップごとに **`1.4188 m`** 移動し、CPU 順運動学・Newton GPU `state.body_q`・Fabric ワールド座標の差は最大 **`2.41e-6 m`** 以内で一致。
  - 全 200 ステップ × 64 台（12,800 回）すべてで、干渉姿勢のロボットは貫通検知（`separation < 0`）、安全姿勢のロボットは 0 件となり **正解率 100%（200/200 ステップ）** を確認。
- **半数（50%）のロボットが毎ステップ実際に 5 ペア接触する条件での `app.update()` なし連続ループ実測値（150 反復）**:

| 台数 `N` | `View + Fabric`（姿勢反映＋干渉判定）中央値 | `View + Fabric` 実測 Hz | `BatchedNewtonScene` 直接（Fabric 書込なし）中央値 | `BatchedNewtonScene` 直接 実測 Hz | 1 姿勢あたり実効時間（GPU 直接） |
|---:|---:|---:|---:|---:|---:|
| `1 台` | `2.157 ms` | **`463.5 Hz`** | `1.583 ms` | **`631.8 Hz`** | `1,582.7 µs/pose` |
| `16 台` | `2.846 ms` | **`351.4 Hz`** | `2.219 ms` | **`450.6 Hz`** | `138.7 µs/pose` |
| `64 台` | `7.311 ms` | **`136.8 Hz`** | `5.893 ms` | **`169.7 Hz`** | `92.1 µs/pose` |
| `256 台` | `20.547 ms` | `48.7 Hz` | `19.637 ms` | `50.9 Hz` | `76.7 µs/pose` |
| `512 台` | `39.970 ms` | `25.0 Hz` | `33.939 ms` | `29.5 Hz` | `66.3 µs/pose` |

### 重要な知見と外部専用ライブラリ（Pinocchio 等）との住み分け
1. **非接触時と多数接触時の速度差の原因**: 全 64 台が非接触（`rigid_contact_count == 0`）のときは GPU 判定直後に即リターンするため `set + col` は約 `2.04 ms`（約 490 Hz 換算）ですが、半数のロボットが毎ステップ 5 ペアずつ接触する条件では、`newton_batched.py` が接触バッファ 8 本を `.numpy()` でホストへ転送して Python ループで `GeometricCollisionPair` オブジェクトを組み立てるコストが支配的となり、`N=64` で実測 `7.31 ms`（`136.8 Hz`、Fabric 書込なしでは `5.89 ms` / `169.7 Hz`）になります。
2. **「描画しないなら最初から Isaac Sim 外の Pinocchio + Coal でよいのでは？」に対する結論**:
   - **最初から最後まで Isaac Sim 上での可視化も USD ステージ連携も不要な純粋計算**であれば、Isaac Sim（Kit）を起動せず C++ 製の **Pinocchio + Coal（旧 HPP-FCL）** を単体プロセスで回す方が圧倒的に高速です（単体 `N=1` で数 µs〜数十 µs のため、GPU 起動固定費約 `1.6 ms` のある Newton より 1〜2 桁速くなります）。
   - 本拡張 `myext.robot.geometric_newton` の存在価値は、あくまで **Isaac Sim の USD ステージを使う前提の場面** にあります：① 画面描画ありで PhysX ソルバーの重さ（64 台で `47.8 ms`）・発散・1〜2 フレーム遅延を消し `9.95 ms`（約 100 FPS）で動かせること、② 開いている USD ステージの `VariantSet`・インスタンス・環境障害物・Play=ON の動的剛体を URDF 等へ変換・二重管理せずにそのまま 0 フレーム遅延で干渉・距離評価できること、③ GUI 表示の 1 フレームの裏で 16〜64 個の候補姿勢（IK 解候補・軌道補間点）を `2.2〜5.9 ms` で一括チェックして採用姿勢だけその場で描画できることです。

---

## 11. `gpu_batch` の `omni:fabric:localMatrix` GPU 移行・遅延 CPU 読戻・Nsight Systems 全パス機械監査（Pair 07・2026-12-05）

- **再現ペア（WinMerge 1 行差分）**: `tests_red_green/07_gpu_fabric_local_matrix_Red.py` / `07_gpu_fabric_local_matrix_Green.py`
- **計測環境**: Windows 11 Pro / Intel Core i7-13700K / NVIDIA GeForce RTX 3060 (12 GB, Driver 610.88, CUDA 13.3) / Isaac Sim 6.2.0 / Warp 1.17.0 / Newton 1.6.1（headless・Viewport 更新 OFF・`gc.disable()`・ウォームアップ 30 回後に 100 反復・GPU クロック固定なし）
- **対象モデル**: 6 自由度ロボット `N = 256` 台（合計 `1,792` リンク、各ロボットの末端リンク直下に子 `UsdGeom.Camera` を配置）

### 11.1 Pair 07（Red → Green・別プロセス実測）

| 構成（`N = 256` 台 / 1,792 リンク・100 反復） | 1 回の姿勢更新 中央値 | 95 パーセンタイル（p95） | 先端リンク子カメラ追従誤差 | 定常 100 反復の GPU→CPU 転送（`nsys`） | 定常 100 反復の CPU→GPU 転送（`nsys`） |
|---|---:|---:|---:|---:|---:|
| **Red**: `worldMatrix` 直接書込＋毎フレーム CPU 読戻＋CPU `update_world_xforms()` | `2.606 ms` | `3.444 ms` | `0.000000 m` | `27.955 MB`（200 回） | `24.284 MB`（800 回） |
| **Green**: `localMatrix` GPU 書込＋遅延 CPU 読戻＋GPU `update_world_xforms_gpu()` | **`1.402〜1.482 ms`**（約 1.8 倍高速） | `4.448〜7.415 ms` | **`0.000000 m`** | **`0.000 MB`（0 回・完全消滅）** | **`1.346 MB`（700 回・-94.5%）** |

- **階層伝播 CPU / GPU の自動切替閾値（`GPU_HIERARCHY_MIN_PRIMS = 512`）**: 降順計測（`N = 512 → 256 → 64 → 1`・100 反復中央値）により、`N = 1`（7 リンク：`CPU 0.066 ms` vs `GPU 0.092 ms`）・`N = 64`（448 リンク：`CPU 0.573 ms` vs `GPU 0.857 ms`）では CPU 版 `update_world_xforms()` が速く、`N = 256`（1,792 リンク：`CPU 0.958 ms` vs `GPU 0.323 ms`）・`N = 512`（3,584 リンク：`CPU 1.570 ms` vs `GPU 0.376 ms`）では GPU 版 `update_world_xforms_gpu()` が 3〜4 倍速いことを確認し、512 プリムを切替境界に設定しました。
- **Green でのスパイク（p95）の正体**: Nsight Systems（`--cuda-graph-trace=node`・50 kHz GPU ハードウェアカウンタ `ga10x`）で最遅反復を解析したところ、GPU カーネル 3 本の実行時間（`eval_articulation_fk_tile` 平均 `121.0 µs`・`_write_fabric_local_matrices` 平均 `56.3 µs`・`update_kernel` 平均 `225.8 µs`、合計 `403.1 µs`）自体は変化しておらず、CPU 投入から GPU 着手前の空白（`1.74 ms`）中に Graphics エンジン稼働率 `99.3%`・DRAM Read `36.9%`（最大 `69%`）・Pixel/Vertex Warp が検出され、共有デスクトップ GPU 上の別描画処理による占有待ちであることが確認されました。また全 3 カーネル実行中の BAR1 読み書きは 0 回で、隠れたゼロコピー PCIe 転送は発生していません。

### 11.2 Nsight Systems 全パス機械監査で見つかった無駄の解消（機能維持）

全 10 区間（単体・256 台 View の `safe` / `gpu_batch` / 遅延読戻 1・2 回目 / 干渉チェック / クリアランス計測）を `nsys --cuda-graph-trace=node` で監査し、元の機能・出力を変えずに以下 4 箇所を修正しました。

1. **接触バッファの GPU 側先スライス（`[:n].numpy()`）**: `BatchedNewtonScene.check_collisions_batch()` および `GeometricScene._run_collide()` で `.numpy()[:n]` と書いていたため、接触が数件でも `rigid_contact_max` 全体（数 MB）を毎回 DtoH していた問題を修正。
2. **`sync_environment()` の環境スライス限定転送**: 全シェイプの `shape_transform` を毎回 DtoH＋HtoD していた処理を改め、環境障害物スライスのみ CPU キャッシュして姿勢変化時だけ HtoD 転送する形へ変更。
3. **`GeometricRobotView.newton_scene` の O(1) 世代判定**: 毎フレーム 256 台の `r.collision_filter`（内部で `_ensure_current()`）を走査していた `221.7 µs` を、`GeometricCollisionFilter.global_version()` による O(1) 高速トークン照合へ置換（フィルタやコライダーが変化した回だけ従来の全台照合を実行）。
4. **`writer.py` の `update_world_xforms_gpu()` 分岐内のみの二重同期削除**: `update_world_xforms_gpu()` 内部で `update_kernel` と同一ストリームの `cuStreamSynchronize` が 100/100 回完了してから返ることを SQLite で確認し、分岐内末尾の重複 `wp.synchronize_device()` のみを削除（直前の必須同期 1 重目は保持）。

| 計測区間（`nsys` 監査・同一スクリプト比較） | 修正前 所要時間 | 修正後 所要時間 | 修正前 GPU→CPU 転送 | 修正後 GPU→CPU 転送 |
|---|---:|---:|---:|---:|
| View `N=256` `gpu_batch` 姿勢更新（20 回） | `22.417 ms`（`1.121 ms/回`） | **`19.492 ms`（`0.975 ms/回`）** | `0 B` | `0 B`（`cuCtxSync` 40→20 回） |
| View `N=256` 干渉チェック・接触なし（20 回） | `19.571 ms`（`0.979 ms/回`） | **`14.058 ms`（`0.703 ms/回`）** | `1.004 MB` | **`80 B`**（件数 4 B×20 回のみ） |
| View `N=256` 干渉チェック・接触あり（20 回） | `38.946 ms`（`1.947 ms/回`） | **`30.018 ms`（`1.501 ms/回`）** | `32.543 MB` | **`2.32 KB`**（約 1/14,000） |
| View `N=256` クリアランス計測 `0.15 m`（20 回） | `351.135 ms` | `357.066 ms`（Python 詰替が支配） | `32.543 MB` | **`1.438 MB`**（-95.6%） |
| 単体 `check_collisions`（他 255 台共存・30 回） | `5,694.2 ms`（USD 1,786 prim 走査） | `5,887.4 ms` | `106.649 MB` | **`3.48 KB`**（約 1/30,600） |


