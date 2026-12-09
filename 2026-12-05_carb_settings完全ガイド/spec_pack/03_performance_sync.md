# 03_performance_sync.html 詳細仕様・完全原稿：性能設定総まとめ（RunLoop・USD/Fabric/Hydra・RenderSettings・Vulkan）

- **出力ファイル**：`03_performance_sync.html`
- **区分バッジ**：`[解説]`
- **収録図解**：**図 4**（性能制御の 2 軸マップ：RunLoop 3 待機方式波形 × USD/Fabric/Hydra 同期経路）、**図 5**（レンダリング設定の二層同期図）
- **対応する検証根拠**：V-05、V-06、V-09、V-10、V-11

---

## セクション 1：実行ループ（`/app/runLoops`）と CPU 待機方式の実測比較（V-09 確定）

### 1-1. `omni.kit.loop-isaac` における 3 つの待機方式と優先順位
`RunLoopRunner.cpp:433-454`（`RunLoopThread::update()` 末尾）では、フレーム処理が目標間隔（例：60 Hz なら `16.6667 ms`）より早く終わったときの残り時間の待ち方が、以下の **排他 `if / else if / else` 分岐** で決まる。

1. **最優先：`rateLimitUseBusyLoop=True`**（L438-444）
   - `while (high_resolution_clock::now() < waitUntil) { ; }`（`CARB_HARDWARE_PAUSE` すら入れない純粋な空回しループ）。
   - `PrecisionSleep` も同時に `True` の場合は **`BusyLoop` が優先** される（V-09 パターン 4 で CPU `229.45%` を確認）。
2. **第 2 優先：`rateLimitUsePrecisionSleep=True`**（L445-448、実装 L99-199）
   - Windows の `CreateWaitableTimer` + `SetWaitableTimerEx` + `WaitForSingleObject` を使い、OS の起床遅延（`m_mean + stddev` を **Welford のオンラインアルゴリズム** でフレームごとに逐次学習）を差し引いた時間だけスリープし、最後の端数のみ `CARB_HARDWARE_PAUSE()` でスピン待機するハイブリッド方式。
3. **既定：`両方 False`**（L449-452）
   - `carb::cpp::this_thread::sleep_until(waitUntil)` による標準 OS スリープ。待機中は CPU を OS へ完全に譲る。

### 1-2. 60 Hz 制限下の実測ベンチマーク（V-09 確定データ）
- **固定条件**：空ステージ（`new_stage_async()`）、解像度 `1280×720`、`--no-window`、目標レート `rateLimitEnabled=True, rateLimitFrequency=60.0 Hz`（目標周期 `16.6667 ms`）、VSync `False`、`ecoMode=False`、各 30 フレームウォームアップ後に連続 `10.0 秒間` 計測（CPU：i7-13700K、24 論理コア）。
- **変えた条件**：`rateLimitUseBusyLoop` と `rateLimitUsePrecisionSleep` の組み合わせのみ。

| 待機方式 | 取得フレーム数 (10s) | 実効 FPS | フレーム間隔 平均 [ms] | 標準偏差 [ms] | p95 [ms] | 最大 [ms] | プロセス CPU 使用率（単一コア換算） | システム全体 CPU (24T基準) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **標準 OS スリープ** (`Busy=F, Prec=F`) | 564 | 56.38 | 17.736 | 4.420 | 18.521 | 77.669 | **127.30%**（基準） | 5.30% |
| **高精度スリープ** (`Busy=F, Prec=T`) | **590** | **58.97** | **16.958** | **4.310** | **17.552** | 76.857 | **172.88%**（`+45.58 pt`） | 7.20% |
| **ビジーループ** (`Busy=T, Prec=F`) | 547 | 54.31 | 18.414 | 11.011 | 17.612 | 77.434 | **212.37%**（`+85.07 pt`） | 8.85% |

- **なぜ `PrecisionSleep` が既定で `True` になっていないのか**：標準 OS スリープと比べてプロセス CPU 使用率が単一コア換算で `+45.58 pt` 増えるため、省電力・アイドル時の発熱抑制を重視する既定値では `False` になっている（一方、精度重視の `omni.app.editor.base.kit:95` 等では `True` に上書きしている）。
- **実務上の選び方**：Windows で周期精度を上げたい場合は `BusyLoop` ではなく **`PrecisionSleep=True` を選ぶべき**。`BusyLoop=True` は約 1 論理コア分を常時 100% 消費して他スレッドと競合し、かえって標準偏差が悪化（`11.011 ms`）した。なお全パターン共通の 76〜77 ms 単発スパイクはバックグラウンド定期クエリ等によるフレーム側スパイクであり待機方式差ではない。

### 1-3. `manualModeEnabled` の正しい理解（UI は止まらない）
- `/app/runLoops/main/manualModeEnabled=True` は「1 回のループ更新で進めるシミュレーション時間幅 `dt` を、実時間経過ではなく呼び出し側指定の固定刻みにする」設定である。
- GUI 起動状態で `True` にしてもメインループ自体は回り続けるため、Stage タブで物体を動かせば Viewport も通常通り更新される（画面更新そのものを止めるのは `/app/runLoops/*/update/enabled=False`、またはスタンドアロン実行で `simulation_app.update()` を呼ばない場合）。
- また V-06 実測の通り、`carb.settings` 経由で切り替えた場合は `dt` 判定が `updateSettings()` より先にあるため **1 フレーム遅れて反映** される。

---

## セクション 2：USD → Fabric → Hydra の同期・展開フィルタと性能最適化

### 2-1. 性能に直結する主要スイッチ
- **`/physics/updateToUsd`**（即時リアクティブ）：毎物理ステップの計算結果を CPU 側の OpenUSD ステージへ書き戻すか。強化学習や大量剛体の高速シミュレーションでは `False` にすることで巨大な CPU オーバーヘッドと PCIe 往復を削減できる（`omni.physx.fabric` 経由で Fabric へ同期する構成が Isaac Lab 標準）。
- **`/physics/suppressReadback`**（Play 遷移時）：GPU 物理から CPU への読み戻しを抑止する。
- **`/app/useFabricSceneDelegate`**（ステージ開閉時＋起動時 1 回制約）：Hydra へのシーン供給を UsdImaging ではなく高速な Fabric Scene Delegate（FSD）へ切り替える（Isaac Sim 6.2.0 既定 `True`）。

### 2-2. `/app/usdrt/population/utils/*`（展開フィルタと Primvars）
FSD 有効時、USD Stage から Fabric へ展開（Populate）する対象を絞ることでメモリと読み込み時間を抑えるフィルタ群（すべてステージ開閉・展開時に評価）。
- **描画要素スイッチ**：`readCurves`、`readLights`、`readMaterials`、`readPrimvars`、`readVolumes`（すべて既定 `True`）。これらを `False` にしてステージを開くと、Stage タブ上で USD 側を編集しても Fabric に載らないため Viewport へ一切反映されない（V-05 実測確定）。
- **Primvars（Primitive Variables）とは**：メッシュやカーブ等のジオメトリに紐づく追加データ配列（USD 属性名は `primvars:` 接頭辞）。代表例は UV 座標（`primvars:st`）や頂点カラー（`primvars:displayColor`）。`readPrimvars=False` にするとテクスチャや頂点カラーが描画へ渡らなくなる。

### 2-3. `populateAllAuthoredAttributes=True` を使わない高効率な独自属性展開
- `/app/usdrt/population/utils/populateAllAuthoredAttributes=True`（既定 `False`）は、描画に不要な属性も含めて USD に記述された全属性を丸ごと Fabric へ展開する粗いスイッチであり、大規模シーンではメモリとロード時間が悪化する。
- **独自拡張機能の属性だけを効率よく Fabric へ載せる 2 つの正規手法**：
  1. **Python / C++ 共通（USDRT 経由）**：`usdrt.Usd.Stage.Attach(stage_id)` で対象プリムを取得し、`usdrt_prim.CreateAttribute(...)` で必要な属性だけをピンポイントに作成・コピーする。
  2. **C++ Fabric API（明示的 Prefetch）**：`StageReaderWriter` の `prefetchPrimFromUsdStage` 等を使い、必要なプリム・サブツリー単位で明示的にキャッシュへ読み込む。

### 2-4. `singleThreaded` と競合バグ（Race Condition）の切り分け
- `/app/usdrt/population/utils/singleThreaded=True`（既定 `False`）は、USD → Fabric の展開処理を並列からシングルスレッドへ固定するデバッグ用スイッチである。
- 並列展開時に起きる競合バグの具体例：
  - **共有テーブルへの同時書き込み**：スレッド 1 がメッシュ A のマテリアル M を登録中にスレッド 2 が同じマテリアル M を参照し、未完成データ読込や二重登録が起きる。
  - **親子・参照関係の順序逆転**：親プリムの変換行列より先に子プリムが処理され、未初期化値で計算されて位置ズレやクラッシュが起きる。
- `singleThreaded=True` にした瞬間に現象が消えれば「スレッド競合が原因」、そのまま再現すれば「単体ロジックや USD データ自体の不備」と確実に切り分けられるほか、C++ デバッガでのステップ実行が他スレッドへ飛び回るのも防げる。

### 図 4 SVG 詳細仕様：性能制御の 2 軸マップ（`viewBox="0 0 1240 520"`）
- **上段（`y=20..240`）：RunLoop 待機方式の 1 フレーム波形比較（60 Hz / 目標 16.67 ms）**
  - 3 段の水平時間軸（0 ms 〜 20 ms、`16.67 ms` に緑破線の目標ライン）に、実測値をもとにしたバーを描画：
    1. `標準 OS スリープ`：処理区間（青）＋OS Sleep（薄灰）＋起床ジッターはみ出し（平均 17.74 ms）｜右端に CPU バッジ `127.3%`
    2. `高精度スリープ（推奨）`：処理区間（青）＋WaitableTimer Sleep（薄緑）＋極短 Spin（濃緑）→ 目標線にピタリ（平均 16.96 ms）｜右端に CPU バッジ `172.9%`
    3. `ビジーループ（非推奨）`：処理区間（青）＋100% 空回し赤帯（平均 18.41 ms・標準偏差 11.01 ms）｜右端に CPU バッジ `212.4% (+85 pt)`
- **下段（`y=270..500`）：USD → Fabric → Hydra 同期経路とスイッチ位置**
  - 左から `USD Stage` →（ゲート：`population/utils/*`）→ `Fabric` →（切替：`useFabricSceneDelegate`）→ `Hydra / RTX`、上側に `PhysX GPU` から `USD Stage` への赤破線（`/physics/updateToUsd`）と `Fabric` への緑実線（`omni.physx.fabric`）。
- **クリック連動インスペクタ**：波形 3 段・各ゲート・各スイッチをクリックすると実測値と使い分けを表示。

---

## セクション 3：レンダリング設定の二層同期（V-10 実測で確定）

### なぜレンダリング設定が Kit ではなく USD にも書かれるのか
露出・トーンマッピング・Path Tracing サンプル数などは「アプリ共通の環境設定」ではなく **3D シーン（USD ファイル）に紐づけて別環境でも同じ画質を再現したい情報** だからである。さらに歴史的経緯により、USD 側には **旧形式（レイヤーメタデータ `customLayerData.renderSettings`）** と **新形式（OpenUSD 標準 `RenderSettings` / `RenderProduct` プリム属性）** の 2 系統が並存している。

### V-10 実測で確定した 4 スイッチの正確な挙動と競合優先順
テスト `.usda` に「旧形式 `customLayerData`＝値 A（`spp=7`, `grain=0.25`, 赤ゲイン）」と「新形式 `RenderProduct` 属性＝値 B（`spp=3`, `grain=0.85`, 青ゲイン）」を両方書いて実測した結果：

| 検証構成 | `carb.settings` の値 | USD / Fabric `RenderProduct` | 描画結果（平均 RGB） | 確定した仕様 |
| :--- | :--- | :--- | :--- | :--- |
| **1. 既定（すべて `True`、`restoreFromMetadata=False`）** | 値 A（`spp=7`） | 値 B（`spp=3`） | **`[157.63, 162.90, 163.03]`（値 B 採用）** | `carb.settings` は旧形式の値 A になるが、**実描画は新形式 `RenderProduct` の値 B が勝つ**（二重状態のズレに注意）。USD 編集は Fabric へ追従するが `carb.settings` へは書き戻されない（一方向同期）。 |
| **2. `loadRenderSettingsFromUsdStage=False`** | 既定値（`spp=1`） | 値 B のまま | 値 B 採用 | 旧形式 `customLayerData` → `carb.settings` の読み込みのみ止める。`RenderProduct` 属性は止まらない。 |
| **3. `useUsdAttributes=False` のみ（`useFabric=True`）** | 値 A | 値 B | **`[157.66, 162.93, 163.05]`（値 B のまま）** | FSD 有効時は Fabric 経路が生き残るため **`useUsdAttributes=False` だけでは止まらない**。 |
| **4. `useFabricAttributes=False` のみ（`useUsd=True`）** | 値 A | 値 B | **`[157.68, 162.91, 163.08]`（値 B のまま）** | USD 経路が生き残るため **`useFabricAttributes=False` だけでも止まらない**。 |
| **5. 両方 `False`（`useUsd=F` かつ `useFabric=F`）** | 値 A | 値 B（無視） | **`[169.07, 169.14, 169.11]`（`carb.settings` へフォールバック）** | **両方 `False` にしたとき初めて `RenderProduct` 属性が完全に無効化** され、グローバル `carb.settings` へ落ちる（`omni.replicator.core` でも両方セットで無効化している）。 |

### 図 5 SVG 詳細仕様：レンダリング設定の二層同期図（`viewBox="0 0 1240 420"`）
- **インタラクティブトグルスイッチ（4 個）**：図の上部に `loadRenderSettingsFromUsdStage`、`saveUsdAttributes`、`useUsdAttributes`、`useFabricAttributes` の 4 ボタンを配置し、ON/OFF を切り替えると図中の矢印がリアルタイムに通電（色実線）⇄ 遮断（灰破線＋✕）し、右端の「最終採用ソース判定バナー」が `RenderProduct 属性（Fabric / USD 経路）` ⇄ `グローバル carb.settings` に切り替わる。
- **配置される 4 箱**：
  - 左上：`USD customLayerData（旧形式・値 A）`
  - 左下：`USD RenderProduct プリム属性（新形式・値 B）`
  - 中央上：`carb.settings（/rtx/...）`
  - 中央下：`Fabric（RenderProduct 属性）`
  - 右：`Hydra / RTX レンダラ（最終描画）`

---

## セクション 4：グラフィックス API（Vulkan vs Direct3D 12）の実測評価（V-11 確定）

- Isaac Sim 6.2.0 の Windows 環境では既定で **Vulkan** が有効（`/app/vulkan=True`、`isaacsim.exp.full.kit:164`）。起動引数 `--/app/vulkan=false` を渡すと Direct3D 12（`carb.graphics-direct3d.plugin`）へ切り替えられる（起動時 1 回固定）。
- **「Vulkan は遅いのか？」への回答**：Vulkan 自体は CPU 側の命令発行コストが低い高速なモダン API であり、重く感じられる主な原因は「① 初回起動・初見マテリアル時のシェーダー／PSO コンパイル待ち」「② リアルタイム・パストレーシング（`RealTimePathTracing`）自体の計算負荷」「③ ドライバ相性差」の 3 点にある。

### V-11 実測比較表（RTX 3060 / Windows 11 Pro / Driver 610.88）
- **固定条件**：シーン `v05_scene.usda`、解像度 `1280×720`、`--no-window`、`RealTimePathTracing`、VSync `False`、`rateLimitEnabled=False`、`ecoMode=False`、シェーダキャッシュ生成済み 2 回目起動、60 フレームウォームアップ後に `10.0 秒間` 計測。

| Graphics API（起動引数） | 総フレーム数 (10s) | 平均 FPS | 平均フレームタイム [ms] | 中央値 [ms] | p95 [ms] | 標準偏差 [ms] | 描画整合・安定性 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Vulkan** (`--/app/vulkan=true`、既定) | **1,430** | **142.98 FPS (+5.3%)** | **6.994 ms** | **6.589 ms** | **7.689 ms** | 3.581 ms | 正常（平均 RGB `[13.62, 54.19, 25.83]`） |
| **D3D12** (`--/app/vulkan=false`) | 1,359 | 135.81 FPS | 7.363 ms | 7.422 ms | 8.471 ms | **0.746 ms** | 正常（平均 RGB `[13.61, 54.16, 25.82]`） |

通常運用は高速な既定の Vulkan で問題ない。Vulkan 固有のドライバ不具合を切り分けたい場合のみ `--/app/vulkan=false` をフォールバック手段として使う。
