# 05_cheatsheet.html 詳細仕様・完全原稿：現場で即引くチートシート集（反映タイミング・デバッグ・テスト・62 階層・デフォルト比較）

- **出力ファイル**：`05_cheatsheet.html`
- **区分バッジ**：`[チートシート]`
- **対応する検証根拠**：V-01、V-06、V-12、V-13、および `carb_settings_dump.txt` 実データ
- **インタラクティブ機能**：各表の上部にテキスト検索フィルタおよび「反映類型フィルタボタン（全表示 / 起動時1回 / ステージ開閉 / Play遷移 / 毎フレーム / 即時リアクティブ）」を配置する。

---

## チートシート 1：主要 27 キー「反映タイミング 5 類型」確定マトリクス（V-06 全収録）

Antigravity がソースコードと Isaac Sim 6.2.0 実機で確定した全 27 キーの一覧。1 行も削らず完全掲載し、反映類型はカラーバッジで色分けする。

| キー名 | 反映類型 | 検証ステータス | 根拠（ソース箇所／実測） | 備考・ハマりどころ（罠） |
| :--- | :--- | :--- | :--- | :--- |
| `/app/useFabricSceneDelegate` | `ステージ開閉・展開時`（＋起動時 1 回制約） | 確定 | `UsdContext.h:242-247`、`omni.hydra.rtx/extension.toml:26` | 起動時に `false` だと `omni.hydra.usdrt_delegate` が未ロードになり、後から `true` にして再読込しても有効化できない。 |
| `/app/usdrt/population/utils/readLights` | `ステージ開閉・展開時` | 確定 | `UtilsSettings.h:15, 33`、V-05 実測（再オープンで平均 RGB `13.60→1.32`） | 既存ステージ上での変更は無効。UI 変更時の通知も再読み込み注意書きもない。 |
| `/app/usdrt/population/utils/populateAllAuthoredAttributes` | `ステージ開閉・展開時` | 確定 | `UtilsSettings.h:25, 39`（`SETTINGS_AFFECTING_CACHE` 対象） | キャッシュハッシュに影響するため population 時に評価。独自属性だけなら USDRT `CreateAttribute` の方が効率的。 |
| `/app/usdrt/population/utils/singleThreaded` | `ステージ開閉・展開時`（推定） | 未確認（非公開バイナリ） | `UtilsSettings.h:19`（`SETTINGS_AFFECTING_CACHE` 非含有） | 読み込み本体は非公開バイナリ内。population 実行時参照と推定されるがプラグイン初期化時 1 回の可能性も残る。 |
| `/physics/updateToUsd` | `即時リアクティブ` | 確定 | `OmniPhysX.cpp:451-460`（変更購読）、V-06 実測 | Play 中に `False` へ切り替えると次ステップから USD 更新が即停止、`True` で即再開。 |
| `/physics/updateVelocitiesToUsd` | `即時リアクティブ` | 確定 | `OmniPhysX.cpp:473-482`（変更購読）、V-06 実測 | `updateToUsd` と同じく変更イベント購読で即反映される。 |
| `/physics/suppressReadback` | `Play遷移時` | 確定 | `PhysXScene.cpp:1394, 1455-1468`、V-06 実測 | 既存 `PxScene` 生成中は変更しても無効。Stop → 再 Play で抑止が効く。 |
| `/physics/resetOnStop` | `毎フレーム・操作時` | 確定 | `OmniPhysX.cpp:173`（Stop 時に都度 `getAsBool`）、V-06 実測 | `/persistent/physics/resetOnStop` とは別キーである点に注意。 |
| `/physics/enableSynchronousKernelLaunches` | `Play遷移時`（Stop 後の次回 Play） | 確定 | `OmniPhysX.cpp:540-549`＋`Setup.cpp:364-420, 510`、V-06 実測 | Pause 中変更＋Resume 時は `change deferred... Stop the simulation` 警告が出て適用が遅延される。 |
| `/physics/cudaDevice` | `起動時1回` または `Play遷移時` | 条件付き（非公開バイナリ） | `Setup.cpp:499-510`、`simulation_app.py:481` | 単一 GPU 環境ではコンテキスト再生成成否が未確認。実運用では起動時指定を前提とする。 |
| `/app/runLoops/main/rateLimitEnabled` | `毎フレーム・操作時` | 確定 | `RunLoopRunner.cpp:325, 435, 509`（毎フレームポーリング） | 同フレーム末尾の待機判定から即座に反映される。 |
| `/app/runLoops/main/rateLimitFrequency` | `毎フレーム・操作時` | 確定 | `RunLoopRunner.cpp:325, 435-437, 507-508` | `dt` 自体は変えず、フレーム末尾の待機長のみを制御する。 |
| `/app/runLoops/main/rateLimitUseBusyLoop` | `毎フレーム・操作時` | 確定 | `RunLoopRunner.cpp:325, 438-444, 510`、V-09 実測 | `rateLimitUsePrecisionSleep` より優先度が高い（`if / else if` 構造）。 |
| `/app/runLoops/main/rateLimitUsePrecisionSleep` | `毎フレーム・操作時` | 確定 | `RunLoopRunner.cpp:325, 445-448, 511`、V-09 実測 | `BusyLoop=False` 時のみ有効。初回は Welford 推定収束まで数フレーム要する。 |
| `/app/runLoops/main/manualModeEnabled` | `毎フレーム・操作時`（1 フレーム遅れ） | 確定 | `RunLoopRunner.cpp:308-311, 325, 516`、V-06 実測 | `dt` 判定が `updateSettings()` より先にあるため、`carb.settings` 経由では次フレームから効く。 |
| `/app/hydra/renderSettings/useUsdAttributes` | `毎フレーム・操作時` または `即時リアクティブ` | 条件付き（非公開バイナリ） | `render_settings.rtx/extension.toml:66`、V-10 実測 | FSD 有効時は `useFabricAttributes` と **両方** `False` にしないと `RenderProduct` 属性が止まらない。 |
| `/app/hydra/renderSettings/useFabricAttributes` | `毎フレーム・操作時` または `即時リアクティブ` | 条件付き（非公開バイナリ） | `render_settings.rtx/extension.toml:70`、V-10 実測 | `useUsdAttributes` と対で管理する必要がある。 |
| `/app/hydra/renderSettings/saveUsdAttributes` | `毎フレーム・操作時` | 確定 | `render_settings/rtx/__init__.py:37`、`viewport.utility` | Python 経路は都度 `get()` 参照。ネイティブ書き戻し経路は非公開バイナリ内。 |
| `/app/omni.usd/loadRenderSettingsFromUsdStage` | `ステージ開閉・展開時` | 確定 | `omni.rtx.settings.core/test_settings.py:438-455`、V-10 実測 | 旧 `customLayerData` → `carb.settings` 反映のみ制御し、新 `RenderProduct` 属性は止めない。 |
| `/app/vulkan` | `起動時1回` | 確定 | `omni.gpu_foundation/extension.toml:9-12, 25-26`、V-11 実測 | `order=-100000, reloadable=false` で起動時にロック。実行中に変えても切り替わらない。 |
| `/rtx/ecoMode/enabled` | `即時リアクティブ` または `毎フレーム・操作時` | 条件付き（非公開バイナリ） | `isaacsim.core.throttling/extension.py:260-295`、V-09/V-11 実測 | `isaacsim.core.throttling` 有効環境では Timeline の Play/Stop 遷移時に自動で上書きされる罠がある。 |
| `/rtx/rendermode` | `即時リアクティブ`（例外：`"abisko"` は起動時 1 回） | 確定 | `rtx_settings_widget.py:46, 77-84`、`RtxSettings.h:784-800` | `RealTimePathTracing` / `PathTracing` 切替はランタイム反映されるが `"abisko"` 判定のみ初回キャッシュ固定。 |
| `/rtx/debugView/pixelDebug/enabled` | `即時リアクティブ` または `毎フレーム・操作時` | 条件付き（非公開バイナリ） | `common_widgets.py:1272-1277`、V-06/V-12 実測 | 有効化時はシェーダバリアント初期化等で起動・初回描画が大幅に重くなる。 |
| `/log/outputStreamLevel` | `起動時1回` | 確定 | `StartupUtils.h:1233` → `LoggingSettingsUtils.h:202, 351`、V-06 実測 | 実行中に変えても無効。実行中のレベル変更は `carb.logging` API を使う。 |
| `/log/enableStandardStreamOutput` | `起動時1回` | 確定 | `StartupUtils.h:1233` → `LoggingSettingsUtils.h:202, 277`、V-06 実測 | CLI 引数または起動前設定でのみ有効。 |
| `/app/settings/persistent` | `起動時1回` | 確定 | `isaacsim.exp.base.kit:206`、V-02/V-13 実測 | 既存 `user.config.json` 読込も止めるため `loadUserConfig=false` とセットで起動時指定する。 |
| `/crashreporter/enabled` | `即時リアクティブ`（プラグイン読込済時のみ） | 確定 | `IWatchedConfig.h:155-156`、`simulation_app.py:284-285` | 起動時に `carb.crashreporter-breakpad.plugin` 自体を未ロードにした場合は後から `True` にしても有効にならない。 |

---

## チートシート 2：デバッグ用設定チートシート（独立項目・V-12 リリースビルド実効性付き）

Isaac Sim 6.2.0 の配布版は `buildConfig='release'` である。リリースビルドで実際に効く項目・条件付き項目・非公開バイナリのため未確認の項目を明確に分けて一覧化する。

| 目的 | キー名 | デバッグ値 | 反映類型 | リリースビルド実効性（V-12 実測） | 観測結果・注意点 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| USD→Fabric 展開の直列化 | `/app/usdrt/population/utils/singleThreaded` | `True` | ステージ開閉時（推定） | 未確認（非公開バイナリ） | 競合バグ（Race Condition）の切り分け・ログ順序固定・C++ ステップ実行に使う。 |
| PhysX GPU 実行の同期化 | `/physics/enableSynchronousKernelLaunches` | `True` | Play 遷移時 | **確定：動作する** | `#ifdef _DEBUG` 制限なし。CUDA カーネルエラー発生箇所を特定しやすくする。 |
| デバッガ接続待ち | `/app/waitForDebugger` | `True` | 起動時 1 回 | **確定：動作する** | 起動直後に PID を表示して完全停止する。**ヘッドレス・CI に混ぜるとハングするため要注意**。 |
| フリーズ（ハング）検知 | `/app/hangDetector/enabled` | `True` | 起動時 1 回 | **確定：動作する** | `timeout=2`＋4.5 秒スリープでちょうど 2.001 秒後に `Hang detected` を発火。 |
| 開発者向け警告の表示 | `/app/enableDeveloperWarnings` | `True` | 起動時／毎フレーム | **確定：動作する** | 警告件数が 11 件 → 70 件へ増加。非推奨 API のコールスタック付き警告が出力される。 |
| USD 診断ログのミュート解除 | `/persistent/app/usd/muteUsdDiagnostics` | `False` | 起動時／操作時 | **確定：動作する** | 通常抑止される `Tf.Warn` 等の OpenUSD 診断メッセージが `[Warning] [omni.usd]` として出力される。 |
| コンソールログの詳細化 | `/log/outputStreamLevel` | `'Info'` | 起動時 1 回 | **確定：動作する** | `[Info]` 行が 1 行 → 31,228 行へ増加。必ず CLI 引数で渡すこと。 |
| ピクセル単位の描画値調査 | `/rtx/debugView/pixelDebug/enabled` | `True` | 即時／毎フレーム | **確定：動作する（重負荷）** | UI トグル直結。他デバッグ設定と併用時、起動〜Viewport 初期化が 21 秒 → 122 秒へ大幅遅延した。 |
| グラフィックス API 検証 | `/renderer/debug/validation/enabled` | `True` | 起動時 1 回 | **条件付き失敗（既定環境）** | Aftermath を自動無効化して Vulkan バリデーション層をロードしようとするが、`VkLayer_khronos_validation.json` 欠落のため既定配布環境ではエラーになる（別途 Vulkan SDK の manifest 配置が必要）。 |
| 実行グラフタスクの直列化 | `/app/execution/debug/forceSerial` | `True` | 未確認 | **未確認（非公開バイナリ）** | 値は受理されるが、リリースビルドでの実行時動作は非公開バイナリのため未確定。 |
| Hydra Sprim 同期の直列化 | `/persistent/omnihydra/parallelHydraSprimSync` | `False` | 未確認 | **未確認（非公開バイナリ）** | テスト引数でも参照される実在キーだが、リリースビルドでの挙動差は未確定。 |
| グラフィックス送信同期化 | `/graphicsmux/forceSyncSubmit` | `True` | 未確認 | **未確認（非公開バイナリ）** | 値は受理されるが、専用ログや明確なフレーム差は未観測。 |
| Fabric 内部データの整合検証 | `/app/settings/fabricValidation` | `True` | 未確認 | **未確認（非公開バイナリ）** | リリースビルドで `#ifdef` 除外されているか有効かは未確定。 |

---

## チートシート 3：テスト・CI 実行用フラグチートシート（独立項目・V-13 確定）

| カテゴリ | フラグ / キー | 推奨値 | 目的・効果 | `omni.kit.test` 自動付与 |
| :--- | :--- | :--- | :--- | :--- |
| **ユーザー環境隔離** | `/app/settings/persistent` | `false` | `user.config.json` への自動保存を停止する。 | なし（個別指定が必要） |
| **ユーザー環境隔離** | `/app/settings/loadUserConfig` | `false` | 既存の `user.config.json` を起動時に読み込まない。 | なし（個別指定が必要） |
| **ユーザー環境隔離** | `--reset-user` | CLI フラグ | 既存 `user.config.json` を無視して初期化する（※`persistent=true` だと上書き破壊するため、隔離テストでは上記 2 フラグ併用の方が安全）。 | なし（個別テストで指定） |
| **終了ハング防止** | `/app/file/ignoreUnsavedOnExit` | `true` | 未保存変更があっても終了確認ダイアログで止めない。 | 起動テスト時のみ付与 |
| **終了ハング防止** | `/app/file/ignoreUnsavedStage` | `true` | `isaacsim.exp.full.kit` が `false` にしているため、`post_quit(0)` 正常終了には必須。 | なし（明示指定を推奨） |
| **ヘッドレス・高速化** | `--no-window`＋`/app/window/enabled` | `false` | ウィンドウを生成せずヘッドレス実行する。 | CI 環境で `--no-window` 自動付与 |
| **ヘッドレス・高速化** | `/app/content/emptyStageOnStart` | `true` | 起動時に空ステージのみ作成する。 | なし |
| **外部通信・ポップアップ抑止** | `/crashreporter/enabled`・`gatherUserStory` | `false` | クラッシュ時 GUI ダイアログによる CI ハングと外部送信を防ぐ。 | `gatherUserStory=0`・`preserveDump=1` 自動付与 |
| **外部通信・ポップアップ抑止** | `/telemetry/enableAnonymousData`・`/telemetry/mode` | `false` / `'test'` | 分析データ汚染と外部送信を抑止する。 | `mode=test` 自動付与 |
| **決定論的ステップ制御** | `/app/runLoops/main/manualModeEnabled` | `true` | 実時間ではなく固定刻みでステップを進める。 | なし |
| **決定論的ステップ制御** | `/app/player/useFixedTimeStepping` | `true` | 固定タイムステップ進行を有効化する。 | なし |
| **テストランナー制御** | `/app/isTestRun`・`/log/flushStandardStreamOutput` | `1` / `1` | テスト実行中マーカー付与と標準出力の即時フラッシュ。 | 自動付与 |
| **テストランナー制御** | `/exts/omni.kit.test/runTestsAndQuit`・`runTestsFilter`・`testExtDefaultTimeout` | `true` / フィルタ / 秒数 | Kit 標準テストランナーの自動終了・対象絞り込み・タイムアウト（既定 300 秒）。 | ランナー設定 |

---

## チートシート 4：ルート直下 62 階層のカテゴリ別索引

`carb_settings_dump.txt` の実ダンプに存在する全 62 ルート階層を 6 領域に分類して完全収録する。

1. **アプリ本体・拡張機能・プラグイン基盤（16 階層）**：`/app` (67)、`/carb` (1)、`/defaults` (3)、`/ext` (5)、`/exts` (132)、`/feature` (2)、`/filter:platform` (3)、`/foundation` (3)、`/omni` (2)、`/omni.kit.plugin` (5)、`/persistent` (16)、`/persistent-defaults` (1)、`/persistent-flags` (1)、`/pluginSearchPaths` (0)、`/plugins` (8)、`/pluginsLoaded` (0)
2. **シミュレーション・物理演算・Isaac Sim 固有機能（6 階層）**：`/isaac` (1)、`/physics` (51)、`/simulation` (1)、`/animGraph` (5)、`/behavior` (4)、`/xr` (1)
3. **USD・アセット読み込み・データキャッシュ（9 階層）**：`/usd` (2)、`/usdResolver` (1)、`/metricsAssembler` (4)、`/readAssetFromUrl` (3)、`/UJITSO` (26)、`/UJITSO-defaults` (3)、`/UJITSO-flags` (3)、`/GRPCDataStoreServer` (1)、`/realm` (13)
4. **描画・RTX レンダリング・GPU・音声（17 階層）**：`/gpu` (1)、`/graphicsmux` (4)、`/drivercachewrapper` (2)、`/ngx` (1)、`/omnihydra` (2)、`/renderer` (27)、`/rendergraph` (8)、`/materialConfig` (3)、`/rtx` (83)、`/rtx-defaults` (78)、`/rtx-flags` (80)、`/rtx-transient` (30)、`/rtx-transient-defaults` (17)、`/rtx-transient-flags` (17)、`/nvindex` (21)、`/profileRenderPreview` (3)、`/audio` (9)
5. **合成データ生成（3 階層）**：`/syntheticdata` (1)、`/syntheticdata-defaults` (1)、`/syntheticdata-flags` (1)
6. **ログ・計測・クラッシュ解析・検証・内部用（11 階層）**：`/log` (32)、`/structuredLog` (20)、`/profiler` (10)、`/omnitrace` (3)、`/observability` (1)、`/crashreporter` (29)、`/telemetry` (15)、`/privacy` (10)、`/validate` (12)、`/0` (1)、`/placeholder` (1)

※ HTML 化時は全 62 階層すべてを 1 行 1 項目のテーブル（カテゴリ・キー名・直下キー数・役割解説）として展開すること。

---

## チートシート 5（末尾配置）：デフォルト側と実設定側の項目数比較表

「デフォルト側の方が項目数が多いのでは？」という直感に対して実ダンプ（`carb_settings_dump.txt`）を集計した結果、**すべての系統で本体側の方がデフォルト側より項目数が多い**。デフォルト側が多く見えるのは、ファイル上で `/rtx-defaults` と `/rtx-flags` が連続して並んでいること、および `/defaults/` の下に `persistent/physics` と `physics` の両方がまとまっているためである。

| 系統 | 集計粒度 | 本体の項目数 | デフォルト側の項目数 | 差分（本体 − デフォルト） | 差が生じる代表例 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/rtx` vs `/rtx-defaults` | 直下サブグループ数 | **83 個** | 78 個 | `+5` | `/rtx/shaderDb/appShaderCachePath`・`/rtx/verifyDriverVersion/enabled`（環境依存値、`rtx-flags=1` のみ） |
| `/rtx-transient` vs `/rtx-transient-defaults` | 直下サブグループ数 | **30 個** | 17 個 | `+13` | `hashed/*` 大半や一時メモリ管理状態値 |
| `/UJITSO` vs `/UJITSO-defaults` | 直下サブグループ数 | **26 個** | 3 個 | `+23` | ローカルキャッシュパス・データストア設定の多くはデフォルト未登録 |
| `/physics` vs `/defaults/physics` | 末端キー数 | **53 個** | 48 個 | `+5` | `/physics/progressBarEnabled`・`progressBarValue` 等の実行時進捗状態 |
| `/persistent/physics` vs `/defaults/persistent/physics` | 末端キー数 | **52 個** | 50 個 | `+2` | `resetOnStop`・`ui/simulator_toggle_exclusive` 等 |
| `/persistent` 全体 vs `/defaults/persistent`＋`/persistent-defaults` | 末端キー数 | **300 個超** | 52 個（51＋1） | `+250 以上` | UI レイアウト・最近開いたファイル履歴・拡張機能有効化一覧など |

### 項目数が 1 対 1 で一致しない 2 つの理由
1. **システム全体で自動生成しているわけではないため**：`ISettings` に既定値保護機能がなく、各拡張機能が「UI の Reset to Defaults に対応させたい項目」だけを個別に登録している。
2. **実行時専用の状態値や環境固定値はリセット対象外のため**：進捗バーの現在値・キャッシュディレクトリパス・実行環境固有のフラグは初期値へ戻す意味がないためデフォルト側へ登録されない。
