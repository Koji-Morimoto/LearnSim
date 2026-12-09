# Isaac Sim 6.2.0 carb.settings 検証レポート

- 実施日時：2026-12-04 22:51 〜 2026-12-05 00:08（JST）
- 検証環境：
  - Isaac Sim：`6.2.0-rc.14+release.52805.02189a84.gl`（インストール先：`C:\isaacsim-6.2.0`、標準アプリ：`C:\isaacsim-6.2.0\apps\isaacsim.exp.full.kit`）
  - Omniverse Kit：`110.4.0+feature.386251.187cf21b.gl`（Kernel `210.4.11+release.15522.174283e4.gl`、`buildConfig='release'`）
  - Python / OpenUSD：`Python 3.12` / `OpenUSD 25.11`
  - OS / CPU / RAM：`Windows 11 Pro Version 10.0 (26H2) Build 26300` / `13th Gen Intel(R) Core(TM) i7-13700K`（16 物理コア / 24 論理コア） / `32,485 MB`
  - GPU / ドライバ：`NVIDIA GeForce RTX 3060`（VRAM `12,113 MB`） / `Driver 610.88`
  - ユーザー永続設定ファイル：`C:\Users\TaskM\AppData\Local\ov\data\Kit\Isaac-Sim Full\6.2\user.config.json`
- 環境原状復帰の確認：
  - 検証開始前に退避した `C:\Users\TaskM\AppData\Local\ov\data\Kit\Isaac-Sim Full\6.2` のバックアップから復元を実施した。
  - 復元後の `user.config.json` はサイズ `125,730 bytes`、更新日時 `2026-12-04T22:20:29.0449363+09:00`、SHA-256 `2042f7891ba1c985b89b59abe6d0fe9a2825602c3e0fb10a31fb03820d21d4e3` であり、検証前バックアップとバイト単位で一致することを確認した。
  - V-04 で一時作成した `C:\Users\TaskM\OneDrive\ドキュメント\Kit\apps\Isaac-Sim Full\user.toml` は削除済みであり、存在しないことを確認した。検証スクリプトとログはすべて作業用スクラッチ領域に隔離し、`C:\isaacsim-6.2.0` 内の既存ファイルは一切変更していない。

---

## サマリー表（V-01〜V-14）

| ID | 検証項目 | 判定（確定 / 反証 / 条件付き / 未確認） | 1 行結論 |
| :--- | :--- | :--- | :--- |
| V-01 | `/defaults` および `*-defaults` への書き込み可否と影響範囲 | 確定 | ロックは存在せず `settings.set()` で上書きでき、リセット操作は上書き後の値を復元するが、`user.config.json` には保存されず再起動で元へ戻る。 |
| V-02 | `/app/settings/persistent=True` の書き出しタイミングと隔離範囲 | 確定 | `settings.set()` 同期実行中ではなく直後の次フレーム（1 フレーム後、実測 15.0 ms）に `user.config.json` へ書き出され、`persistent=false` と `loadUserConfig=false` の併用で読み書きを完全に遮断できる。 |
| V-03 | 設定リセット 3 操作の正確な作用先 | 確定 | UI のリセットは Preferences（`--reset-user` 再起動）・Render Settings（`/<root>-defaults` 書き戻し）・Physics（`/defaults` + パス書き戻し）の 3 系統に分かれ、`--reset-user` は `user.config.json` をバックアップなしで初期状態へ上書きする。 |
| V-04 | 設定の読み込み優先順位 6 段階と CLI 引数構文 | 反証（一部修正） | `user.config.json` の後に `${app_documents}/user.toml` がマージされるため、`/persistent` 衝突時は `user.toml` が勝つ。CLI では `null`/`None` は文字列になりキー削除はできない。 |
| V-05 | `/app/usdrt/population/utils/*` の適用タイミングと実挙動 | 確定 | `readLights`・`readMaterials`・`readPrimvars` は既存ステージ上での変更は無効だが、ステージを開き直す前または CLI で指定すると確実に反映される（ステージ開閉・展開時）。 |
| V-06 | 主要設定キー（27 個）の反映タイミング 5 類型 実分類 | 条件付き（非公開バイナリ項目あり） | ソースコードと実機実行により 27 キーを 5 類型へ分類した。`/log/outputStreamLevel` と `/log/enableStandardStreamOutput` は起動時 1 回固定であり、`/app/runLoops/main/manualModeEnabled` は `carb.settings` 経由では 1 フレーム遅れで反映される。 |
| V-07 | Settings UI チェックボックスが「✓」と「縦長の ■」になる現象の正体 | 確定 | チェックマークはフォントグリフではなく ImGui のベクター線分描画であり、日本語拡張機能の有無に依存しない。OFF 時の明灰塗りつぶし（`0xFF9E9E9E`）と `14×14 px` チェックボックスに対する親 `VStack(width=10)` の幅不一致、および変更コールバックによる即時書き戻しが原因である。 |
| V-08 | 即時反映されない設定を UI で変更したときの通知仕様 | 確定 | Kit 全体に統一された再起動通知フラグは存在せず、各ページ拡張機能がトースト通知・モーダルダイアログ・静的テキスト表記・無通知の 4 方式を個別に実装している。 |
| V-09 | `rateLimitUseBusyLoop` と `rateLimitUsePrecisionSleep` の実装と実測差 | 確定 | 60 Hz 制限下の実測で `PrecisionSleep` が目標周期 16.67 ms に最も近く（平均 16.96 ms・CPU 172.9%）、`BusyLoop` は約 1 コア分を追加消費する（CPU 212.4%、OS スリープ比 +85.1 ポイント）。両方 `True` の場合は `BusyLoop` が優先される。 |
| V-10 | `/app/hydra/renderSettings/*` と `loadRenderSettingsFromUsdStage` の役割分担と優先順位 | 確定 | `customLayerData` は `carb.settings` を更新するが、USD `RenderProduct` にオーサリング済みの属性は上書きしない。FSD 有効時は `useUsdAttributes` と `useFabricAttributes` のどちらか一方でも `True` なら `RenderProduct` 属性が描画へ反映され、両方 `False` で `carb.settings` へフォールバックする。 |
| V-11 | RTX 3060 / Win11 / Driver 610.88 での Vulkan vs D3D12 実測差 | 確定 | 同一条件（1280×720、`RealTimePathTracing`、キャッシュ生成済み 2 回目起動）で Vulkan は平均 142.98 FPS（6.994 ms）、D3D12 は平均 135.81 FPS（7.363 ms）であり、どちらも異常なく描画され Vulkan が +5.3% 高速だった。 |
| V-12 | デバッグ用主要設定（12 項目）のリリースビルド実効性 | 条件付き（一部非公開バイナリ） | `waitForDebugger`・`hangDetector`・`enableDeveloperWarnings`・`muteUsdDiagnostics`・`outputStreamLevel`・`enableSynchronousKernelLaunches` はリリースビルドでも確実に動作する。`renderer/debug/validation/enabled` は manifest JSON 欠落により既定環境ではエラーとなり、残り 4 項目は非公開バイナリ内のため実測ログだけでは未確認である。 |
| V-13 | テスト・CI 用隔離フラグ群（9 個）の実効性確認 | 確定 | 9 フラグの併用により、ステージを未保存変更した状態でも通常の `post_quit(0)` で停止せず 18.16 秒で正常終了し、`user.config.json` は 1 バイトも変更されなかった。 |
| V-14 | プライバシー・テレメトリ全 OFF 引数（19 個）の完全性確認 | 条件付き（見落としキーあり） | 19 個すべてが起動後も指定値のまま維持され、Sentry・テレメトリ送信プロセス起動・OpenTelemetry 送信は抑止されたが、`/exts/omni.kit.widget.cache_indicator/check_updates=true` による外部バージョン確認（NGC API）や複数のエンドポイント設定・環境変数が見落としとして残る。 |

---

## 詳細結果（V-01〜V-14）

### V-01：`/defaults` および `*-defaults` への書き込み可否と影響範囲

- **判定**：確定
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\kit\dev\include\carb\settings\detail\ISettings2.h:1075-1255`（`setDefaultInt64`・`setDefaultBool`・`setDefaultFloat64`・`setDefaultString`・`setDefaultsFromDictionary`）：`ISettings` インターフェース自体には既定値専用の保護領域も `getDefault` 関数も存在せず、`getItemType(path) == dictionary::ItemType::eCount`（キー未存在）のときに値を書き込むだけである。
  - `C:\isaac\src\PhysX-omni-110.3\omni\ovruntime\source\omni.physx\plugins\PhysXSettings.cpp:89, 129-134, 156-200`：`// Same as in KitSDK, there's no getDefault for settings` と明記されており、PhysX 拡張が自前で `"/defaults" + path`（例：`/defaults/physics/updateToUsd`）へ既定値のコピーを書き込んでいる。
  - `C:\isaacsim-6.2.0\kit\dev\include\omni\extras\RtxSettings.h:58-70, 153-173, 287-315, 444-532` および `C:\isaacsim-6.2.0\kit\kernel\config\kit-core.json:225-250`：RTX 系は先頭セグメントに `"-defaults"` を付けた `/rtx-defaults/...` へ既定値を退避し、`resetSettingToDefault` がそこから本体キーへ書き戻している。
- **実機検証手順と観測結果**：
  - 実行コマンド：`C:\isaacsim-6.2.0\kit\kit.exe C:\isaacsim-6.2.0\apps\isaacsim.exp.full.kit --no-window --exec v01_v02_run1.py`、終了後に同じコマンド構成で `v01_v02_run2.py` を再起動実行した。
  - 観測結果（Run 1）：
    - 初期値は `/defaults/physics/updateToUsd = True`、`/defaults/physics/resetOnStop = True`、`/rtx-defaults/ecoMode/enabled = True` であった。
    - `settings.set("/defaults/physics/updateToUsd", False)` と `settings.set("/rtx-defaults/ecoMode/enabled", False)` はどちらも例外を送出せず、直後の `settings.get()` で `False` へ書き換わった。
    - 本体側 `/physics/updateToUsd`・`/physics/resetOnStop`・`/rtx/ecoMode/enabled` を `True` に設定したうえで、`omni.physx.get_physx_interface().reset_settings_in_stage()`、`reset_settings_in_preferences()`、および `omni.kit.commands.execute("RestoreDefaultRenderSetting", path="/rtx/ecoMode/enabled")` を実行したところ、3 キーすべてが元の初期値 `True` ではなく上書き後の `False` へ復元された。
    - 実行中および終了後の `user.config.json` にはトップレベルキー `defaults` も `rtx-defaults` も書き出されなかった（`has_defaults_top = False`、`has_rtx_defaults_top = False`）。
  - 観測結果（Run 2、アプリ再起動後）：
    - `/defaults/physics/updateToUsd = True`、`/defaults/physics/resetOnStop = True`、`/rtx-defaults/ecoMode/enabled = True` へ完全に復元された。
- **ドキュメント反映時の注意点**：
  - `/defaults` と `/rtx-defaults` は書き込みロックされた読み取り専用領域ではなく、メモリ上の通常ノードに過ぎない。デバッグや自動スクリプトで誤って `/defaults/...` や `/rtx-defaults/...` を `set()` すると、そのセッション中だけ UI のリセット機能が書き換え後の値を「既定値」として復元してしまう。
  - また、既定値の退避パス規約が PhysX 系（`/defaults/<path>`）と RTX 系（`/<root>-defaults/<subpath>`）で異なる点も明記する必要がある。

### V-02：`/app/settings/persistent=True` の `user.config.json` 書き出しタイミングと隔離範囲

- **判定**：確定
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\kit\dev\include\omni\kit\SettingsUtils.h:18`：`#define PERSISTENT_SETTINGS_PREFIX "/persistent"`。
  - `C:\isaacsim-6.2.0\kit\kernel\config\kit-core.json:121`：`"userConfigPath": "${data}/user.config.json"`。
  - `C:\isaacsim-6.2.0\apps\isaacsim.exp.base.kit:206`：`settings.persistent = true`（`isaacsim.exp.full.kit` が継承）。一方 `C:\isaacsim-6.2.0\apps\isaacsim.exp.base.python.kit:18` は `settings.persistent = false`。
  - `omni.kit.app.plugin.dll` は非公開バイナリであるため、書き出しトリガの C++ 実装箇所はソースコードからは確認できない（実機で確定）。
- **実機検証手順と観測結果**：
  - **書き出しタイミング計測（Run 1 および Run 2）**：
    - `kit.exe apps/isaacsim.exp.full.kit --no-window --exec v01_v02_run1.py` で `settings.set("/persistent/test_verify/ping", 123)` を実行し、0 秒・1 秒・5 秒・15 秒時点の `user.config.json` の更新日時とサイズを記録した。
      - `before_set`：`mtime = 1796394120.367`、`size = 125,730 bytes`、`has_test_verify = False`
      - `at_0s`（`set()` 直後の同一フレーム内）：`mtime = 1796394120.367`（変化なし）、`size = 125,730 bytes`、`has_test_verify = False`
      - `at_1s`（`next_update_async()` でフレームを進めた 1 秒後）：`mtime = 1796394124.504`、`size = 125,790 bytes`（+60 bytes）、`has_test_verify = True`
      - `at_5s`・`at_15s`：変化なし。
    - さらに `v01_v02_run2.py` でフレーム単位の細粒度計測を行った（`settings.set("/persistent/test_verify/fine_ping", 789)`）：
      - `frame = 0`（`0.0 ms`、同期直後）：`mtime_changed = False`、`has_key = False`
      - `frame = 1`（`15.0 ms`、1 回目の `next_update_async()` 完了直後）：`mtime_changed = True`、`has_key = True`
    - 再起動後（Run 2）に `settings.get("/persistent/test_verify/ping")` が `123` を返すことも確認した。
  - **隔離起動の確認（Run 3）**：
    - 実行コマンド：`kit.exe apps/isaacsim.exp.full.kit --no-window --/app/settings/persistent=false --/app/settings/loadUserConfig=false --exec v02_isolated.py`
    - 起動直後に `settings.get("/persistent/test_verify/ping")` は `None`、`settings.get("/persistent/app/exts/enabled")` は空辞書 `{}` であり、既存の `user.config.json` は一切読み込まれなかった。
    - 実行中に `settings.set("/persistent/test_verify/ping2", 456)` を書いて 10 フレーム更新したのちに終了しても、`user.config.json` の更新日時・サイズ（`125,820 bytes`）は変化せず、`ping2` も書き出されなかった（`ISOLATED_MTIME_UNCHANGED=True`）。
- **ドキュメント反映時の注意点**：
  - 「終了時にまとめて書き出される」または「`set()` の中で同期書き込みされる」という説明はいずれも誤りである。実機では「`set()` 直後は未書き出しだが、次のメインループ更新（1 フレーム後、約 15 ms）で自動的にディスクへ反映される」動作となる。したがって、強制終了やクラッシュが発生した場合でも、直前フレーム以前の `/persistent` 変更はすでに `user.config.json` へ保存されている。
  - 既存の `user.config.json` の読み込みと書き込みの両方を完全に遮断したい場合は、`--/app/settings/persistent=false` だけでなく `--/app/settings/loadUserConfig=false` を必ずセットで指定する必要がある。

### V-03：設定リセット 3 操作の正確な作用先

- **判定**：確定
- **ソースコード根拠**：
  1. **Preferences ウィンドウ（`omni.kit.window.preferences-1.8.5`）**：
     - `C:\isaacsim-6.2.0\extscache\omni.kit.window.preferences-1.8.5+187cf21b\omni\kit\window\preferences\scripts\preference_builder.py:56-130`：個別設定行にはリセットボタンを生成しない。
     - `C:\isaacsim-6.2.0\extscache\omni.kit.window.preferences-1.8.5+187cf21b\omni\kit\window\preferences\scripts\pages\globals.py:13-66`：左上の `"Reset to Default"` ボタンは確認ダイアログ表示後に `restart_kit(sys.argv + ["--reset-user"])`（L24）と `post_quit()`（L28）を実行し、`--reset-user` 付きでアプリ全体を再起動する。
  2. **Render Settings ウィンドウおよび共通 Settings ウィジェット（`omni.kit.widget.settings-2.0.1`、`omni.rtx.window.settings-0.8.5`）**：
     - `C:\isaacsim-6.2.0\extscache\omni.kit.widget.settings-2.0.1+187cf21b\omni\kit\widget\settings\settings_model.py:15-34`：`default_path = settingModel._path.replace("/rtx/", "/rtx-defaults/")`（L25）と比較して個別リセットボタンの表示を切り替え、押下時は `settings_widget_builder.py:80-103` から `RestoreDefaultRenderSetting` コマンドを呼ぶ。
     - `C:\isaacsim-6.2.0\extscache\omni.rtx.window.settings-0.8.5+187cf21b.wx64.r.cp312\omni\rtx\window\settings\rendersettingsdefaults.py:52-74`：先頭セグメントを `/<root>-defaults/...` へ変換した値で本体キーを上書きする。全体リセット（`rtx_settings_widget.py:304-305`）は `RestoreDefaultRenderSettingSection(path="/rtx")` を実行する。
  3. **Physics UI（`omni.physx.ui-110.4.4`、`omni.physx.supportui-110.4.4`、`PhysXSettings.cpp`）**：
     - `C:\isaacsim-6.2.0\extscache\omni.physx.ui-110.4.4+110.4.0.wx64.r.cp312.u7f4\omni\physxui\scripts\settings.py:103-106`：Preferences の Physics ページ下部にある `"Reset Physics Preferences"` ボタンは `get_physx_interface().reset_settings_in_preferences()` を呼び、`PhysXSettings.cpp:213-236, 267-293` が 14 個の固定パスを `"/defaults" + path` から書き戻す。
     - 同 `settings.py:161-283`：Physics Stage Settings ウィンドウの個別リセットボタンは、USD ルートレイヤの `customLayerData["physicsSettings"]` から該当キーを削除したうえで `reset_settings_in_stage()`（`PhysXSettings.cpp:239-265`、`"/defaults" + path` から書き戻し）を実行する。
- **実機検証手順と観測結果**：
  - **操作 1（UI 個別リセット）**：V-01 にて `RestoreDefaultRenderSetting` が `/rtx-defaults/...` を、`reset_settings_in_stage()` / `reset_settings_in_preferences()` が `/defaults/...` を本体キーへ書き戻すことを確認した。
  - **操作 2（`--reset-user` 起動引数）**：
    - 実行コマンド：`kit.exe apps/isaacsim.exp.full.kit --no-window --reset-user --exec v03_reset_user.py`
    - 実行前後の `C:\Users\TaskM\AppData\Local\ov\data\Kit\Isaac-Sim Full\6.2` フォルダを比較した結果：
      - `exts/`、`myext.*`、`nodegraphs/`、`pip3-envs/`、`usd_convert_asset_cache/`、クラッシュログ（`crash_*.txt`）は一切削除されず、バックアップファイルも作成されなかった。
      - 起動時に既存の `user.config.json` は読み込まれず、メモリ上の `/persistent/test_verify/ping` は `None`、`/persistent/app/exts/enabled` は空 `{}`、`/persistent/app/exts/userFolders` は `None` となった。
      - ただし `/app/settings/persistent` 自体は `True` のまま起動するため、起動完了後の時点で `user.config.json` は空ファイル化ではなく **既定の `/persistent` ツリーで上書き** された（`125,820 bytes` → `121,261 bytes`、`ping`・ユーザー有効化拡張リスト 23 件・`userFolders` がすべて消失）。
  - **操作 3（アプリ再起動）**：V-01 Run 2 および V-02 Run 1〜2 の結果により、非 `/persistent` キーと `/defaults`・`/rtx-defaults` への書き換えは再起動で完全に消え、`/persistent` 配下のみが `user.config.json` から復元されることを確認した。
- **ドキュメント反映時の注意点**：
  - Preferences の `"Reset to Default"` および CLI の `--reset-user` は、事前の自動バックアップを作らずに `user.config.json` を上書きし、ユーザーが Extension Manager で有効化した拡張機能一覧（`/persistent/app/exts/enabled`）やカスタム拡張フォルダ設定（`/persistent/app/exts/userFolders`）もすべて初期化してしまう。ユーザーへ案内する際は必ず `user.config.json` の手動バックアップを推奨する必要がある。

### V-04：設定の読み込み優先順位 6 段階と CLI 引数構文

- **判定**：反証（優先順位のうち `user.config.json` と `user.toml` の順序が仮説と逆転している）
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\kit\dev\include\carb\extras\AppConfig.h:139-199, 252-272, 331-406`（`ConfigLoadHelper`）：設定辞書は順次 `UpdateAction::eOverwrite` で上書きマージされる。`applyCmdLineOverrides`（L331-406）は、値が `[...]` なら配列、`{...}` なら JSON パーサ経由、それ以外は `setDictionaryElementAutoType` で自動型変換する。
  - `C:\isaacsim-6.2.0\kit\kit.exe --help` 出力：`--merge-config` / `-m`、`--reset-user`、`--/path/to/key=value` の構文を確認。
- **実機検証手順と観測結果**：
  - **実際の設定適用順序（`--/log/outputStreamLevel=info` ログ `run5_v04.log:35-36`）**：
    - `Applied configs: [c:/isaacsim-6.2.0/kit/kernel/config/kit-core.json, C:\isaacsim-6.2.0\apps\isaacsim.exp.full.kit, C:/Users/TaskM/AppData/Local/ov/data/Kit/Isaac-Sim Full/6.2/user.config.json, C:/Users/TaskM/OneDrive/ドキュメント/Kit/apps/Isaac-Sim Full/user.toml]`
    - `Non-existent configs: [C:/Users/TaskM/.nvidia-omniverse/config/privacy.toml, C:/isaacsim-6.2.0/apps/isaacsim.exp.full.gen.kit, C:/Users/TaskM/OneDrive/ドキュメント/Kit/shared/user.toml, C:/ProgramData/NVIDIA Corporation/kit/kit.config.toml, C:/ProgramData/NVIDIA Corporation/kit/isaacsim.exp.full/kit.config.toml]`
  - **`user.config.json` vs `${app_documents}/user.toml` の衝突実測（`v04_retest.py`）**：
    - `user.config.json` に `/persistent/test_verify/prio_conflict_top = "from_user_config_json"`、UTF-8（BOM なし）の `${app_documents}/user.toml` に `[persistent.test_verify]` で `prio_conflict_top = "from_user_toml_top"` を配置し、さらに CLI `--/persistent/test_verify/prio_cli=from_cli` と起動後 `settings.set()` を重ねて実行した。
    - 実測結果：
      - `/persistent/test_verify/prio_conflict_top` = **`"from_user_toml_top"`**（`user.toml` が `user.config.json` に勝利）
      - `/persistent/test_verify/prio_cli` = **`"from_cli"`**（CLI が `user.toml` と `user.config.json` に勝利）
      - `/app/test_verify/cli_vs_user_toml` = 起動時 `"from_cli"` → 実行中 `set()` 後 `"from_runtime_set"`（実行中 `set()` が CLI に勝利）
    - したがって、実際の優先順位（弱 → 強）は以下のとおりである：
      `kit-core.json` / `extension.toml` → `.kit` ファイル（`isaacsim.exp.base.kit` → `isaacsim.exp.full.kit`）→ `user.config.json`（`/persistent`）→ ユーザー・システム TOML（`${app_documents}/user.toml`・`${shared_documents}/user.toml`・`kit.config.toml`）→ CLI 引数（`--/path/key=value`）→ 起動後コードの `settings.set()`。
  - **CLI 引数構文と型変換の実測結果（`v04_prio_cli.py`）**：
    - `--/test_cli/empty_quotes=""` → `""`（`str`）
    - `--/test_cli/empty_bare=` → `""`（`str`）
    - `--/test_cli/b_true=true` / `b_false=false` / `b_True=True` → `True` / `False` / `True`（すべて `bool`）
    - `--/test_cli/b_one=1` / `b_zero=0` → `1` / `0`（**`int` 型**。`bool` 型にはならない）
    - `--/test_cli/arr_idx/0=a --/test_cli/arr_idx/1=b` → `['a', 'b']`（`list`）
    - `--/test_cli/arr_bracket_bare=[a,b]` → `['a', 'b']`（`list`）
    - `--/test_cli/arr_bracket_json=["a","b"]` → `['a', 'b']`（`list`）
    - `--/test_cli/arr_num=[1,2,3]` → `[1, 2, 3]`（`list`）
    - `--/test_cli/null_val=null` → `'null'`（`str`）、`--/test_cli/none_val=None` → `'None'`（`str`）
    - `--/test_cli/del_target_null=null`（初期値 `"initial_val"` に対して）→ `'null'`（`str`）、`del_target_empty=` → `""`（`str`）、`del_target_json_null={}` → `{}`（`dict`）。CLI 引数だけで既存キーを削除・未定義化（`None` 化）する構文は存在しない。
- **ドキュメント反映時の注意点**：
  - **重要罠 1（`user.toml` のセクション名）**：`.kit` ファイルや `extension.toml` と異なり、`user.toml` は `[settings.*]` ラッパーを付けずにルート直下（例：`[persistent.foo]` や `[app.foo]`）を書く。`[settings.persistent.foo]` と書くと `/settings/persistent/foo` という別キーになってしまう（実測確認済み）。
  - **重要罠 2（UTF-8 BOM）**：Windows PowerShell 5.1 の `Set-Content -Encoding UTF8` 等で UTF-8 BOM が付いた `user.toml` を作成すると、Kit は `[Error] [omni.kit.app.plugin] Can't read .../user.toml` を出して読み込みに失敗する。必ず BOM なし UTF-8 で保存する。
  - **重要罠 3（OneDrive 連携時の `${app_documents}` パス）**：OneDrive のフォルダバックアップが有効な Windows 環境では、`${app_documents}` は `C:\Users\<user>\Documents\...` ではなく `C:\Users\<user>\OneDrive\ドキュメント\Kit\apps\Isaac-Sim Full` に解決される。
  - **重要罠 4（PowerShell での JSON 引数クォート）**：PowerShell から `--/k={"a":1}` を渡すと PowerShell が内部の `"` を剥がして `{a:1}` となり JSON パースに失敗し `None` になる。配列は `[a,b]` または `/0=a /1=b` 形式を使う方が安全である。

---

### V-05：`/app/usdrt/population/utils/*` の適用タイミングと実挙動

- **判定**：確定
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\extscache\omni.hydra.usdrt_delegate-7.5.2+187cf21b.wx64.r.cp312\config\extension.toml` および `usdrt.scenegraph-7.6.3\config\extension.toml` に `[settings]` 定義は存在しない。
  - 公開ヘッダ `C:\isaacsim-6.2.0\kit\dev\fabric\include\usdrt\population\UtilsSettings.h:14-44` に 7 キー（`readMaterials`, `readLights`, `readCurves`, `readVolumes`, `readPrimvars`, `singleThreaded`, `populateAllAuthoredAttributes`）の定数が定義されている。L30-44 の `USDRT_POPULATION_UTILS_SETTINGS_AFFECTING_CACHE()` には `singleThreaded` を除く 6 キーが含まれる。
  - 同梱ドキュメント `C:\isaacsim-6.2.0\extscache\usdrt.scenegraph-7.6.3+187cf21b.wx64.r.cp312\docs\fabricsd\configuration.rst:35-181` に既定値（`readLights`/`readMaterials`/`readPrimvars`/`readCurves`/`readVolumes` は `true`、`populateAllAuthoredAttributes`/`singleThreaded` は `false`）が記載されている。
  - `C:\isaacsim-6.2.0\extscache\omni.kit.window.preferences-1.8.5+187cf21b\omni\kit\window\preferences\scripts\pages\rendering_page.py:91-101, 140-159` は `readMaterials`・`readLights`・`readPrimvars` の 3 キーのみ UI に露出し、`SettingChangeSubscription` は一切登録していない。実体の読み込み処理は非公開バイナリ `usdrt.population.plugin.dll` 内にある。
- **実機検証手順と観測結果**：
  - 固定条件：Stage Lighting モード（`/rtx/useViewLightingMode = False`、`/rtx/ecoMode/enabled = False`、FSD 有効 `/app/useFabricSceneDelegate = True`）。テストシーン `v05_scene.usda` は、緑マテリアル（`GreenMat`）と赤 `primvars:displayColor` の両方を持つ床、青 `primvars:displayColor` のみの箱、および高強度 `SphereLight`（`intensity = 50000`）で構成した。各条件で Fabric（`usdrt.Usd.Stage`）の属性構成と Viewport キャプチャ画像の平均 RGB（0〜255）およびライト移動前後の画素絶対差分平均を計測した。
  - **基準状態（すべて `True`）**：
    - Fabric `/World/TestLight` 属性数 = 26 個（`omni:fabric:worldMatrix`・`_worldExtent`・`inputs:diffuse` 等あり）。
    - 平均 RGB = `[13.60, 54.15, 25.81]`（床の緑マテリアルと箱の青 `displayColor` がライトで照らされた状態）。
  - **条件 1（ステージを開いた後に `readLights = False` を設定してライト移動）**：
    - Fabric `/World/TestLight` 属性数 = 26 個のまま変化なし。
    - ライトを `(2.5, -2, 3)` → `(-3.5, -2, 3)` へ移動すると、平均 RGB は `[9.66, 43.20, 19.17]` へ変化し、基準との画素差分平均は **`31.33`** となった。既存ステージ上では無効である。
  - **条件 2（Python で設定変更した後にステージを再オープン）**：
    - `readLights = False` → 再オープン：Fabric `/World/TestLight` の属性は 5 個（USD パススルー最小属性のみ、`omni:fabric:worldMatrix` 等なし）に激減し、平均 RGB は **`[1.32, 1.27, 1.26]`**（ほぼ真っ暗）となった。ライトを移動しても画素差分平均は **`0.003`** であり光が一切反映されない。
    - `readMaterials = False` → 再オープン：平均 RGB が緑優勢 `[13.60, 54.15, 25.81]` から **赤優勢 `[52.72, 15.92, 25.66]`**（差分平均 `25.97`）へ反転した。床の緑マテリアルが読まれず、下層の赤 `primvars:displayColor` へフォールバックしたためである。
    - `readPrimvars = False` → 再オープン：平均 RGB が `[16.67, 53.90, 14.45]`（青チャンネルが 25.81 → 14.45 へ低下、差分平均 `4.98`）となり、Fabric の箱プリムから `primvars:displayColor:interpolation` が消えた。
  - **条件 3（CLI 引数で起動してステージオープン）**：
    - `--/app/usdrt/population/utils/readLights=false`：平均 RGB = **`[1.33, 1.28, 1.27]`**、ライト移動差分 = **`0.006`**（条件 2 と完全に同一）。
    - `--/app/usdrt/population/utils/readMaterials=false --/app/usdrt/population/utils/readPrimvars=false`：平均 RGB = **`[24.67, 23.69, 21.67]`**（マテリアル色も頂点色も消えた無彩色グレー）となり、ライト移動差分は `24.82` でライトのみ機能した。
- **ドキュメント反映時の注意点**：
  - 設定名から推測されやすい「起動時 1 回のみ」という挙動ではなく、**「ステージ開閉・展開時（USD → Fabric の population 時）」** に参照される設定である。ただし開いているステージ上で変更しても即座に再展開されないため、UI やスクリプトで切り替えた後に変化しない場合はステージを開き直す必要がある。

### V-06：主要設定キーの「反映タイミング 5 類型」実分類

- **判定**：条件付き（27 キーすべてをソースコード・実機から分類したが、非公開バイナリ内の 4 キーは一部推定条件を含む）
- **ソースコード根拠および実機検証手順と観測結果**：
  - 27 キーすべての個別判定・根拠・罠は末尾の「V-06 反映タイミング 5 類型 確定マトリクス」に集約した。
  - 実機検証（`kit.exe apps/isaacsim.exp.full.kit --no-window --/app/settings/persistent=false --/app/settings/loadUserConfig=false --exec v06_live.py`）で確定した代表的事実：
    - `/log/outputStreamLevel`・`/log/enableStandardStreamOutput`：起動後 `settings.set("/log/outputStreamLevel", "info")` を実行しても `carb.log_info("V06_MARK_3_...")` は出力されず、`settings.set("/log/outputStreamLevel", "error")` 後も `carb.log_warn("V06_MARK_4_...")` がそのまま出力され、`settings.set("/log/enableStandardStreamOutput", False)` 後も `carb.log_error("V06_MARK_6_...")` が標準出力へ出続けた。両方とも **起動時 1 回固定** である。
    - `/physics/updateToUsd`・`/physics/updateVelocitiesToUsd`：落下中の剛体球（初期 Z = 10.0）に対して Play 中に `False` へ切り替えると Z = `9.7875`・Vz = `-1.962` で USD 反映が即停止し、`True` へ戻すと即座に Z = `8.5612`・Vz = `-5.232` へ更新が再開した（即時リアクティブ）。
    - `/physics/suppressReadback`：Play 中に `True` へ変えても既存 `PxScene` では Z = `7.5393` へ更新が続いたが、Stop 後に再 Play すると Z = `10.0` のまま USD 読み戻しが抑止された（Play 遷移時）。
    - `/physics/enableSynchronousKernelLaunches`：Pause 中に変更して Resume すると、`[Warning] [omni.physx.plugin] PhysX: enableSynchronousKernelLaunches/sceneMultiGPUMode change deferred until next attach; live scenes still reference the current PxCudaContextManager. Stop the simulation for the new setting to take effect.` が実機出力された（Stop 後の次回 Play 遷移時）。
    - `/physics/resetOnStop`：`False` で Stop すると Z = `7.1796` が維持され、`True` で Stop すると Z = `10.0` へ復元された（Stop 操作時参照）。
    - `/app/runLoops/main/manualModeEnabled`：`True` → `False` へ `carb.settings` 経由で切り替えた直後のフレーム列の `dt` は `[0.016667, 0.008341, 0.008686, ...]` となり、`RunLoopRunner.cpp:308-325` の実装どおり **1 フレーム遅れて** 実時間計測へ切り替わった。
- **ドキュメント反映時の注意点**：
  - 「`/log/outputStreamLevel` をスクリプトから変えれば実行中にログ量を絞れる」という誤解が起きやすいが、実際には起動時 1 回のみ `configureDefaultLogger` が読むため、実行中変更は効かない。
  - `/app/useFabricSceneDelegate` はステージ再読み込み時に `UsdContext` が読み直す一方、起動時点で `False` だと `omni.hydra.rtx/config/extension.toml:26` の `filter:setting` により `omni.hydra.usdrt_delegate` 拡張自体がロードされないため、後から `True` にしても有効化できない。

---

### V-07：Settings UI のチェックボックスが「✓」と「縦長の ■」になる（一瞬 ✓ から ■ へ変わる）現象の正体

- **判定**：確定
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\extscache\omni.ui-3.3.10+187cf21b.wx64.r.cp312\bin\omni.ui.dll`（`CheckBox::_drawContent` RVA `0x2d900`）および `C:\isaacsim-6.2.0\extscache\omni.kit.renderer.imgui-2.2.1+187cf21b.wx64.r.cp312\bin\imgui.dll`（`ImGui::Checkbox` RVA `0x6b420`、`ImGui::RenderCheckMark` RVA `0x57e90`）：
    - `ui.CheckBox` は `ImGuiItemFlags_MixedValue`（`0x40`）を一切使用していない。
    - チェック ON 時の `✓` はフォント文字でも SVG でもなく、`ImDrawList::AddPolyline` による 3 点のベクター線分で直接描画している。したがって日本語フォント拡張機能による欠落グリフ（Tofu）ではない。
  - `C:\isaacsim-6.2.0\extscache\omni.kit.widget.settings-2.0.1+187cf21b\omni\kit\widget\settings\style.py:226-231`：
    - `CheckBox::greenCheck` は `font_size: 12`、`background_color: 0xFF9E9E9E`（明るい灰色）、`color: 0xFF23211F`（暗い色の `✓`）と定義されている。そのためチェック OFF 状態が「明るい灰色の塗りつぶし四角（■）」として表示される。
  - `C:\isaacsim-6.2.0\extscache\omni.kit.widget.settings-2.0.1+187cf21b\omni\kit\widget\settings\settings_widget_builder.py:272-293`（`createBoolWidget`）：
    - 親コンテナを `ui.VStack(style={"margin_width": 0}, width=10)` に固定し、その中に `ui.CheckBox(width=10, height=0, name="greenCheck", model=model)` を配置している。一方、`CheckBox::setComputedContentHeight`（`omni.ui.dll` RVA `0x2ddc0`）は `ImGui::GetFrameHeight()`（スタイル適用時 14 px、既定フォントサイズ 16 px 時さらに大）を下限クランプするため、親の 10 px 幅に対して高さ 14 px 以上の縦長クリッピング（`10×14 px` の縦長 ■）が生じ得る。
  - 一瞬 `✓` から `■` へ切り替わる経路：`C:\isaacsim-6.2.0\extscache\omni.kit.widget.settings-2.0.1+187cf21b\omni\kit\widget\settings\settings_model.py:73-77, 137-151` の `SettingModel` は `ChangeSetting` コマンド経由で変更し、購読コールバック（`SettingChangeSubscription`）が値を書き戻すと即座に `_on_dirty()` で OFF（■）へ戻る（実例：`omni.ui\pages_developer.py:73-100` の `Generate Mips`）。
- **実機検証手順と観測結果**：
  - GUI モードで `omni.kit.language.japanese-1.1.4` 有効状態（`v07_with_jp`、`NotoSansJP-SemiBold.ttf`、`locale_id = "ja_JP"`）および無効状態（`v07_no_jp`、`OpenSans-SemiBold.ttf`、`locale_id = None`）の 2 条件で `Preferences > Rendering` と `SettingsWidgetBuilder.createBoolWidget` を実機検証した（`v07_checkbox_ui.py`）。
  - 両条件の観測結果（完全に一致）：
    - `/app/usdrt/population/utils/readLights` の値と型は、初期状態 `repr='True', type='bool'` → `SettingModel.set_value(False)` 直後 `repr='False', type='bool'` → `set_value(True)` 後 `repr='True', type='bool'` であり、`int` 変換や型不一致は一切発生しなかった。
    - `createBoolWidget` が生成した `CheckBox` の計算サイズは、日本語拡張あり・なしの両条件で **`14.0 × 14.0 px`**（親 `VStack` 指定幅 `10 px` を超過）であった。
    - Rendering ページの他ブール設定 12 キーも `None` の `/persistent/renderer/multiGpu/enabled` を除きすべて `bool` 型であった。
- **ドキュメント反映時の注意点**：
  - 「Settings UI で OFF の四角が縦長の ■ に見える・日本語フォントで文字化けしている」と誤認しやすいが、値自体は正常な `bool` であり、フォント欠落でもない。NvidiaDark テーマにおける OFF 状態（明灰塗りつぶし）と、`settings_widget_builder.py:283` の親幅 10 px とチェックボックス実サイズ 14 px のレイアウト不整合による見え方である。

### V-08：即時反映されない設定を UI で変更したときの通知仕様

- **判定**：確定
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\extscache\omni.kit.window.preferences-1.8.5+187cf21b\omni\kit\window\preferences\scripts\preference_builder.py` および `omni.kit.widget.settings-2.0.1` のいずれにも、再起動・再読み込み要求を統一管理するフラグ（`requires_restart` 等）や共通通知機構は存在しない。
  - `preferences_window.py:351-370` が共通で提供するのは再起動実行ヘルパー `restart_kit(args)` のみであり、通知の有無と形式は各ページ拡張機能の個別実装に完全に委ねられている。
  - 実在する 4 パターン：
    1. **トースト通知（`omni.kit.notification_manager.post_notification`）**：`rendering_page.py:272-370`（`useFabricSceneDelegate`・`multiGpu`・レンダラ有効化・`UJITSO`・`OpacityMicromap`）、`omni.kit.material.library\pages\material_page.py:31-35`。
    2. **モーダルダイアログ（`MessageDialog`）＋再起動ボタン**：`omni.ui\pages_developer.py:33-71`（`Generate Mips`）、`preferences\pages\globals.py:30-63`（`"Reset to Default"`）。
    3. **静的テキスト（ラベル・フレーム名・ツールチップ）のみで変更時通知なし**：`omni.physx.ui\scripts\settings.py:88-93`（`"Requires Restart"` / `"Requires Stage Reload"` 表記のみ）、`omni.rtx.settings.core\widgets\common_widgets.py:179, 248-250, 1493, 1574-1581`、`material_page.py:136, 199`。
    4. **通知も表記もなし**：`rendering_page.py:140-159` の `Read materials` / `Read lights` / `Read primvars` や、同 L62 の `Placeholder Texture Color`（多重ポップアップ回避のため購読を意図的に省略とコメント記載）。
- **実機検証手順と観測結果**：
  - V-07 の実機実行時に `Preferences > Rendering` で `readLights` をトグルしても通知は一切出ないこと、ソースコード上で `SettingChangeSubscription` が登録されていないことを確認した。
- **ドキュメント反映時の注意点**：
  - UI で設定を変えたときに警告が出ないからといって即時反映されるとは限らない。特に `Read lights` 等の FSD 詳細設定は変更時通知もラベル上の `(requires scene reload)` 表記も欠落しているため、ドキュメント側で反映タイミングを明示する価値が高い。

---

### V-09：`/app/runLoops/main/rateLimitUseBusyLoop` と `rateLimitUsePrecisionSleep` の実装と実測差

- **判定**：確定
- **ソースコード根拠**：
  - `C:\isaac\IsaacSim\source\extensions\omni.kit.loop-isaac\plugins\omni.kit.loop\RunLoopRunner.cpp:433-454`（`RunLoopThread::update()` 末尾のレート制限待機分岐）：
    - 第 1 分岐（L438-444）：`if (rateLimitUseBusyLoop)` → `while (high_resolution_clock::now() < waitUntil) { ; }`（`CARB_HARDWARE_PAUSE` すら入れない純粋なビジーループ。`PrecisionSleep` より優先される）。
    - 第 2 分岐（L445-448）：`else if (rateLimitUsePrecisionSleep)` → `m_windowsSleep.sleep(waitUntil)`。実装は同ファイル L99-199 の `PrecisionSleep` クラスであり、Windows の `CreateWaitableTimer` + `SetWaitableTimerEx` + `WaitForSingleObject` で OS 起床遅延（`m_mean + stddev` を Welford のオンラインアルゴリズムで逐次学習）を差し引いた時間だけスリープし、最後の端数のみ `CARB_HARDWARE_PAUSE()` でスピン待機する。
    - 第 3 分岐（L449-452）：`else` → `carb::cpp::this_thread::sleep_until(waitUntil)`（標準 OS スリープ）。
  - `C:\isaacsim-6.2.0\exts\omni.kit.loop-isaac\config\extension.toml:30-34`：既定値は `rateLimitEnabled = true`、`rateLimitFrequency = 120`、`rateLimitUseBusyLoop = false`（`rateLimitUsePrecisionSleep` は `RunLoopRunner.cpp:490` で `false` 既定、`kit/apps/omni.app.editor.base.kit:95` で `true`）。
- **実機検証手順と観測結果**：
  - **計測条件（固定）**：空ステージ（`new_stage_async()`）、解像度 `1280×720`、`--no-window`、目標レート `rateLimitEnabled=True, rateLimitFrequency=60.0 Hz`（目標周期 `16.6667 ms`）、VSync `False`、`ecoMode=False`、各パターン前に 30 フレームのウォームアップを実施し、連続 `10.0 秒間`（パターン 4 のみ優先度確認のため `3.0 秒間`）のフレーム間隔（`time.perf_counter()`）とプロセス累計 CPU 時間（`time.process_time()`、全スレッド合算）を計測した。CPU 論理コア数は `24`。
  - 実行コマンド：`kit.exe apps/isaacsim.exp.full.kit --no-window --/app/settings/persistent=false --/app/settings/loadUserConfig=false --/app/renderer/resolution/width=1280 --/app/renderer/resolution/height=720 --/app/vsync=false --/app/window/vsync=false --exec v09_runloop_bench.py`
  - **実測値**：
    - **パターン 1（`BusyLoop=False, PrecisionSleep=False`：標準 OS スリープ）**：
      - フレーム数 `564`（実効 `56.38 FPS`）、フレーム間隔 平均 `17.736 ms`・標準偏差 `4.420 ms`・p95 `18.521 ms`・最大 `77.669 ms`
      - プロセス CPU 使用率：単一コア換算 **`127.30%`**（CPU 時間 `12.734 s / 10.003 s`）、システム全体（24 論理コア基準）**`5.30%`**
    - **パターン 2（`BusyLoop=False, PrecisionSleep=True`：高精度スリープ）**：
      - フレーム数 `590`（実効 **`58.97 FPS`**）、フレーム間隔 平均 **`16.958 ms`**・標準偏差 **`4.310 ms`**・p95 **`17.552 ms`**・最大 `76.857 ms`
      - プロセス CPU 使用率：単一コア換算 **`172.88%`**（CPU 時間 `17.297 s / 10.005 s`、OS スリープ比 `+45.58 pt`）、システム全体 **`7.20%`**
    - **パターン 3（`BusyLoop=True, PrecisionSleep=False`：ビジーループ）**：
      - フレーム数 `547`（実効 `54.31 FPS`）、フレーム間隔 平均 `18.414 ms`・標準偏差 `11.011 ms`・p95 `17.612 ms`・最大 `77.434 ms`
      - プロセス CPU 使用率：単一コア換算 **`212.37%`**（CPU 時間 `21.391 s / 10.072 s`、OS スリープ比 **`+85.07 pt`**）、システム全体 **`8.85%`**
    - **パターン 4（`BusyLoop=True, PrecisionSleep=True`：両方有効時の優先度確認、3.0 秒）**：
      - プロセス CPU 使用率：単一コア換算 **`229.45%`**、システム全体 **`9.56%`**（ビジーループ分岐が優先されることを実測でも確認）。
- **ドキュメント反映時の注意点**：
  - `BusyLoop=True` はほぼ 1 論理コア分を常時 100% 張り付かせるため発熱・電力・他スレッドとの競合が増え、標準偏差も悪化した（11.01 ms）。Windows 環境で 60 Hz 等の周期精度を高めたい場合は `BusyLoop=True` ではなく `PrecisionSleep=True` を選ぶべきであり、省電力・低 CPU 優先なら両方 `False` を選ぶ。
  - なお、全パターン共通で時折 76〜77 ms の単発スパイクが観測されたが、これは待機方式の違いではなくバックグラウンドの定期クエリ等によるフレーム側スパイクである。

### V-10：`/app/hydra/renderSettings/*` と `/app/omni.usd/loadRenderSettingsFromUsdStage` の役割分担と優先順位

- **判定**：確定
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\extscache\omni.usd.schema.render_settings.rtx-1.0.3+187cf21b\config\extension.toml:54-70`：
    - `useUsdAttributes = true`（USD の `RenderProduct` / `RenderSettings` 属性を Hydra が読むか）
    - `saveUsdAttributes = true`（USD へ RenderSettings 属性を書き出すか）
    - `useFabricAttributes = true`（Fabric 有効時に Fabric 上の RenderSettings 属性を読むか）
    - `exts."omni.usd.schema.render_settings.rtx".carbSettings.restoreFromMetadata = false`（`True` の場合のみレガシー互換のため `carb.settings` でオーサリング済み USD 属性を上書きする）
  - `C:\isaacsim-6.2.0\extscache\omni.usd.schema.render_settings.rtx-1.0.3+187cf21b\usd\schema\render_settings\rtx\__init__.py:37, 69-70`（`apply_rtx_schemas`）：`saveUsdAttributes` が `False` なら即リターンし、`usd_attr.IsAuthored()` の属性は `carb.settings` からの上書きをスキップする。
  - `C:\isaacsim-6.2.0\extscache\omni.usd.schema.render_settings.rtx-1.0.3+187cf21b\usd\schema\render_settings\rtx\tests\test_render_settings.py:291-294`：同期方向は `carb.settings` → USD `RenderProduct` への一方向であり、USD 属性編集はグローバル `carb.settings` へは書き戻されない。
  - `C:\isaacsim-6.2.0\extscache\omni.rtx.settings.core-0.7.2+187cf21b\omni\rtx\settings\core\tests\test_settings.py:438-455`：`/app/omni.usd/loadRenderSettingsFromUsdStage` が `customLayerData.renderSettings` → `carb.settings` のロード有無を制御する。
- **実機検証手順と観測結果**：
  - テスト用 `.usda`（`v10_conflict.usda`）に、**`customLayerData.renderSettings`（値 A）** として `rtx:pathtracing:spp = 7`・`rtx:post:tvNoise:grainAmount = 0.25`・`rtx:post:colorgrad:gain = (2.0, 0.2, 0.2)` を記述し、同じファイルの **`RenderProduct` プリム（値 B）** として `omni:rtx:pt:samplesPerIteration = 3`・`omni:rtx:post:tvNoise:filmGrain:amount = 0.85`・`omni:rtx:post:colorGrading:gain = (0.2, 0.2, 2.0)` をオーサリングした（明るい壁＋SphereLight シーン）。
  - **1. 既定構成（すべて `True`、`restoreFromMetadata=False`）**：
    - `carb.settings`：`/rtx/pathtracing/spp = 7`、`/rtx/post/tvNoise/grainAmount = 0.25`（`customLayerData` の値 A がロードされた）。
    - USD `RenderProduct` および Fabric `RenderProduct`：`samplesPerIteration = 3`、`filmGrain:amount = 0.85`、`colorGrading:gain = [0.2, 0.2, 2.0]`（オーサリング済み値 B が維持された）。
    - 描画結果の平均 RGB = **`[157.63, 162.90, 163.03]`**（RenderProduct 側の値 B が描画へ採用された）。
    - 実行中に USD `RenderProduct` の `colorGrading:gain` を `[0.2, 2.0, 0.2]` へ変更すると Fabric 側も `[0.2, 2.0, 0.2]` へ追従したが、`carb.settings` 側には書き戻されなかった。
  - **2. `--/app/omni.usd/loadRenderSettingsFromUsdStage=false`**：
    - `carb.settings` は既定値（`spp = 1`, `grainAmount = 0.05`, `colorgrad:enabled = False`）のまま `customLayerData` を完全にスキップした。一方 USD / Fabric `RenderProduct` の値 B（`3`, `0.85`, `[0.2, 0.2, 2.0]`）はそのまま読み込まれ維持された。
  - **3. `--/app/hydra/renderSettings/useUsdAttributes=false` のみ（`useFabricAttributes=True`, FSD=`True`）**：
    - 描画平均 RGB = **`[157.66, 162.93, 163.05]`**（既定構成と同一）。USD 変更は Fabric へ伝播し、`useFabricAttributes=True` 経路で Viewport へ反映され続けた。
  - **4. `--/app/hydra/renderSettings/useFabricAttributes=false` のみ（`useUsdAttributes=True`, FSD=`True`）**：
    - 描画平均 RGB = **`[157.68, 162.91, 163.08]`**（既定構成と同一）。`useUsdAttributes=True` 経路で USD 側の `RenderProduct` 属性が Viewport へ反映され続けた。
  - **5. 両方 `False`（`useUsdAttributes=false` かつ `useFabricAttributes=false`）**：
    - 描画平均 RGB = **`[169.07, 169.14, 169.11]`** へ大きく変化（既定構成から R +11.4, G +6.2, B +6.1）。USD/Fabric の `RenderProduct` 属性がどちらも無視され、グローバル `carb.settings` 側へフォールバックした。
- **ドキュメント反映時の注意点**：
  - 同じ `.usda` に `customLayerData.renderSettings`（旧形式）と `RenderProduct` 属性（新形式）の両方が存在する場合、`carb.settings` には旧形式の値が入る一方で、実際の描画は新形式の `RenderProduct` 属性が優先される（二重状態のズレが起きる）。
  - FSD 有効環境で `RenderProduct` 経由の読み取りを止めたい場合、`useUsdAttributes=false` だけ、または `useFabricAttributes=false` だけではもう一方の経路が生き残るため、**両方とも `false` にする必要がある**（`omni.replicator.core/config/extension.toml:147-148` でも両方セットで無効化している）。

### V-11：RTX 3060 / Windows 11 / Driver 610.88 における `--/app/vulkan=true` vs `false`（D3D12）の実測差

- **判定**：確定
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\apps\isaacsim.exp.base.kit:214`・`apps\isaacsim.exp.full.kit:164`：`vulkan = true`。
  - `C:\isaacsim-6.2.0\extscache\omni.gpu_foundation-0.0.0+187cf21b.wx64.r.cp312\config\extension.toml:9-12, 25-26`：`order = -100000`・`reloadable = false` で起動直後に `filter:setting` により Vulkan 用 / D3D12 用シェーダキャッシュ拡張とグラフィックスバックエンドをロックする。
- **実機検証手順と観測結果**：
  - **計測条件（固定）**：シーン `v05_scene.usda`、カメラ `/World/MainCam`、解像度 `1280×720`、`--no-window`、レンダリングモード `RealTimePathTracing`、VSync `False`、`rateLimitEnabled=False`、`ecoMode/enabled=False`。各バックエンドで 1 回目起動（シェーダキャッシュ生成・計測破棄）を行ったうえで、**2 回目起動で 60 フレームウォームアップ後に 10.0 秒間** のフレームタイム（`time.perf_counter()`）と出力 PNG の平均 RGB を計測した。
  - **変えた条件**：`--/app/vulkan=true`（Vulkan）と `--/app/vulkan=false`（D3D12）。
  - **実測値**：
    - **Vulkan（`--/app/vulkan=true`）**：
      - 起動ログ：`Driver Version: 610.88 | Graphics API: Vulkan`
      - 計測結果：総フレーム数 `1,430`（`10.001 s`）、平均 FPS = **`142.98 FPS`**、フレームタイム 平均 **`6.994 ms`**・中央値 **`6.589 ms`**・p95 **`7.689 ms`**・標準偏差 `3.581 ms`
      - 出力画像平均 RGB：`[13.62, 54.19, 25.83]`（クラッシュ・描画異常なし）
    - **D3D12（`--/app/vulkan=false`）**：
      - 起動ログ：`Driver Version: 610.88 | Graphics API: D3D12`
      - 計測結果：総フレーム数 `1,359`（`10.006 s`）、平均 FPS = **`135.81 FPS`**、フレームタイム 平均 **`7.363 ms`**・中央値 **`7.422 ms`**・p95 **`8.471 ms`**・標準偏差 `0.746 ms`
      - 出力画像平均 RGB：`[13.61, 54.16, 25.82]`（クラッシュ・描画異常なし）
    - **差分**：同一シーン・同一解像度で、Vulkan は D3D12 に対して平均 FPS が **+5.3%**（平均フレームタイム `-0.369 ms`、中央値 `-0.833 ms`）高速だった。一方、標準偏差は D3D12 の方が小さかった（`0.746 ms` vs `3.581 ms`）。
- **ドキュメント反映時の注意点**：
  - Windows 11 + RTX 3060 + Driver 610.88 では `--/app/vulkan=false` による D3D12 フォールバックも安定して動作し、描画結果も一致する。Vulkan 固有のドライバ不具合切り分け手段として実用可能だが、通常運用では Isaac Sim 6.2.0 既定の Vulkan（`true`）の方が高速である。

---

### V-12：デバッグ用主要設定のリリースビルド（`kit-build-release`）での実効性

- **判定**：条件付き（12 項目中、7 項目はリリースビルド動作を確定、1 項目はファイル欠落により条件付き失敗、4 項目は非公開バイナリ内のため未確認）
- **ソースコード根拠および実機検証手順と観測結果**：
  - 実行方法：`v12_wait_dbg`（10 秒タイムアウト付き）、`v12_hang`（`timeout=2`＋メインスレッド `time.sleep(4.5)`）、`v12_baseline`（既定・`muteUsdDiagnostics=true`、起動〜終了 `21.19 s`、60 フレーム平均 `7.026 ms`）、`v12_all_debug`（対象デバッグフラグ一括 ON、起動〜終了 `122.93 s`、60 フレーム平均 `6.971 ms`）を比較した。
  - **12 項目の個別判定**：
    1. **`/app/execution/debug/forceSerial=true`**：**未確認（非公開バイナリ内）**。リリースビルドで設定値は `True` として受理されるが、参照元が非公開バイナリ（`omni.kit.exec.core`）内であり、専用ログや軽量シーン上のフレーム時間差（`7.026 ms` vs `6.971 ms`）からは実行時動作の有無を断定できない。
    2. **`/persistent/omnihydra/parallelHydraSprimSync=false`**：**未確認（非公開バイナリ内）**。多数の `extension.toml` のテスト引数で `=1` が明示されており実在キーだが、Hydra 内部（非公開バイナリ）の同期処理であり、単一キューブシーンのログ・時間からは実効性を確定できない。
    3. **`/physics/enableSynchronousKernelLaunches=true`**：**動作する（確定）**。`C:\isaac\src\PhysX-omni-110.3\omni\ovruntime\source\omni.physx\plugins\Setup.cpp:364-510` に `#ifdef _DEBUG` 制限はなくリリースビルドにも組み込まれており、V-06 実機で変更時の遅延警告ログ発火も確認した。
    4. **`/graphicsmux/forceSyncSubmit=true`**：**未確認（非公開バイナリ内）**。設定値は `True` として受理されるが、参照元（`gpu.foundation` / `graphicsmux`）が非公開バイナリであり、専用ログが出ず軽量シーンのフレーム時間差も観測されなかった。
    5. **`/app/waitForDebugger=true`**：**動作する（確定）**。リリースビルドでも起動直後に `[omni.kit.app] Waiting for debugger to attach, press any key to skip... [pid: 32456]` を出力して実際にブロックし、10.01 秒のタイムアウトまで起動が停止した。
    6. **`/app/hangDetector/enabled=true`**：**動作する（確定）**。`--/app/hangDetector/enabled=true --/app/hangDetector/timeout=2` で `time.sleep(4.5)` を実行したところ、スリープ開始のちょうど 2.001 秒後（`23,796 ms` → `25,797 ms`）に `[Info] [omni.kit.app.plugin] Hang detected. Asking user if we should crash.` が出力された。
    7. **`/app/settings/fabricValidation=true`**：**未確認（非公開バイナリ内）**。設定値は `True` として受理されるが、検証ログ出力や軽量シーンでの明確な速度低下は観測されず、非公開バイナリ `omni.fabric.plugin` 内でリリースビルド時に有効か無効（`#ifdef` 除外）かは確定できない。
    8. **`/renderer/debug/validation/enabled=true`**：**条件付きで動作（既定配布環境ではエラー）**。リリースビルドでも有効化処理自体は走り、`[Warning] [omni.rtx] Disabling Aftermath. It is not compatible with debug validation layers.` を出力して Vulkan バリデーション層をロードしようとする。しかし `C:\isaacsim-6.2.0\extscache\omni.gpu_foundation-0.0.0+187cf21b.wx64.r.cp312\bin\deps\` に `VkLayer_khronos_validation.dll` は同梱されているものの対になる manifest JSON（`VkLayer_khronos_validation.json`）が存在しないため、`[Error] [omni.rtx] Can't enable the vulkan validation layer...` が出てバリデーション層自体の有効化は失敗する（別途 Vulkan SDK 側の layer manifest 配置等が必要）。
    9. **`/app/enableDeveloperWarnings=true`**：**動作する（確定）**。`v12_baseline`（`false`）では標準出力警告が `11 件` だったのに対し、`v12_all_debug`（`true`）では `70 件` へ増加し、非推奨 API のコールスタック付き開発者警告（例：`[Warning] [carb] 'get_update_event_stream' is deprecated. Use Events 2.0. Callstack: ...` が 25 件）が出力された。
    10. **`/persistent/app/usd/muteUsdDiagnostics=false`**：**動作する（確定）**。`Tf.Warn("V12_SYNTHETIC_USD_TF_WARNING")` を発火させたところ、`muteUsdDiagnostics=true`（`v12_baseline`）では 0 件（完全抑止）、`muteUsdDiagnostics=false`（`v12_all_debug`）では `[Warning] [omni.usd]` として出力された。
    11. **`/log/outputStreamLevel="Info"`**：**動作する（確定）**。標準出力の `[Info]` 行数が `1 件`（既定 `Warning`）から `31,228 件` へ増加した。
    12. **`/rtx/debugView/pixelDebug/enabled=true`**：**動作する（確定、ただし起動遅延を伴う）**。`omni.rtx.settings.core\widgets\common_widgets.py:1275` で UI に露出しており、リリースビルドでも設定が受理される。なお `v12_all_debug` では Aftermath 無効化＋`pixelDebug` 等の組合せにより Viewport 初期化待ち（`await_viewport`）が約 100 秒延長し、起動〜終了時間が `21.19 s` → `122.93 s` へ大幅増加した。
- **ドキュメント反映時の注意点**：
  - `--/app/waitForDebugger=true` はリリースビルドでも即座にプロセスを停止するため、ヘッドレス環境や CI に誤って混ぜると確実にハングする。
  - `--/renderer/debug/validation/enabled=true` はリリース配布パッケージ単体では `VkLayer_khronos_validation.json` 欠落エラーが出て期待どおりに動かない（さらに Aftermath が無効化される副作用がある）。

### V-13：テスト・CI 用隔離フラグ群の実効性確認

- **判定**：確定
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\extscache\omni.kit.test-2.2.3+187cf21b.wx64.r.cp312\omni\kit\test\exttests.py:410-426, 551-559, 603-605, 751-757` および `config/extension.toml:252-253`：`omni.kit.test` のテストランナーが子プロセスへ自動付与する隔離・制御フラグは以下のとおりである。
    - `--/app/isTestRun=1`（テスト実行中マーカー）
    - `--/log/flushStandardStreamOutput=1`、`--/log/file='<output_path>/...'`、`--/log/channels/omni.kit.test.markers=info`
    - `--/crashreporter/dumpDir='<output_path>'`、`--/crashreporter/preserveDump=1`、`--/crashreporter/gatherUserStory=0`（クラッシュ時 GUI ポップアップ抑止）
    - `--/telemetry/mode=test`（テレメトリ分析データの汚染防止）
    - `--/rtx-transient/dlssg/enabled=false`
    - `--/app/file/ignoreUnsavedOnExit=true`（起動のみテスト時に `quitAfter=10` と併用して未保存ダイアログ停止を防ぐ）
    - `--no-window`（`autoAddNoWindow=true` / CI 環境で自動付与）
    - `--/app/enableStdoutOutput=0`（CI 環境のみ）
  - 一方、`omni.kit.test` のランナー自体は `--/app/settings/persistent=false` や `--/app/settings/loadUserConfig=false` や `--reset-user` を全テストへ一律自動付与してはいない（各拡張機能の `[[test]]` セクション側で個別に `--reset-user` や `--/app/settings/persistent=0` を記載している。例：`exts/omni.kit.loop-isaac/config/extension.toml:56, 70`）。
- **実機検証手順と観測結果**：
  - 実行コマンド：指示書指定の 9 フラグすべてを付与して実行した。
    `kit.exe apps/isaacsim.exp.full.kit --/app/settings/persistent=false --/app/settings/loadUserConfig=false --/app/file/ignoreUnsavedOnExit=true --/app/file/ignoreUnsavedStage=true --/app/content/emptyStageOnStart=true --/app/window/enabled=false --/crashreporter/enabled=false --/telemetry/enableAnonymousData=false --no-window --exec v13_ci_test.py`
  - スクリプト内で `/World/DirtyUnsavedCube` を生成してステージを未保存状態（`has_pending_edit = True`）にし、さらに `/persistent/test_verify/v13_should_not_persist = 999` を書き込んだうえで、強制終了ではない通常の `app.post_quit(0)` を呼び出した。
  - 観測結果：
    - 未保存確認ダイアログで停止することなく **総所要時間 `18.16 秒`** で正常終了した（対照実験として V-01 Run 1 で `ignoreUnsavedOnExit=true` を付けずに `post_quit(0)` を呼んだ際は終了がブロックされ続けた）。
    - 終了前後の `user.config.json` は更新日時 `2026-12-04T22:20:29.0449363+09:00`、サイズ `125,730 bytes` で 1 バイトも変更されなかった（`V13_UCFG_UNCHANGED=True`）。
- **ドキュメント反映時の注意点**：
  - `apps/isaacsim.exp.full.kit:162` は `file.ignoreUnsavedStage = false` であるため、ヘッドレス自動実行で通常の `post_quit(0)` を使う場合は `--/app/file/ignoreUnsavedOnExit=true` と `--/app/file/ignoreUnsavedStage=true` の両方を渡さないと終了処理がハングする。

### V-14：クラッシュレポート・プライバシー・テレメトリ全 OFF 起動引数（19 個）の完全性確認

- **判定**：条件付き（指定 19 引数はすべて書き戻されず有効に機能するが、外部通信・更新チェック・環境変数側に見落としが存在する）
- **ソースコード根拠**：
  - `C:\isaacsim-6.2.0\extscache\omni.kit.telemetry-0.5.2+187cf21b.wx64.r.cp312\config\extension.toml:30-55`：`telemetry.dsn`（Sentry URL）・`telemetry.openEndpointUrl` 等 4 つの OpenTelemetry コレクタ URL が定義されている。
  - `C:\isaacsim-6.2.0\extscache\omni.kit.telemetry-0.5.2+187cf21b.wx64.r.cp312\omni\kit\telemetry\impl\sentry_extension.py:74-88`：外部ビルド（`app.is_app_external()`）または `/telemetry/enableSentry=false` で Sentry 初期化をスキップする。
  - `C:\isaacsim-6.2.0\extscache\omni.kit.widget.cache_indicator-3.0.13+187cf21b\config\extension.toml:64-76`：`exts."omni.kit.widget.cache_indicator".check_updates = true`、`ngc_api = "https://api.ngc.nvidia.com/v2"`。
  - 公開ヘッダの環境変数・追加設定：
    - `C:\isaacsim-6.2.0\kit\dev\include\omni\observability\OTelSettings.h:129-132`：`/observability/disabled` および環境変数 `OTEL_SDK_DISABLED=true`（OpenTelemetry SDK 自体のグローバル無効化）。
    - `C:\isaacsim-6.2.0\kit\dev\include\omni\structuredlog\Telemetry.h:146`：環境変数 `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1`。
    - `C:\isaacsim-6.2.0\kit\dev\include\carb\crashreporter\CrashReporterUtils.h:83-97`：環境変数 `CARB_DISABLE_ABORT_HANDLER=1`。
    - `C:\isaacsim-6.2.0\extscache\isaacsim.replicator.agent.core-1.7.10+110.4.0\config\extension.toml:46`：`exts."isaacsim.replicator.agent".telemetry_enabled = true`。
    - `C:\isaacsim-6.2.0\extscache\omni.metropolis.utils-1.2.1+110.4.0.wx64.cp312\config\extension.toml:38`：`exts."omni.metropolis.utils".telemetry_enabled = true`。
- **実機検証手順と観測結果**：
  - 実行コマンド：指示書の 19 引数をすべて渡して起動し（隔離のため `--no-window --/app/settings/persistent=false --/app/settings/loadUserConfig=false --/app/file/ignoreUnsavedOnExit=true --/log/outputStreamLevel=Info` のみ併用）、全 6,231 キーをダンプしてログ（`v14_privacy.out.log`）を検査した。
  - **確認項目 1（19 キーの書き戻し有無）**：
    - 19 個すべてが指定した値のままであり（`/crashreporter/url` も `""` のまま、他の 18 個も指定の `False`/`True` のまま）、起動後に拡張機能によって書き戻されたキーは **0 個** であった。
  - **確認項目 2（ログ内の初期化・送信痕跡）**：
    - `sentry` 初期化・接続ログ：0 件。
    - `omni.telemetry.transmitter` 起動ログ：0 件。
    - OpenTelemetry 送信ログ：0 件。
    - ただし `omni.kit.telemetry.plugin` 自体はローカルのシステム情報収集（`attempting to collect the GPU info.` / `collecting system info.`）と `/crashreporter/data/*` メタデータ（CPU・GPU・`nvidia-smi` 出力・実行中プロセス一覧等）のメモリ格納を依然として実行していた。また `carb.crashreporter-breakpad.plugin` と `omni.observability-otel.plugin` はプラグイン自体はロード・アンロードされていた。
  - **確認項目 3（19 個以外の見落としキー・外部通信・環境変数）**：
    - **実機で外部更新チェック発火を確認した最大の見落とし**：`/exts/omni.kit.widget.cache_indicator/check_updates` が **`true`** のまま残り、`v12_all_debug.out.log:39535-39538` では `https://api.ngc.nvidia.com/v2` へ実際に問い合わせて `check_new_version: 2.4.0`（`UIState.HUB_UPDATE_DETECTED`）を取得していることを確認した。完全遮断には `--/exts/omni.kit.widget.cache_indicator/check_updates=false` が必要である。
    - その他の見落としキー（`v14_result.json` 実測ダンプで確認）：
      - `/observability/disabled`（未定義＝`false` 扱い。OpenTelemetry SDK を止めるなら `true`＋環境変数 `OTEL_SDK_DISABLED=true`）
      - `/structuredLog/outputLevel`（`"all"` のまま残存。`Telemetry.h:694-702` より送信機起動抑止にも関与）
      - `/app/extensions/registryEnabled = true`、`/exts/omni.kit.window.extensions/sync_registry = true`（拡張機能レジストリ同期）
      - `/telemetry/dsn`・`/telemetry/openEndpointUrl`・`/telemetry/openTestEndpointUrl`・`/telemetry/enterpriseOpenEndpointUrl`・`/telemetry/enterpriseOpenTestEndpointUrl`（送信自体は OFF だが URL 文字列が設定ツリー内に残存）
      - 任意拡張有効化時に効くキー：`/exts/isaacsim.replicator.agent/telemetry_enabled = true`、`/exts/omni.metropolis.utils/telemetry_enabled = true`
      - 関連環境変数：`OTEL_SDK_DISABLED=true`、`OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1`、`CARB_DISABLE_ABORT_HANDLER=1`
- **ドキュメント反映時の注意点**：
  - 19 個の引数はテレメトリ送信とクラッシュアップロードの抑止として正しく維持される（書き戻しなし）が、**「外部通信ゼロ」** を謳う場合は `/exts/omni.kit.widget.cache_indicator/check_updates=false`・`/observability/disabled=true`（＋`OTEL_SDK_DISABLED=true`）・`/app/extensions/registryEnabled=false`・`/exts/omni.kit.window.extensions/sync_registry=false` を追加する必要がある。
  - また `/crashreporter/enabled=false` にしても、`omni.kit.telemetry.plugin` がメモリ上の `/crashreporter/data/nvidia-smi` 等へシステム情報を格納する点に注意する（送信されないだけでメモリ上の設定ダンプには含まれるため、設定ダンプを外部共有する際はマスクが必要である）。

---

## V-06 反映タイミング 5 類型 確定マトリクス

| キー名 | 反映類型 | 根拠（ソース箇所または実測） | 備考・罠 |
| :--- | :--- | :--- | :--- |
| `/app/useFabricSceneDelegate` | ステージ開閉・展開時（＋起動時 1 回制約あり） | `kit\dev\include\omni\usd\UsdContext.h:242-247`（ステージロード時の値を次ロードまで保持）、`omni.hydra.rtx\config\extension.toml:26`（`filter:setting` で拡張ロード決定） | 起動時に `false` だと `omni.hydra.usdrt_delegate` が未ロードになり、後から `true` にしてステージ再読込しても有効化できない。 |
| `/app/usdrt/population/utils/readLights` | ステージ開閉・展開時 | `kit\dev\fabric\include\usdrt\population\UtilsSettings.h:15, 33`、V-05 実測（既存ステージ変更は無効、再オープンで平均 RGB `13.60→1.32`） | UI 変更時の通知もラベル上の再読み込み注意書きもない。 |
| `/app/usdrt/population/utils/populateAllAuthoredAttributes` | ステージ開閉・展開時 | `UtilsSettings.h:25, 39`（`SETTINGS_AFFECTING_CACHE` 対象。読み込み本体は非公開バイナリ `usdrt.population.plugin.dll` 内） | キャッシュハッシュに影響するため population 時に評価される。 |
| `/app/usdrt/population/utils/singleThreaded` | ステージ開閉・展開時（推定・非公開バイナリ） | `UtilsSettings.h:19`（`SETTINGS_AFFECTING_CACHE` には非含有。読み込み本体は非公開バイナリ内） | 公開ソースなし。population 実行時参照と推定されるが、プラグイン初期化時 1 回の可能性も残る。 |
| `/physics/updateToUsd` | 即時リアクティブ | `PhysX-omni-110.3\...\OmniPhysX.cpp:451-460`（`subscribeToNodeChangeEvents`）、V-06 実測（Play 中切替で即停止・即再開） | `mCachedSettings.updateToUsd` を即時更新し、次物理ステップ出力から反映される。 |
| `/physics/updateVelocitiesToUsd` | 即時リアクティブ | `OmniPhysX.cpp:473-482`（`subscribeToNodeChangeEvents`）、V-06 実測（Play 中切替で速度更新が即停止・即再開） | `updateToUsd` と同じく変更イベント購読で即反映される。 |
| `/physics/suppressReadback` | Play 遷移時 | `PhysXScene.cpp:1394, 1455-1468`（`createPhysicsScene` でのみ参照、購読なし）、V-06 実測（Play 中変更は無効、Stop→再 Play で抑止） | 既に `PxScene` が生成されている間は変更しても反映されない。 |
| `/physics/resetOnStop` | 毎フレーム・操作時 | `OmniPhysX.cpp:173`（Stop 時の `resetSimulation()` で都度 `getAsBool`）、V-06 実測（Play 中変更が直後の Stop へ反映） | `/persistent/physics/resetOnStop`（`isaacsim.exp.base.kit:274`）とは別キーである点に注意。 |
| `/physics/enableSynchronousKernelLaunches` | Play 遷移時（Stop 後の次回 Play） | `OmniPhysX.cpp:540-549`＋`Setup.cpp:364-420, 510`、V-06 実測（Pause 中変更＋Resume で `change deferred... Stop the simulation` 警告） | 変更イベントは即購読するが、ライブ `PxScene` が残っている間は CUDA コンテキスト再生成が遅延される。 |
| `/physics/cudaDevice` | 起動時 1 回 または Play 遷移時（一部非公開バイナリ） | `Setup.cpp:499-510`（Stop 後 `setupGPU()` で `createOrRefreshPxCudaContextManager` 呼出）、`simulation_app.py:481` | `omni.physx.foundation.plugin.dll` が非公開のため、既存コンテキスト再生成の成否は単一 GPU 環境では未確認。実運用では起動時指定を前提とする。 |
| `/app/runLoops/main/rateLimitEnabled` | 毎フレーム・操作時 | `IsaacSim\...\omni.kit.loop-isaac\plugins\omni.kit.loop\RunLoopRunner.cpp:325, 435, 509`（毎フレーム `updateSettings()` でポーリング） | 同フレーム末尾の待機判定から即座に反映される。 |
| `/app/runLoops/main/rateLimitFrequency` | 毎フレーム・操作時 | `RunLoopRunner.cpp:325, 435-437, 507-508, 528`（毎フレームポーリング） | 同フレーム末尾から反映。なお `dt` の値自体は変更せず、フレーム末尾の待機長のみを制御する（L327-330 コメント）。 |
| `/app/runLoops/main/rateLimitUseBusyLoop` | 毎フレーム・操作時 | `RunLoopRunner.cpp:325, 438-444, 510`（毎フレームポーリング）、V-09 実測 | `rateLimitUsePrecisionSleep` より優先順位が高い（`if / else if` 構造）。 |
| `/app/runLoops/main/rateLimitUsePrecisionSleep` | 毎フレーム・操作時 | `RunLoopRunner.cpp:325, 445-448, 511`（毎フレームポーリング）、V-09 実測 | `rateLimitUseBusyLoop=False` のときのみ有効。初回は Welford 推定が収束するまで数フレーム要する。 |
| `/app/runLoops/main/manualModeEnabled` | 毎フレーム・操作時（1 フレーム遅れ） | `RunLoopRunner.cpp:308-311, 325, 516`、V-06 実測（`False` 切替後 1 フレーム目は `0.016667` のまま、2 フレーム目から実時間 `0.008341`） | `dt` 判定（L308）が `updateSettings()`（L325）より先にあるため、`carb.settings` 経由では次フレームから効く。 |
| `/app/hydra/renderSettings/useUsdAttributes` | 毎フレーム・操作時 または 即時リアクティブ（非公開バイナリ） | `omni.usd.schema.render_settings.rtx\config\extension.toml:66`、`omni.replicator.core\scripts\annotators_default.py:114`（ランタイム切替）、V-10 実測 | 読み込み本体は非公開バイナリ内。FSD 有効時は `useFabricAttributes` と両方 `False` にしないと USD 由来属性が止まらない。 |
| `/app/hydra/renderSettings/useFabricAttributes` | 毎フレーム・操作時 または 即時リアクティブ（非公開バイナリ） | `omni.usd.schema.render_settings.rtx\config\extension.toml:70`、`annotators_default.py:115`、V-10 実測 | 読み込み本体は非公開バイナリ内。`useUsdAttributes` と対で管理する必要がある。 |
| `/app/hydra/renderSettings/saveUsdAttributes` | 毎フレーム・操作時 | `omni.usd.schema.render_settings.rtx\__init__.py:37`、`omni.kit.viewport.utility\__init__.py:301`、`omni.kit.viewport.actions\actions.py:84`（各操作時に都度 `get()`） | Python 経路は都度参照。ネイティブ書き戻し経路は非公開バイナリ内。 |
| `/app/omni.usd/loadRenderSettingsFromUsdStage` | ステージ開閉・展開時 | `omni.rtx.settings.core\tests\test_settings.py:438-455`（Open 前にランタイム設定）、V-10 実測 | Open 時の `customLayerData.renderSettings` → `carb.settings` 反映のみを制御し、USD `RenderProduct` 属性は止めない。 |
| `/app/vulkan` | 起動時 1 回 | `omni.gpu_foundation\config\extension.toml:9-12, 25-26`（`order=-100000`, `reloadable=false`, `filter:setting`）、V-06・V-11 実測 | 起動時にバックエンドがロックされ、実行中に値を反転しても Graphics API は切り替わらない。 |
| `/rtx/ecoMode/enabled` | 即時リアクティブ または 毎フレーム・操作時（非公開バイナリ） | `isaacsim.core.throttling\extension.py:260, 277, 295`、`omni.replicator.core\orchestrator.py:87, 1177`、V-05/V-09/V-11 実測 | `isaacsim.core.throttling` 有効環境では Timeline の Play/Stop 遷移時に自動で上書きされる罠がある。 |
| `/rtx/rendermode` | 即時リアクティブ または 毎フレーム・操作時（例外：`"abisko"` のみ起動時 1 回） | `omni.rtx.window.settings\rtx_settings_widget.py:46, 77-84`（`SettingChangeSubscription`）、`kit\dev\include\omni\extras\RtxSettings.h:784-800`（`abisko` 静的キャッシュ） | 通常の `RealTimePathTracing` / `PathTracing` 切替はランタイム反映されるが、`"abisko"` 判定のみ初回キャッシュで固定される。 |
| `/rtx/debugView/pixelDebug/enabled` | 即時リアクティブ または 毎フレーム・操作時（非公開バイナリ） | `omni.rtx.settings.core\widgets\common_widgets.py:1272-1277`（UI トグル直結）、V-06・V-12 実測 | 読み込み本体は非公開バイナリ内。有効化時はシェーダバリアント初期化等で起動・初回描画が重くなる。 |
| `/log/outputStreamLevel` | 起動時 1 回 | `kit\dev\include\carb\StartupUtils.h:1233` → `LoggingSettingsUtils.h:202, 351-352`（購読なし）、V-06 実測（実行中変更は無効） | 実行中にログレベルを変えるには `carb.settings` ではなく `carb.logging` API を使う必要がある。 |
| `/log/enableStandardStreamOutput` | 起動時 1 回 | `StartupUtils.h:1233` → `LoggingSettingsUtils.h:202, 277`（購読なし）、V-06 実測（実行中 `False` でも標準出力が止まらない） | CLI 引数または起動前設定でのみ有効。 |
| `/app/settings/persistent` | 起動時 1 回（書き出し側の実行中切替は非公開バイナリ） | `apps\isaacsim.exp.base.kit:206`、V-02・V-13 実測（CLI 指定で書き出し抑止を確認） | 起動後の値変更だけで既存 `user.config.json` 読み込みを取り消すことはできないため、`loadUserConfig=false` と共に起動時指定を前提とする。 |
| `/crashreporter/enabled` | 即時リアクティブ（ただしプラグインロード済み時のみ） | `kit\dev\include\omni\kit\IWatchedConfig.h:155-156`（`/crashreporter/` ブランチ監視）、`omni.kit.profiler.window\profiler_utils.py:62`、`simulation_app.py:284-285` | `SimulationApp` 等で `carb.crashreporter-breakpad.plugin` 自体を未ロードにした場合は後から `True` にしても有効にならない。 |
