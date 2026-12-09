# 01_architecture.html 詳細仕様・完全原稿：`carb.settings` の構造・優先順位・永続化・既定値・リセット

- **出力ファイル**：`01_architecture.html`
- **区分バッジ**：`[解説]`
- **収録図解**：**図 1**（Omniverse Kit の 4 層構成図）、**図 2**（設定の読み込み優先順位・永続化・リセット 3 操作の作用図）
- **対応する検証根拠**：V-01、V-02、V-03、V-04

---

## セクション 1：Omniverse Kit の 4 層構成（「アプリ＝拡張機能の集合」）

### 本文で伝えるべき内容
- Omniverse Kit の実行ファイル本体である `kit.exe` は、Carbonite 基盤・拡張機能マネージャー・Python ランタイムなどの最小限の核（カーネル）に過ぎない。
- そこに `.kit` ファイル（実体は単一ファイル形式の拡張機能定義であり、中身は `extension.toml` と同じ TOML 形式）を渡して「どの拡張機能を有効化するか（`[dependencies]`）」と「各設定項目の初期値を何で上書きするか（`[settings]`）」を指定することで、はじめて 1 つのアプリケーション（Isaac Sim Full、ヘッドレス版、USD Composer など）が組み上がる。
- 各部品となる拡張機能の `extension.toml` が既定値を持ち、それをアプリの設計図である `.kit` ファイルが上書きし、さらに Windows 側では `.bat` ファイルが環境変数や起動引数を渡して `kit.exe` を呼び出す 4 層構造になっている。

| 層 | ファイル種別 | 役割 | 具体例 |
| :--- | :--- | :--- | :--- |
| 第 1 層（核） | `kit.exe` | Carbonite 基盤・設定辞書・拡張機能マネージャー・Python ランタイムを提供する実行本体。 | `C:\isaacsim-6.2.0\kit\kit.exe` |
| 第 2 層（部品） | `extension.toml` | 各拡張機能の依存関係と、部品単位の `carb.settings` 基本既定値（`[settings]`）を宣言する。 | `exts/omni.kit.loop-isaac/config/extension.toml` |
| 第 3 層（設計図） | `.kit` ファイル | 有効化する拡張機能群とアプリ用途別の初期設定上書き値を束ねる設計図。親 `.kit` が子 `.kit` を継承・上書きする。 | `isaacsim.exp.base.kit` → `isaacsim.exp.full.kit` |
| 第 4 層（起動窓口） | `.bat` / CLI 引数 | 環境準備と `.kit` 指定・`--/path/key=value` の起動時上書きを渡して `kit.exe` を起動するラッパー。 | `isaac-sim.bat`、`python.bat` |

### 図 1 SVG 詳細仕様：Omniverse Kit の 4 層構成図（`viewBox="0 0 1120 340"`）
- **レイアウト**：左から右へ 4 つの角丸ボックスを配置し、太い矢印で「組み立て・読み込み」の流れを表す。
  1. **Box 1（`x=24, y=50, w=210, h=210`、青系）**：`① kit.exe（カーネル核）`／内部ミニラベル：`carb.dictionary`・`carb.settings`・`Extension Manager`・`kit-core.json`
  2. **Box 2（`x=284, y=50, w=230, h=210`、緑系）**：`② extension.toml（部品群）`／内部に重なった 3 枚のカード表現：`omni.physx`・`omni.hydra.rtx`・`myext.*`／ラベル：`[dependencies]`＋`[settings]`
  3. **Box 3（`x=564, y=50, w=240, h=210`、紫系）**：`③ .kit ファイル（アプリ設計図）`／内部に継承矢印：`isaacsim.exp.base.kit` → `isaacsim.exp.full.kit`／ラベル：部品の選定＋設定の Override
  4. **Box 4（`x=854, y=50, w=240, h=210`、黄系）**：`④ .bat / CLI 引数（起動窓口）`／内部ラベル：`kit.exe apps/...kit`＋`--/path/key=val`
- **クリック連動インスペクタデータ**：4 箱それぞれをクリックすると、実ファイルパス・役割・書き換え時の影響範囲・具体例を下部インスペクタへ表示する。

---

## セクション 2：`carb.settings` 自体の性質

### 2-1. データ構造とパスの自由度
- **本来のデータ構造**：Carbonite の設定データ（`carb.dictionary`）は、INI のような平坦なテキストではなく、JSON や TOML と同じ「ネストされた階層型の辞書（木構造）」である。スラッシュ区切り（`/app/runLoops/main/rateLimitFrequency`）はその木構造のノードへアクセスするためのパス表記に過ぎない。
- **パスの自由度とガイドライン**：Omniverse の公式ガイドラインでは、拡張機能間のキー衝突を防ぎ発見性を高めるため「`/exts/<拡張機能名>/...` の配下に置き、`extension.toml` の `[settings]` に列挙する」ことが推奨されている。しかし、Carbonite の設定基盤側には書き込み先を強制する制約が存在せず、技術的にはどの拡張機能もルート以下の任意のパスへ自由に読み書きできる。

### 2-2. 設定が露出する 3 パターン
| パターン | 仕組みと特徴 | 評価・注意点 |
| :--- | :--- | :--- |
| **1. `extension.toml` で宣言している設定** | `[settings]` セクションへキーと初期値を書いておき、起動時に `carb.settings` へ自動登録する公式推奨方式。 | 外部から発見・上書きしやすい。 |
| **2. コード内からのみ `carb.settings` を参照する設定** | `extension.toml` に記載せず、C++ や Python コード内で直接 `settings.get("/...")` や `set_default()` を呼ぶ項目。 | 外部ユーザーに変更を想定する設定であれば発見性が悪く保守性の低いアンチパターン。実態は「意図的な隠しデバッグフラグ（例：`/rtx-transient/hashed/0ef719bc...`）」か「記載漏れ・歴史的経緯」の 2 通り。 |
| **3. `carb.settings` へ露出していない設定** | 内部定数や Python コンストラクタ引数・Config オブジェクトのみに閉じている設定。 | `carb.settings` ダンプには現れない。 |

### 2-3. Value が `None` になっている項目が多い理由
ダンプ上で値が `None` となる項目は「宣言だけして未定義のもの」が大半であり、実体は次の 3 パターンに分かれる。
1. **「未指定＝自動判定・無効」を表す任意オプション**：コード側で `settings.get()` が `None` なら自動計算やフォールバックを行い、値が入っていれば上書きする設計（例：任意のパス指定や `/persistent/renderer/multiGpu/enabled`）。
2. **変更購読や枠確保のために先に作られた空ノード**：拡張機能が起動時に特定パスの変更イベントを購読したり、階層ノードだけを作成したりすると、スカラー値が未設定のままキーがツリー上に出現する。
3. **JSON の `null` または未初期化エントリ**：`user.config.json` に `null` がある項目や、`carb.dictionary` 内部で値が未設定のノードは `.get_dict()` 経由で Python の `None` になる。

### 2-4. 特殊な組み込み名前空間（`/app/tokens` と `/filter:platform`）
- **`/app/tokens/*`（パストークン）**：`${kit}`・`${app_documents}`・`${data}`・`${logs}` のように設定値文字列内で展開される環境依存パス変数群。OneDrive バックアップ有効時の Windows 環境では `${app_documents}` が `C:\Users\<user>\Documents` ではなく `C:\Users\<user>\OneDrive\ドキュメント\Kit\apps\Isaac-Sim Full` へ解決される点に注意（V-04 実測）。
- **`/filter:platform/*`**：OS プラットフォーム（`windows-x86_64` / `linux-x86_64` / `linux-aarch64`）に応じて設定値を切り替える条件分岐名前空間（例：Windows では `/isaac/startup/ros_bridge_extension=''`、Linux では `'isaacsim.ros2.bridge'`）。

---

## セクション 3：設定の読み込み優先順位（V-04 実測で確定・反証修正済み）

### 重要修正ポイント（V-04 反証結果）
従来の一般的な理解では「ユーザー TOML（`user.toml`）の後に `user.config.json` が読み込まれる」と思われがちだが、Isaac Sim 6.2.0（Kit 110.4.0）の実機ログ（`Applied configs`）と衝突テストで **逆順であることが確定** した。
`user.config.json` の **後** に `${app_documents}/user.toml` がマージされるため、同じ `/persistent/...` キーが両方に存在すると **`user.toml` が `user.config.json` に勝つ**。

### 正確な読み込み優先順位（1 → 6 の順に後から読み込まれたものが強い）

| 優先順（弱→強） | 読み込み元 | 実ファイル・対象範囲 | 実測根拠（V-04） |
| :--- | :--- | :--- | :--- |
| **1（最弱）** | `kit-core.json` / 各拡張機能の `extension.toml` | `kit/kernel/config/kit-core.json` および有効化済み全拡張機能の `[settings]`。 | `Applied configs` 先頭が `kit-core.json`。 |
| **2** | アプリの `.kit` ファイル | `isaacsim.exp.base.kit` → 継承先の `isaacsim.exp.full.kit`（親 `.kit` が子を上書き）。 | `Applied configs` 2 番目。 |
| **3** | `user.config.json`（`/persistent` 名前空間のみ） | `${data}/user.config.json`（`/app/settings/loadUserConfig=True` のとき適用）。 | `Applied configs` 3 番目。 |
| **4** | ユーザー・システム TOML オーバーライド | `${app_documents}/user.toml`、`${shared_documents}/user.toml`、`C:\ProgramData\NVIDIA Corporation\kit\kit.config.toml`、同アプリ別 `kit.config.toml`（存在する場合のみ順次マージ）。 | `Applied configs` 4 番目。`/persistent/test_verify/prio_conflict_top` 衝突テストで `user.toml` が `user.config.json` に勝利。 |
| **5** | コマンドライン引数 | `--/path/to/key=value`（および `--merge-config` / `-m`）。 | `prio_cli=from_cli` が `user.toml` と `user.config.json` の両方に勝利。 |
| **6（最強・例外）** | 起動後コードの `settings.set()`・一部環境変数 | 初期化コードが `set_default()` ではなく `set()` を無条件に呼ぶ場合や、環境変数（`ISAACSIM_ASSET_ROOT` 等）を優先採用する拡張機能。 | 起動時 `"from_cli"` が実行中 `settings.set()` で `"from_runtime_set"` へ上書きされることを確認。 |

### `user.toml` を書くときの 3 つの実測罠（V-04 確定）
1. **`[settings.*]` ラッパーを付けてはいけない**：`.kit` や `extension.toml` と異なり、`user.toml` はルート直下の名前空間（例：`[persistent.foo]` や `[app.foo]`）を直接書く。`[settings.persistent.foo]` と書くと `/settings/persistent/foo` という別キーになる。
2. **UTF-8 BOM を付けてはいけない**：PowerShell 5.1 の `Set-Content -Encoding UTF8` 等で BOM が付くと、`[Error] [omni.kit.app.plugin] Can't read .../user.toml` で読み込みに失敗する。必ず **BOM なし UTF-8** で保存する。
3. **OneDrive 連携時のパス**：`${app_documents}` の実際の展開先は `/app/tokens/app_documents` で必ず確認する。

---

## セクション 4：永続化（`/persistent`）と既定値退避領域（`/defaults`・`-defaults`・`-flags`）

### 4-1. `/persistent` と `user.config.json` の書き出しタイミング（V-02 確定）
- Kit が自動保存する対象は **`/persistent` 名前空間のみ** である（`SettingsUtils.h:18` `#define PERSISTENT_SETTINGS_PREFIX "/persistent"`）。
- 保存先パスは `/app/userConfigPath`（既定 `${data}/user.config.json`）、自動保存の ON/OFF は `/app/settings/persistent`、起動時読み込みの ON/OFF は `/app/settings/loadUserConfig` で制御する。
- **書き出しタイミングの実測結果（V-02）**：
  - `settings.set("/persistent/test_verify/fine_ping", 789)` 実行直後の同一フレーム内（`frame=0, 0.0 ms`）：まだ書き出されない（`mtime_changed=False`）。
  - **直後の次フレーム更新完了時（`frame=1, 15.0 ms`）**：自動的に `user.config.json` へ書き出される（`mtime_changed=True, has_key=True`）。
  - つまり「`set()` 内の同期書き込み」でも「終了時の一括保存」でもなく、**次メインループ更新時の自動書き出し** である。クラッシュ時でも直前フレーム以前の変更はディスクへ残っている。
- **完全隔離の条件**：既存 `user.config.json` の読み込みと書き込みの両方を完全に止めるには、`--/app/settings/persistent=false` と `--/app/settings/loadUserConfig=false` の **両方** をセットで渡す必要がある（V-02 実測で `user.config.json` が 1 バイトも変更されず、既存キーも読まれないことを確認）。

### 4-2. `/defaults`・`*-defaults`・`*-flags` の正体と「最後の砦」の整理（V-01 確定）
- **なぜ `/defaults/persistent/...` があるのか**：`/persistent/...` はユーザー変更で上書きされるため、元の既定値を退避しておく領域として `/defaults/persistent/...` が使われる（ルート直下 `/~` ではなく `/persistent/~` の控え）。
- **命名規則がチームごとにバラバラな理由**：`carb::settings::ISettings` 自体に `getDefault()` 機能が存在しないため（`ISettings2.h:1075-1255`、`PhysXSettings.cpp:89` に `// Same as in KitSDK, there's no getDefault for settings` と明記）、各拡張機能チームが独自規約で既定値を退避している。
  - **PhysX 系**：先頭に `/defaults` を付ける（`/defaults/physics/...`、`/defaults/persistent/physics/...`）。
  - **RTX / UJITSO / SyntheticData 系**：先頭セグメントの末尾に `-defaults` と `-flags` を付ける（`/rtx-defaults/...`、`/rtx-flags/...`、`RtxSettings.h:58-70`）。
- **書き込み禁止ロックは存在しない（V-01 実測確定）**：
  - `settings.set("/defaults/physics/updateToUsd", False)` および `settings.set("/rtx-defaults/ecoMode/enabled", False)` はどちらも例外なく通り、直後に `False` へ書き換わる。
  - その状態で UI のリセット操作（`reset_settings_in_stage()` / `RestoreDefaultRenderSetting`）を呼ぶと、元の初期値 `True` ではなく **上書き後の `False` が復元されてしまう**。
- **「最後の砦」と保護の仕組み（重要）**：
  - メモリ上の `/defaults` や `/rtx-defaults` はあくまで「実行中に UI リセットが参照する作業用コピー」に過ぎない。
  - **真の「最後の砦」はディスク上の原本（`extension.toml`・`.kit` ファイル・ソースコード内のフォールバック値）** である。
  - さらに **`/defaults` 配下および `*-defaults` 配下は `user.config.json` には一切保存されない**（V-01 実測で `has_defaults_top=False, has_rtx_defaults_top=False` を確認）。そのため、実行中に誤ってメモリ上の `/defaults` を破壊しても、**アプリを再起動すればディスク原本から完全に初期値へ復旧する** 保護構造になっている。

---

## セクション 5：「carb 設定のリセット」は具体的にどこにある何に何をするのか（V-03 確定）

「設定をリセットする」という言葉には作用先がまったく異なる **3 種類の操作** が混在している。ソースコードと実機で確認した正確な作用先は以下の通りである。

| リセット操作 | トリガ（UI / CLI） | 読み取り元 | 書き込み先（何が変わるか） | 破壊範囲・注意点（V-03 実測） |
| :--- | :--- | :--- | :--- | :--- |
| **操作 A-1：Render Settings 個別／セクションリセット** | Render Settings UI の青い四角／セクションリセット（`RestoreDefaultRenderSetting`） | メモリ上の `/<root>-defaults/...`（例：`/rtx-defaults/...`） | メモリ上の本体キー（例：`/rtx/...`）へ上書き。 | メモリ上の `/rtx-defaults` が書き換えられていた場合はその値が復元される。 |
| **操作 A-2：Physics 個別／Preferences リセット** | Physics Preferences 下部 `"Reset Physics Preferences"`／Physics Stage Settings 個別リセット | メモリ上の `/defaults/<path>`（`PhysXSettings.cpp` 固定 14 パス等） | 本体キー（`/physics/...`、`/persistent/physics/...`）へ上書き。Stage Settings では USD ルートレイヤの `customLayerData["physicsSettings"]` から該当キーも削除。 | `/persistent/physics/...` へ書き戻された値は次フレームで `user.config.json` へも反映される。 |
| **操作 B：ユーザー設定全体リセット（`--reset-user`）** | Preferences 左上 `"Reset to Default"`（`restart_kit(sys.argv + ["--reset-user"])`）または CLI `--reset-user` | ディスク上の原本（既存の `user.config.json` を読み込まずに起動） | 起動完了時に **既存の `user.config.json` を既定の `/persistent` ツリーで上書き** する（空ファイル化ではない）。 | **自動バックアップは作られない**。Extension Manager で有効化した拡張機能一覧（実測 23 件）や `/persistent/app/exts/userFolders` もすべて消失する。一方、`exts/`・`pip3-envs/`・`nodegraphs/`・ログ等は削除されない。 |
| **操作 C：アプリの再起動（通常再起動）** | 終了 → 再起動 | ディスク上の原本（`extension.toml`・`.kit`・TOML）＋ `user.config.json`（`/persistent` のみ） | メモリ上の設定ツリー全体を再構築。 | 非 `/persistent` キーの変更と、メモリ上の `/defaults`・`*-defaults` 破壊は完全に消去されて元へ戻る。`/persistent` の変更だけは `user.config.json` から引き継がれる。 |

---

## 図 2 SVG 詳細仕様：設定の読み込み優先順位・永続化・リセット 3 操作の作用図（`viewBox="0 0 1240 560"`）

### インタラクティブ切替ボタン（図の上部に 4 ボタン配置）
- ボタン 1（初期選択）：`全体フロー（読み込み優先順位 1→6 & 永続化）`
- ボタン 2：`操作 A：UI 個別リセット（Render / Physics）`
- ボタン 3：`操作 B：--reset-user / Preferences Reset`
- ボタン 4：`操作 C：アプリ通常再起動`

### 空間配置（左：ディスク層 ／ 中央：メモリ層 `carb.settings` ／ 右：実行時アクター層）
1. **左列「ディスク層（不揮発・最後の砦）」**（`x=20, w=340`、薄い青灰コンテナ枠）：
   - `① kit-core.json / extension.toml`（`y=50`、緑枠「真の最後の砦」）
   - `② .kit ファイル (base → full)`（`y=145`、緑枠「真の最後の砦」）
   - `③ user.config.json`（`y=250`、紫枠「`/persistent` のみ保存」）
   - `④ user.toml / kit.config.toml`（`y=360`、黄枠「`user.config.json` より後にマージ！」バッジ付き）
   - `⑤ CLI 引数 (--/path=val)`（`y=460`、赤枠「起動時最優先」）
2. **中央列「メモリ層（`carb.settings` ツリー）」**（`x=430, w=380`、白コンテナ太枠）：
   - 上段ボックス：`通常キー（/app, /physics, /rtx, /exts 等）`（`y=65`、青枠・再起動で消える）
   - 中段ボックス：`永続名前空間（/persistent/...）`（`y=215`、紫枠・次フレーム 15 ms 後に `user.config.json` へ自動書出）
   - 下段ボックス：`既定値退避コピー（/defaults/...・/rtx-defaults/...）`（`y=365`、黄破線枠・「書き込みロックなし・`user.config.json` には非保存」バッジ付き）
3. **右列「実行時アクター」**（`x=880, w=330`）：
   - `UI（Preferences / Render / Physics）`（`y=80`）
   - `Python / C++ 拡張機能（settings.set()）`（`y=240`、⑥ 実行時最強）
   - `USD Stage（customLayerData["physicsSettings"]）`（`y=400`）

### 矢印とモード別ハイライト仕様
- **全体フローモード**：左列 ①→②→③→④→⑤ から中央列への番号付き読み込み矢印（優先順 1〜5）を表示。さらに中央「`/persistent`」から左列「③ `user.config.json`」へ戻る **紫色の書き込み矢印**（ラベル：`次フレーム自動書出 (実測 15.0 ms)`）と、中央「`/defaults`」から `user.config.json` への **✕ 遮断マーク（非保存保護）** を表示。
- **操作 A モード**：中央「`/defaults`・`/rtx-defaults`」→ 中央「通常キー・`/persistent`」への書き戻し矢印を緑強調し、Physics Stage Settings のみ右列 USD `customLayerData` 削除矢印を強調。無関係なノードを淡色化（spotlight dimming）。
- **操作 B モード**：左列 ③ `user.config.json` の読み込み矢印を赤の ✕ で遮断し、起動後に中央 `/persistent`（初期値）から ③ `user.config.json` へ **赤の警告矢印（バックアップなし上書き・拡張 23 件消失）** を強調。
- **操作 C モード**：中央メモリ層全体をリセット波線で囲み、左列 ①②（原本）＋③（`/persistent` のみ）＋④ から再構築される矢印を強調。「`/defaults` の破損は完全復旧」の注記を表示。

### クリック連動インスペクタ
図中の全 11 ノードおよび主要矢印をクリック可能にし、選択項目の「実パス・優先順位・書き込み可否・検証根拠（V-01〜V-04）」を下部インスペクタへ表示する。
