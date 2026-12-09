# 02_runtime_lifecycle.html 詳細仕様・完全原稿：反映タイミング 5 類型・UI の罠・Python API・CLI 構文

- **出力ファイル**：`02_runtime_lifecycle.html`
- **区分バッジ**：`[解説]`
- **収録図解**：**図 3**（設定値が参照されて効くまでの 5 類型タイムライン図）
- **対応する検証根拠**：V-04、V-05、V-06、V-07、V-08

---

## セクション 1：なぜ「`settings.set()` したのに効かない」現象が起きるのか（実体験ケーススタディ）

### 発端となった実測ケース（`readLights=False` の罠）
Script Editor で以下のコードを実行しても、ステージ上のライトを移動すると Viewport 上の光の当たり方はそのまま変化し続ける。

```python
import carb.settings
settings = carb.settings.get_settings()
settings.set("/app/useFabricSceneDelegate", True)
settings.set("/app/usdrt/population/utils/readLights", False)
```

### V-05 実機検証で判明した真実（Stage Lighting モード・3 条件比較）
テストシーン（緑マテリアル＋赤 `displayColor` の床、青 `displayColor` の箱、`intensity=50000` の `SphereLight`）を使い、Viewport 画像の平均 RGB（0〜255）とライト移動前後の画素差分平均、および Fabric（`usdrt.Usd.Stage`）上のライト属性数を計測した。

| 実行条件 | Fabric `/World/TestLight` 属性数 | 平均 RGB | ライト移動時の画素差分平均 | 結果 |
| :--- | :--- | :--- | :--- | :--- |
| **基準（すべて `True`）** | 26 個（`worldMatrix` 等あり） | `[13.60, 54.15, 25.81]` | — | 正常に点灯 |
| **条件 1：ステージを開いた後に `readLights=False` を設定** | **26 個のまま** | `[9.66, 43.20, 19.17]`（移動後） | **`31.33`** | **効かない（既存ライトが Fabric に残り続ける）** |
| **条件 2：`readLights=False` 設定後にステージを開き直す** | **5 個に激減**（`worldMatrix` 消失） | **`[1.32, 1.27, 1.26]`（真っ暗）** | **`0.003`** | **完全に効く（ライトが展開されない）** |
| **条件 3：CLI 引数 `--/app/usdrt/population/utils/readLights=false` で起動** | 5 個 | **`[1.33, 1.28, 1.27]`（真っ暗）** | **`0.006`** | **完全に効く** |

あわせて `readMaterials=False` を再オープン／CLI で試すと床が緑マテリアルから下層の赤 `displayColor`（平均 RGB `[52.72, 15.92, 25.66]`）へ落ち、`readPrimvars=False` で青チャンネルが `25.81 → 14.45` へ低下し、両方 `False` で無彩色グレー `[24.67, 23.69, 21.67]` になることも確認された。

つまり `carb.settings` の設定値はすべてがリアクティブに即反応するわけではなく、**「参照する側のコードがどのライフサイクル時点で `settings.get()` を読むか」によって効くタイミングが 5 類型に分かれる**。

---

## セクション 2：設定値が使われるタイミングの 5 類型

| 類型 | 色（図 3 統一） | 仕組み | Script Editor からの変更 | 代表キー（V-06 確定済み） |
| :--- | :--- | :--- | :--- | :--- |
| **類型 1：起動時 1 回読み込み型** | 赤（`--rose`） | Kit 起動時やプラグイン初期化時に 1 度だけ読んで内部変数・バックエンドを固定する。購読なし。 | **無意味**（CLI 引数・`.kit`・`user.toml` で起動前に渡すしかない） | `/app/vulkan`、`/log/outputStreamLevel`、`/log/enableStandardStreamOutput`、`/app/settings/persistent` |
| **類型 2：ステージ開閉・展開イベント型** | 黄（`--amber`） | New Stage / Open Stage / USD→Fabric Population の瞬間だけ `get()` を呼ぶ。既存展開済みデータへは遡及しない。 | **設定後にステージを開き直せば効く** | `/app/usdrt/population/utils/readLights`・`readMaterials`・`readPrimvars`・`populateAllAuthoredAttributes`、`/app/omni.usd/loadRenderSettingsFromUsdStage`、`/app/useFabricSceneDelegate`（※起動時 `False` 制約あり） |
| **類型 3：Play 遷移時型（Stop → Play）** | 紫（`--purple`） | タイムライン停止から再生へ移行する瞬間（`PxScene` 生成や CUDA コンテキスト再生成時）に初めて読まれる。 | **Play 中に変えても無効。一度 Stop → 再 Play を挟めば効く** | `/physics/suppressReadback`、`/physics/enableSynchronousKernelLaunches`（Pause→Resume 時は `change deferred... Stop the simulation` 警告が出る） |
| **類型 4：毎フレーム・操作時ポーリング型** | 青（`--blue`） | 毎フレームの更新処理や特定操作（Stop 時・属性保存時等）のたびに都度 `settings.get()` を呼ぶ。 | **次フレーム（または直後の操作）から効く**（※1 フレーム遅れる罠あり） | `/app/runLoops/main/rateLimitEnabled`・`rateLimitFrequency`・`rateLimitUseBusyLoop`・`rateLimitUsePrecisionSleep`・`manualModeEnabled`（1 フレーム遅れ）、`/physics/resetOnStop`、`/app/hydra/renderSettings/saveUsdAttributes` |
| **類型 5：即時リアクティブ型（変更購読）** | 緑（`--green`） | `subscribe_to_node_change_events()` 等でキーを監視しており、`settings.set()` の瞬間にコールバックが発火してキャッシュを更新する。 | **即座に効く** | `/physics/updateToUsd`、`/physics/updateVelocitiesToUsd`、`/rtx/rendermode`（`"abisko"` 除く）、`/crashreporter/enabled`（プラグイン読込済時） |

### 類型ごとの実機で判明した代表的な罠（V-06 確定）
1. **`/log/outputStreamLevel` は実行中に変えても効かない**：起動時 1 回のみ `configureDefaultLogger` が読むため、実行中にログレベルを変えたい場合は `carb.settings` ではなく `carb.logging` API を使う必要がある。
2. **`/app/runLoops/main/manualModeEnabled` は 1 フレーム遅れて効く**：`RunLoopRunner.cpp` で `dt` 判定（L308）が `updateSettings()`（L325）より先にあるため、`carb.settings` 経由で `True → False` にしても 1 フレーム目は固定 `0.016667 s` のまま残り、2 フレーム目から実時間 `0.008341 s` へ切り替わる。
3. **`/app/useFabricSceneDelegate` の片道ロック**：起動時点で `False` だと `omni.hydra.rtx/config/extension.toml:26` の `filter:setting` により `omni.hydra.usdrt_delegate` 拡張自体がロードされないため、後から `True` にしてステージを開き直しても有効化できない。
4. **`/rtx/ecoMode/enabled` の自動上書き**：`isaacsim.core.throttling` 有効環境では Timeline の Play/Stop 遷移時に自動で上書きされる。

### 図 3 SVG 詳細仕様：設定値が参照されて効くまでの 5 類型タイムライン図（`viewBox="0 0 1240 460"`）
- **横軸（時間フェーズ・左から右へ 6 区分）**：
  - `[T0] 起動前（.kit / user.toml / CLI）` → `[T1] 起動初期化` → `[T2] ステージ読込・展開` → `[T3] Play OFF → ON` → `[T4] 毎フレーム更新ループ` → `[T5] set() 変更イベント`
- **縦軸（5 本のスイムレーン）**：類型 1（赤）〜類型 5（緑）を 5 段に並べる。
  - 各レーン上に、**「参照される瞬間（読み取りポイント）」を丸い発光ノード（●）** で打ち、**「いつ変更すれば間に合うか（有効変更ウィンドウ）」を塗りつぶし帯** で、「変更しても反映されない手遅れゾーン」を斜線ハッチで描画する。
  - 中央（T4 途中）に縦の破線 **「Script Editor で `settings.set()` を実行した瞬間」** を引き、そこから各類型で「いつまで待てば次の ● に到達するか（類型 1 は到達不可 ✕、類型 2 は T2 へ戻る矢印、類型 3 は Stop→T3 へ戻る矢印、類型 4 は次フレーム、類型 5 はその場で発火）」を視覚化する。
- **インタラクティブフィルタ**：5 類型ボタンまたは各レーン／ノードをクリックすると、下部インスペクタに「該当キー一覧・実機検証結果・典型的なハマり方」を表示する。

---

## セクション 3：Settings UI の罠（V-07・V-08 実機＆バイナリ解析で確定）

### 3-1. チェックボックスの「✓」と「縦長の ■」（および一瞬 ✓ → ■ になる現象）の正体（V-07 確定）
Settings UI で同じブール設定の中に「✓」と「縦長の ■」が混在したり、操作直後に一瞬「✓」になってから「■」へ戻ったりする現象について、`omni.ui.dll`・`imgui.dll`・`omni.kit.widget.settings` の解析と日本語拡張 ON/OFF 比較で以下が確定した。

- **否定された仮説**：
  - 日本語フォント（`NotoSansJP-SemiBold.ttf`）によるグリフ欠落（豆腐化）では **ない**。`ImGui::RenderCheckMark` はフォント文字ではなく `ImDrawList::AddPolyline` による 3 点のベクター線分描画であり、日本語拡張を無効化しても完全に同一の挙動だった。
  - `ImGuiItemFlags_MixedValue` による混在表示でも、値の `int` / `bool` 型不一致でも **ない**（`readLights` の値と型はトグル前後すべて純粋な `bool`）。
- **確定した 3 つの実態**：
  1. **OFF 状態が「明るい灰色の塗りつぶし四角」**：`omni.kit.widget.settings/style.py:226-231` の `CheckBox::greenCheck` は背景色が `0xFF9E9E9E`（明るい灰色）、チェック色が `0xFF23211F`（暗い色）のため、チェック OFF 時に明るい灰色の塗りつぶし四角（■）に見える。
  2. **親幅 10 px に対する 14×14 px の幅超過（縦長クリッピング）**：`settings_widget_builder.py:272-293` の `createBoolWidget` は親コンテナを `ui.VStack(width=10)` に固定して `ui.CheckBox(width=10, height=0)` を置いているが、`CheckBox::setComputedContentHeight` が `ImGui::GetFrameHeight()`（14 px）を下限クランプするため、幅 10 px × 高さ 14 px の **縦長 ■** としてクリップされる。
  3. **一瞬「✓」→「■」へ戻る経路**：`SettingModel` が `ChangeSetting` コマンドで値を変更した直後に、購読コールバック（`SettingChangeSubscription`）側が条件により値を元の `False` へ書き戻すと、`_on_dirty()` が走って即座にチェックが外れて ■ へ戻る（実例：`omni.ui/pages_developer.py:73-100` の `Generate Mips`）。

### 3-2. 即時反映されない設定を UI で変えたときの通知仕様（V-08 確定）
Kit 全体に統一された `requires_restart` のような共通通知機構は **存在しない**。`preferences_window.py` が提供するのは再起動実行ヘルパー `restart_kit(args)` のみであり、通知の出し方は各ページ拡張機能の実装任せで以下の 4 方式に分かれている。

| 通知パターン | 実装例（ソース箇所） | ユーザーから見た体験 |
| :--- | :--- | :--- |
| **1. トースト通知** | `rendering_page.py:272-370`（`useFabricSceneDelegate`、`multiGpu`、`UJITSO`）、`material_page.py:31-35` | 画面右下に `omni.kit.notification_manager` のバナーが出る。 |
| **2. モーダルダイアログ＋再起動ボタン** | `omni.ui/pages_developer.py:33-71`（`Generate Mips`）、`preferences/pages/globals.py:30-63`（`Reset to Default`） | ポップアップダイアログが出てそのまま再起動できる。 |
| **3. 静的テキスト表記のみ（変更時通知なし）** | `omni.physx.ui/scripts/settings.py:88-93`（`"Requires Restart"` / `"Requires Stage Reload"`）、`omni.rtx.settings.core` | ラベルやツールチップに書いてあるだけで、変更してもポップアップは出ない。 |
| **4. 通知も表記も一切なし** | `rendering_page.py:140-159`（`Read materials` / `Read lights` / `Read primvars`）、同 L62（`Placeholder Texture Color`） | 切り替えても無反応に見え、「効いたのか分からない」状態になる。 |

---

## セクション 4：Python API と CLI 引数構文の実仕様

### 4-1. Python API（`carb.settings`）の使い分けと購読の罠
- **`settings.get(path)`**：指定パスの値を取得。キー未存在時は `None`。
- **`settings.set(path, value)`**：既存の値を無条件に上書きする。
- **`settings.set_default(path, value)`**：キーがまだ存在しない（`ItemType::eCount`）ときだけ値を書き込む（`ISettings2.h:1075-1255`）。拡張機能の初期化コードでは CLI 引数や `.kit` の上書きを潰さないよう必ずこちらを使う。
- **`settings.get_settings_dictionary(path)`**：`carb.dictionary.Item` を取得し、`.get_dict()` で Python 辞書へ一括変換できる（ダンプ・探索用）。
- **`settings.subscribe_to_node_change_events(path, callback)`**：値変更を監視する。**罠：戻り値の購読ハンドルをインスタンス変数等へ保持し忘れると、Python の GC（ガベージコレクション）で即時解放されてコールバックが消滅する。また終了時（`on_shutdown`）に明示的に `unsubscribe_to_change_events()` で解除しないとホットリロード時に重複発火やリークの原因になる。**
- **パストークン展開**：`carb.tokens.get_tokens_interface().resolve("${app_documents}/user.toml")` で `/app/tokens/*` を実パスへ解決できる。

### 4-2. CLI 引数構文と型変換の実測ルール（V-04 確定）
`kit.exe` へ渡す `--/path/to/key=value` の型変換（`AppConfig.h:331-406`）を実測した結果は以下の通り。

| 渡した引数 | 格納される Python 値 | 型 | 注意点・罠 |
| :--- | :--- | :--- | :--- |
| `--/k=""` または `--/k=` | `""` | `str` | 空文字の指定はどちらも有効。 |
| `--/k=true` / `false` / `True` | `True` / `False` / `True` | `bool` | 大文字小文字を問わず `bool` になる。 |
| `--/k=1` / `0` | `1` / `0` | **`int`** | **`bool` にはならない**（型厳密チェックするコードでは注意）。 |
| `--/k/0=a --/k/1=b` | `['a', 'b']` | `list` | インデックス指定で配列化できる。 |
| `--/k=[a,b]` / `--/k=["a","b"]` / `--/k=[1,2,3]` | `['a', 'b']` / `[1, 2, 3]` | `list` | PowerShell では JSON 文字列の `"` が剥がされるため、配列は `[a,b]` または `/0=a` 形式が安全。 |
| `--/k=null` / `--/k=None` | `'null'` / `'None'` | **`str`** | **キー削除や `None`（未定義化）は CLI 引数だけではできない**（ただの文字列として入る）。 |
| `--/k={}` | `{}` | `dict` | 空辞書で上書きすることは可能。 |
