# Isaac Sim 6.2.0 `carb.settings` 分割ドキュメント生成 マスター仕様書（Antigravity 向け）

本書は、Isaac Sim 6.2.0（Omniverse Kit 110.4.0）の `carb.settings` に関する包括的な分割 HTML ドキュメント群（`index.html`＋`01`〜`06` の全 7 ページ）を、Antigravity の親エージェントおよびサブエージェント群で並列生成するための共通設計書である。

---

## 1. スコープと前提環境

### 対象スコープ（厳守）
- **対象**：`carb.settings` のデータ構造・読み込み優先順位・永続化（`/persistent` と `user.config.json`）・既定値退避領域（`/defaults` / `*-defaults` / `*-flags`）・リセット 3 操作・反映タイミング 5 類型・Settings UI の挙動と通知・性能設定（RunLoop / USD-Fabric-Hydra / RenderSettings 二層同期 / Vulkan）・Python API・CLI 引数構文・デバッグ設定・テスト／CI 隔離設定・プライバシー／テレメトリ遮断設定・ダンプ閲覧ツール。
- **スコープ外（含めないこと）**：Windows スタートメニュー登録、タスクバーへのピン留め、バッチファイルの UTF-8（`chcp 65001`）化など、`carb.settings` 以外の OS 運用手順は一切含めないこと。

### 基準環境（実測・検証済みの一次環境）
| 項目 | 値 |
| :--- | :--- |
| Isaac Sim | `6.2.0-rc.14+release.52805.02189a84.gl`（インストール先：`C:\isaacsim-6.2.0`） |
| Omniverse Kit | `110.4.0+feature.386251.187cf21b.gl`（Kernel `210.4.11`、`buildConfig='release'`） |
| 標準アプリ定義 | `C:\isaacsim-6.2.0\apps\isaacsim.exp.full.kit` |
| Python / OpenUSD | `Python 3.12` / `OpenUSD 25.11` |
| ユーザー永続設定ファイル | `C:\Users\TaskM\AppData\Local\ov\data\Kit\Isaac-Sim Full\6.2\user.config.json` |
| OS / CPU / RAM | `Windows 11 Pro Version 10.0 (26H2) Build 26300` / `Core i7-13700K`（16P / 24T）/ `32,485 MB` |
| GPU / ドライバ | `NVIDIA GeForce RTX 3060`（VRAM `12,113 MB`）/ `Driver 610.88` |

---

## 2. ディレクトリ構成とサブエージェント分担

1 ページ 1 責務へ分割し、親エージェントが全体ハブと共通資産を、サブエージェント 1〜6 が各ページを独立生成する。

```text
carb_settings_docs/
├── assets/
│   ├── theme.css               # 全ページ共通ライトテーマCSS・スティッキーナビ・インスペクタ・表・バッジ
│   └── common.js               # スティッキーナビ現在位置ハイライト・コードコピーボタン・インスペクタ制御共通関数
├── index.html                  # [ハブ] 親エージェント担当：全体マップ・5区分ナビ・目的別ショートカット
├── 01_architecture.html        # [解説] サブ1担当（入力: 00 + 01_architecture.md + report）図1・図2
├── 02_runtime_lifecycle.html   # [解説] サブ2担当（入力: 00 + 02_runtime_lifecycle.md + report）図3
├── 03_performance_sync.html    # [解説] サブ3担当（入力: 00 + 03_performance_sync.md + report）図4・図5
├── 04_handson_howto.html       # [ハンズオン/ハウツー] サブ4担当（入力: 00 + 04_handson_howto.md + report）
├── 05_cheatsheet.html          # [チートシート] サブ5担当（入力: 00 + 05_cheatsheet.md + report）
└── 06_dump_viewer.html         # [ツール] サブ6担当（入力: 00 + 06_dump_viewer.md + carb_settings_dump.txt）
```

### Antigravity 実行時の真偽検証ゲート（必須手順）
各サブエージェントは HTML 書き出しを行う前に、必ず以下の照合を実施すること。
1. **一次根拠との突合**：担当 Markdown（`0X_*.md`）内の数値・ファイルパス・キー名・挙動記述を、`carb_settings_verification_report.md` および実機環境（`C:\isaacsim-6.2.0`）と照合し、食い違いがないか確認する。
2. **未確認項目の厳格な区別**：`carb_settings_verification_report.md` で「未確認（非公開バイナリ内）」または「条件付き」と判定された項目（例：`forceSerial`・`parallelHydraSprimSync`・`forceSyncSubmit`・`fabricValidation`、`singleThreaded` の読み込みタイミング等）を、確定事実のように断定せず、専用の「未確認／条件付き」バッジで明示する。
3. **情報圧縮の禁止**：担当 Markdown に記載された数値・実測条件・ソースコード行番号・ハマりどころ（罠）・具体例を勝手に省略・要約しないこと。空間構造は SVG 図解で視覚化し、本文は精密な技術日本語（主語・述語・条件・単位を省略しない文章）で記述する。

---

## 3. UI・ビジュアル設計基準（ライトテーマ統一仕様）

### 3-1. カラーパレット（ライトテーマ）
長時間の精読やチートシート参照で目が疲れにくい、白〜薄灰ベースの高コントラスト・ライトテーマを全ページ共通で採用する。

```css
:root {
  /* ベース面 */
  --bg-page: #f8fafc;         /* ページ全体背景（ごく薄いスレート白） */
  --bg-surface: #ffffff;      /* カード・表・図解コンテナ背景（純白） */
  --bg-subtle: #f1f5f9;       /* パネル・コードブロック・インスペクタ背景 */
  --bg-hover: #e2e8f0;        /* ホバー面 */
  --border: #cbd5e1;          /* 標準枠線 */
  --border-strong: #94a3b8;   /* 強調枠線・SVG主枠 */

  /* テキスト */
  --text-main: #0f172a;       /* 本文（コントラスト比 15:1 以上） */
  --text-muted: #475569;      /* 補足・ラベル・キャプション */
  --text-dim: #64748b;        /* 薄い補助テキスト */

  /* セマンティック色（SVG図解・バッジ・インスペクタ枠で全ページ統一） */
  --blue: #0284c7;            /* 解説 / 通常本体 / メモリ領域 */
  --blue-bg: #e0f2fe;
  --blue-border: #7dd3fc;

  --green: #059669;           /* ハンズオン / 即時反映 / 推奨・正常 */
  --green-bg: #d1fae5;
  --green-border: #6ee7b7;

  --amber: #d97706;           /* ハウツー / 節目イベント（ステージ開閉・Play遷移）/ 注意 */
  --amber-bg: #fef3c7;
  --amber-border: #fcd34d;

  --rose: #e11d48;            /* 罠・警告 / 起動時1回固定 / データ消失リスク */
  --rose-bg: #ffe4e6;
  --rose-border: #fda4af;

  --purple: #7c3aed;          /* チートシート / 永続化(/persistent)・Fabric / ツール */
  --purple-bg: #ede9fe;
  --purple-border: #c4b5fd;

  --slate-tag: #475569;       /* 未確認（非公開バイナリ） */
  --slate-tag-bg: #e2e8f0;

  /* フォント */
  --font-sans: "Segoe UI", "Hiragino Sans", "Yu Gothic UI", "Meiryo", system-ui, sans-serif;
  --font-mono: "Cascadia Code", "Consolas", "JetBrains Mono", ui-monospace, monospace;
}
```

### 3-2. 共通 UI コンポーネント仕様
1. **スティッキーナビ（Sticky Navigation）**：
   - 画面最上部に `position: sticky; top: 0; z-index: 100;` で常時固定表示されるナビゲーションバー（背景 `rgba(255, 255, 255, 0.94)` + `backdrop-filter: blur(8px)` + 下部ボーダー `1px solid var(--border)`）。
   - 左側にサイトタイトル（`index.html` へのリンク）、中央〜右側に全 7 ページへの切替リンクを配置し、現在開いているページを青系アクティブ表示にする。
   - 各ページ本文の右側または上部に、ページ内セクション見出しへのアンカー目次（スクロール追従）も併設する。
2. **区分バッジ（全ページ・全見出しで統一）**：
   - 記事やセクションの性格が一目で分かるよう、先頭に以下のバッジを付与する。
     - `[解説]`（青 `--blue`）：仕組み・内部構造・設計意図の理解
     - `[ハンズオン]`（緑 `--green`）：手を動かして実機で挙動を体感する演習
     - `[ハウツー]`（黄 `--amber`）：特定目的を達成するための手順・コピペレシピ
     - `[チートシート]`（紫 `--purple`）：現場で即座に引く表・索引
     - `[ツール]`（紫 `--purple`）：インタラクティブ検索・閲覧ユーティリティ
     - `[確定]`（緑） / `[反証修正]`（赤） / `[条件付き]`（黄） / `[未確認:非公開バイナリ]`（灰）：検証ステータスバッジ
3. **クリック連動インスペクタ（Click-linked Inspector）**：
   - 各 SVG 図解の直下に固定配置する詳細解説パネル（左側に 4px のセマンティックカラー帯）。
   - 図中の各要素（箱・矢印・スイッチ・タイムライン帯）はクリック可能（`cursor: pointer` + ホバー時に枠線を強調 + 選択中は青いリング枠）とする。
   - 要素をクリックすると、直下のインスペクタ領域にその要素の「名称・役割・関連 `carb.settings` キー・ソースコード根拠・実測値・ハマりどころ」が即座に切り替わって表示される。
   - **図の読みやすさルール**：SVG 図本体には短い名称・数値・矢印・色番号バッジだけを置き、長い説明文を図の中に詰め込まない（詳細はすべてクリック連動インスペクタ側へ逃がす）。初期表示時にも既定ノードを選択状態にしておき、空箱にならないようにする。
4. **コードブロック**：
   - ライトテーマでも視認性の高い薄灰背景（`#f1f5f9`、枠線 `#cbd5e1`）＋右上に「コピー」ボタン（押下後 1.5 秒間「コピー済み」表示）を全コードブロックに実装する。
5. **印刷・オフライン完結性**：
   - 外部 CDN（Google Fonts や外部 JS ライブラリ）に依存せず、ローカルで `index.html` をブラウザでダブルクリックしただけで全ページ・全 SVG・全 JS が完全に動作すること。

---

## 4. `index.html`（親ハブページ）の詳細仕様

### 構成要素
1. **ヘッダー＆環境バッジ**：
   - タイトル：`Isaac Sim 6.2.0 carb.settings 完全ガイド`
   - サブタイトル：Omniverse Kit 110.4.0 実機・ソースコード検証（V-01〜V-14）に基づく技術解説・演習・リファレンス
   - 対象環境チップ：`Isaac Sim 6.2.0` / `Kit 110.4.0` / `Python 3.12` / `OpenUSD 25.11` / `Windows 11 + RTX 3060`
2. **「今やりたいこと別」クイック導線（4 カード）**：
   - 「仕組みと優先順位・リセットを俯瞰したい」→ `01_architecture.html`
   - 「Script Editor で変えたのに効かない理由を知りたい」→ `02_runtime_lifecycle.html`
   - 「FPS・CPU 負荷・Fabric 同期・描画設定を最適化したい」→ `03_performance_sync.html`
   - 「設定キー・デバッグ／テスト用フラグ・全ダンプを今すぐ引きたい」→ `05_cheatsheet.html` / `06_dump_viewer.html`
3. **全 6 ページカード一覧（区分バッジ・収録図解番号・収録内容の要約付き）**：
   - 各カードにページ番号（01〜06）、区分バッジ、タイトル、含まれる SVG 図解名（例：`図1・図2 収録`）、主要トピック 3〜4 点、ページリンクを配置する。
4. **検証レポート（V-01〜V-14）に基づく「特に重要な発見・反証ハイライト」ボックス**：
   - V-04 反証：`user.config.json` より `user.toml` の方が後からマージされ優先される（従来の「TOML → JSON」説は逆だった）。
   - V-02 確定：`/persistent` 変更は同期書き出しでも終了時一括でもなく「次フレーム（約 15 ms 後）」に `user.config.json` へ自動保存される。
   - V-03 確定：Preferences の `Reset to Default`（`--reset-user`）はバックアップなしで `user.config.json` を上書きし、有効化済み拡張機能リストも消える。
   - V-05/V-06 確定：`readLights` 等はステージ開閉・展開時読み込みであり、既存ステージ上で変えても効かない。`/log/outputStreamLevel` は起動時 1 回固定。
   - V-07 確定：Settings UI の「縦長の ■」は日本語フォント欠落ではなく、OFF 時の明灰塗りつぶしと親 `VStack(width=10)` に対する `14×14 px` 幅超過が原因。
   - V-09 確定：60 Hz 制限下では `BusyLoop` より `PrecisionSleep` の方が周期精度・CPU 効率の両面で優れる。
   - V-10 確定：FSD 有効時に `RenderProduct` 属性を止めるには `useUsdAttributes` と `useFabricAttributes` の **両方** を `false` にする必要がある。
   - V-14 発見：プライバシー 19 引数に加えて `cache_indicator/check_updates=false` 等を切らないと NGC API への外部更新確認が飛ぶ。
