# 04_handson_howto.html 詳細仕様・完全原稿：ハンズオン演習＆目的別ハウツーレシピ

- **出力ファイル**：`04_handson_howto.html`
- **区分バッジ**：前半 `[ハンズオン]` ／ 後半 `[ハウツー]`
- **対応する検証根拠**：V-01、V-02、V-04、V-05、V-06、V-13、V-14
- **スコープ確認**：`carb.settings` のみに専念する（スタートメニュー登録や UTF-8 バッチ化は含めない）。

---

## 第 1 部 `[ハンズオン]`：手を動かして理解する 3 本のミニ演習

### 演習 1：階層ダンプで自分の環境を段階的に探索する
- **目的**：ルート直下 62 階層の全体像から、気になるカテゴリだけを掘り下げる手順を体感する。
- **手順**（Script Editor または `SimulationApp` 起動後の Python で順に実行）：
  1. `max_depth=1` でルート直下のカテゴリと子キー数だけを確認する。
  2. 気になったカテゴリ（例：`root="/physics"`, `root="/app/runLoops"`）を指定し、`max_depth=None` で全展開する。
- **実行コード**（対話表示用 `dump_carb_settings` 完全版をそのまま掲載）：
```python
import carb.settings


def dump_carb_settings(root: str = "/", max_depth: int | None = 2) -> None:
    """carb.settings の指定パス以下を、指定階層まで Key=Value 形式で 1 行ずつ出力する。"""
    settings = carb.settings.get_settings()
    normalized_root = root.strip("/")
    item = settings.get_settings_dictionary(f"/{normalized_root}" if normalized_root else "")
    if item is None:
        print(f"Setting path not found: {root}")
        return

    def _walk(node: object, path: str, depth: int) -> None:
        if isinstance(node, dict):
            if max_depth is not None and depth >= max_depth:
                print(f"{path or '/'}=<dict ({len(node)} keys)>")
                return
            if not node:
                print(f"{path or '/'}={{}}")
                return
            for key in sorted(node.keys()):
                _walk(node[key], f"{path}/{key}", depth + 1)
        else:
            print(f"{path or '/'}={node!r}")

    prefix = f"/{normalized_root}" if normalized_root else ""
    _walk(item.get_dict(), prefix, 0)


# Step 1: ルート直下だけを見る
dump_carb_settings(root="/", max_depth=1)
# Step 2: 気になるカテゴリだけ最深部まで見る
# dump_carb_settings(root="/app/runLoops", max_depth=None)
```

### 演習 2：反映タイミング 5 類型の違いを 1 分で体感する
- **目的**：「なぜ Script Editor で `set()` したのに効かないのか」を 4 種類の代表的なキーで比較体験する。
- **手順**：
  1. **起動時 1 回型（無効を確認）**：`settings.set("/log/outputStreamLevel", "info")` の直後に `carb.log_info("TEST")` を呼んでもコンソールへ出ないことを確認する（V-06 実測済み）。
  2. **ステージ開閉・展開型**：Stage Lighting モードでライトを置いたステージ上で `settings.set("/app/usdrt/population/utils/readLights", False)` を実行 → ライトを動かしても光が変わることを確認 → 同じステージを開き直すと真っ暗になりライト移動も効かなくなることを確認（V-05 実測済み）。
  3. **Play 遷移型 vs 即時リアクティブ型**：剛体球を落下させながら Play 中に `/physics/updateToUsd=False` にすると即座に USD 側の座標更新が止まる（即時リアクティブ）のに対し、`/physics/suppressReadback=True` は Play 中に変えても効かず、Stop → 再 Play 後に初めて効く（Play 遷移型）ことを確認する（V-06 実測済み）。

### 演習 3：永続化（1 フレーム後保存）と `/defaults` の再起動復元を確かめる
- **目的**：`user.config.json` への書き出しタイミングと、`/defaults` 非保存保護を安全に確認する（**必ず終了前にテストキーを削除して原状復帰する**）。
- **手順**：
  1. `user.config.json`（`/app/userConfigPath`）の更新日時を確認する。
  2. 非永続キー `/app/test_verify/temp_flag=True` と永続キー `/persistent/test_verify/ping=123`、および `/defaults/physics/updateToUsd=False` を実行する。
  3. 次のフレーム更新（約 15 ms 後）に `user.config.json` の更新日時が変わり、ファイル内に `ping` だけが書かれ（`temp_flag` と `/defaults` は書かれない）ことを確認する。
  4. アプリを再起動し、`ping` だけが残り、`/defaults/physics/updateToUsd` が `True` へ自動復旧していることを確認したうえで、`settings.destroy_item("/persistent/test_verify")` 等でテストキーを掃除する。

---

## 第 2 部 `[ハウツー]`：目的別の設定・運用レシピ

### ハウツー 1：全設定を「眺める用（整形 JSON）」と「検索用（スラッシュ・フラット）」で書き出す
- **使い分け**：構造・親子関係を俯瞰したいときは **JSON 版**、grep や 1 行部分一致でキー名を探したいときは **フラットテキスト版**（または `06_dump_viewer.html` へ読み込んで両方切り替え）を使う。
- **プライバシー注意（V-14 発見）**：全ダンプの `/crashreporter/data/nvidia-smi` や `/crashreporter/data/systemInfo`、`/app/tokens/*` にはローカルユーザー名・PC 環境・実行中プロセス一覧が含まれるため、外部へ共有する前に必ずマスクまたは該当枝を除外する。

#### レシピ 1-A：整形済み JSON 出力コード（`export_carb_settings_json`）
```python
import json
from pathlib import Path
import carb.settings


def _truncate_depth(node: object, max_depth: int, depth: int = 0) -> object:
    if isinstance(node, dict):
        if depth >= max_depth:
            return f"<dict ({len(node)} keys)>"
        return {
            key: _truncate_depth(val, max_depth, depth + 1)
            for key, val in node.items()
        }
    return node


def export_carb_settings_json(
    output_path: str | Path = Path.home() / "carb_settings_dump.json",
    root: str = "/",
    max_depth: int | None = None,
) -> Path:
    """carb.settings の指定パス以下を整形済み JSON ファイルへ書き出す。"""
    settings = carb.settings.get_settings()
    normalized_root = root.strip("/")
    item = settings.get_settings_dictionary(f"/{normalized_root}" if normalized_root else "")
    if item is None:
        raise KeyError(f"Setting path not found: {root}")

    data = item.get_dict()
    if max_depth is not None:
        data = _truncate_depth(data, max_depth)

    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(
        json.dumps(data, indent=2, ensure_ascii=False, sort_keys=True, default=repr) + "\n",
        encoding="utf-8",
    )
    print(f"Exported JSON ({out.stat().st_size / 1024:.1f} KB) to: {out}")
    return out


export_carb_settings_json()
```

#### レシピ 1-B：スラッシュ・フラット 1 行形式出力コード（`export_carb_settings_flat`）
```python
from pathlib import Path
import carb.settings


def export_carb_settings_flat(
    output_path: str | Path = Path.home() / "carb_settings_dump.txt",
    root: str = "/",
    max_depth: int | None = None,
) -> Path:
    """carb.settings の指定パス以下を Key=Value の 1 行形式で書き出す。"""
    settings = carb.settings.get_settings()
    normalized_root = root.strip("/")
    item = settings.get_settings_dictionary(f"/{normalized_root}" if normalized_root else "")
    if item is None:
        raise KeyError(f"Setting path not found: {root}")

    lines: list[str] = []

    def _walk(node: object, path: str, depth: int) -> None:
        if isinstance(node, dict):
            if max_depth is not None and depth >= max_depth:
                lines.append(f"{path or '/'}=<dict ({len(node)} keys)>")
                return
            if not node:
                lines.append(f"{path or '/'}={{}}")
                return
            for key in sorted(node.keys()):
                _walk(node[key], f"{path}/{key}", depth + 1)
        else:
            lines.append(f"{path or '/'}={node!r}")

    prefix = f"/{normalized_root}" if normalized_root else ""
    _walk(item.get_dict(), prefix, 0)

    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Exported {len(lines)} lines ({out.stat().st_size / 1024:.1f} KB) to: {out}")
    return out


export_carb_settings_flat()
```

---

### ハウツー 2：クラッシュレポート・プライバシー・テレメトリ・外部チェックを完全遮断する（V-14 確定＋見落とし対策版）
- **V-14 実機検証の結果**：
  - 基本の 19 引数すべてが起動後も書き戻されずに維持され、Sentry 初期化・`omni.telemetry.transmitter` 起動・OpenTelemetry 送信は 0 件に抑止された。
  - **しかし見落としが発覚**：`/exts/omni.kit.widget.cache_indicator/check_updates=true` が残っていると `https://api.ngc.nvidia.com/v2` へ実際にバージョン確認通信が飛ぶ。完全遮断したい場合は以下の **追加設定＋環境変数** も併せて指定する。

#### 推奨起動引数（基本 19 引数＋V-14 見落とし対策 5 引数）
```text
--/crashreporter/enabled=false
--/crashreporter/gatherUserStory=false
--/crashreporter/skipOldDumpUpload=true
--/crashreporter/url=""
--/app/uploadDumpsOnStartup=false
--/privacy/usage=false
--/privacy/performance=false
--/privacy/personalization=false
--/telemetry/enableAnonymousData=false
--/telemetry/enableAnonymousAppName=false
--/telemetry/enableSentry=false
--/telemetry/enableNVDF=false
--/telemetry/useOpenEndpoint=false
--/structuredLog/enable=false
--/structuredLog/fileExportEnabled=false
--/structuredLog/emitCloudHeartbeat=false
--/structuredLog/otelEnabled=false
--/exts/omni.kit.actions.core/extensionUsageTelemetry/enabled=false
--/exts/omni.ui/extensionUsageTelemetry/enabled=false
--/exts/omni.kit.widget.cache_indicator/check_updates=false
--/observability/disabled=true
--/app/extensions/registryEnabled=false
--/exts/omni.kit.window.extensions/sync_registry=false
```
※ 任意拡張（`isaacsim.replicator.agent` / `omni.metropolis.utils`）を有効化している場合は、それぞれ `telemetry_enabled=false` も追加する。
※ 外部への送信を止めつつ **ローカルのクラッシュダンプだけを自分の調査用に残したい** 場合は、`--/crashreporter/enabled=false` を外し、`url=""`・`gatherUserStory=false`・`skipOldDumpUpload=true` のみを残す。

#### 併用するとさらに確実な環境変数（V-14 ヘッダ確認済み）
- `OTEL_SDK_DISABLED=true`（`OTelSettings.h:129-132`：OpenTelemetry SDK 全体の無効化）
- `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1`（`Telemetry.h:146`）
- `CARB_DISABLE_ABORT_HANDLER=1`（`CrashReporterUtils.h:83-97`：クラッシュハンドラ無効化が必要な場合のみ）

---

### ハウツー 3：ユーザー環境を一切汚さずテスト・CI 自動実行する（V-13 実測済み）
- **背景**：`apps/isaacsim.exp.full.kit:162` は `file.ignoreUnsavedStage = false` のため、未保存の編集がある状態で通常の `app.post_quit(0)` を呼ぶと終了確認でハングする。また `omni.kit.test` のランナー自体は `--/app/settings/persistent=false` や `loadUserConfig=false` を自動付与してくれない。
- **V-13 実機で動作確認済みの 9 フラグ構成**（未保存キューブ生成＋`/persistent` 書込後に `post_quit(0)` で **18.16 秒** で正常終了、`user.config.json` は 1 バイトも変化なし）：

```text
kit.exe apps/isaacsim.exp.full.kit ^
  --/app/settings/persistent=false ^
  --/app/settings/loadUserConfig=false ^
  --/app/file/ignoreUnsavedOnExit=true ^
  --/app/file/ignoreUnsavedStage=true ^
  --/app/content/emptyStageOnStart=true ^
  --/app/window/enabled=false ^
  --/crashreporter/enabled=false ^
  --/telemetry/enableAnonymousData=false ^
  --no-window ^
  --exec your_test_script.py
```

---

### ハウツー 4：`user.toml` で個人環境用の恒久上書きを管理する（V-04 罠回避版）
- `.kit` ファイルを直接編集するとアップグレード時に消えたり差分管理が煩雑になる。非 `/persistent` キー（`/physics/*` や `/crashreporter/*` 等）も含めて個人環境で恒久上書きしたい場合は `${app_documents}/user.toml` を使う。
- **配置先確認コマンド**（OneDrive 連携時は `Documents` ではなく `OneDrive\ドキュメント` になるため必ず確認）：
  ```python
  import carb.settings
  print(carb.settings.get_settings().get("/app/tokens/app_documents"))
  ```
- **記述例（BOM なし UTF-8 で保存、`[settings.*]` ラッパーは付けない）**：
  ```toml
  [crashreporter]
  enabled = false
  gatherUserStory = false
  skipOldDumpUpload = true
  url = ""

  [privacy]
  usage = false
  performance = false
  personalization = false

  [app.runLoops.main]
  rateLimitUsePrecisionSleep = true
  ```
- **注意（V-04 確定）**：`user.toml` は `user.config.json` より **後** に読み込まれるため、`user.toml` に書いた `/persistent/...` キーは GUI の Preferences で変更しても次回起動時に `user.toml` の値で再上書きされる。GUI から柔軟に変えたい `/persistent` 項目は `user.toml` へ書かないこと。
