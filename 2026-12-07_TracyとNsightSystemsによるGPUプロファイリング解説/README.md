# Isaac Sim 6.2.0 GPU・CPU プロファイリング実践解説（Tracy ＆ NVIDIA Nsight Systems）

Isaac Sim 6.2.0 において「CPU メインループ」「RTX 描画（Vulkan）」「PhysX GPU・Warp の CUDA カーネル・メモリ転送」を計測・切り分けるための解説動画 3 本、起動・自動計測バッチ、実測トレースデータ、および動画合成スクリプト一式です。

---

## 1. 解説動画一覧（1920×1080 / 30 fps / VOICEVOX ナレーション・字幕付き）

- **動画①（Tracy の画面操作ウォークスルー）**：[media/tracy_gpu_walkthrough_explained.mp4](media/tracy_gpu_walkthrough_explained.mp4)（69.1 秒）
  - `Global settings` の色分け設定（`Source dynamic`）、定常フレームへの拡大、`CPU` と `GPU` 行の比較、`Find zone` 検索、`Statistics` 集計の見方を実演します。
- **動画②（定番 4 設定の Tracy ゾーン名・関数役割辞典）**：[media/tracy_zone_dictionary_4configs.mp4](media/tracy_zone_dictionary_4configs.mp4)（104.5 秒）
  - ① `Play ON + Real-Time`、② `Play OFF`、③ `Play ON + PathTracing + カメラ読み戻し`、④ `Headless world.step(render=False)` の 4 条件で、各ゾーンが実際に何を実行しているかを C++ / Python 実装と照合して解説します。
- **動画③（NVIDIA Nsight Systems 実践ガイド）**：[media/nsight_systems_walkthrough_explained.mp4](media/nsight_systems_walkthrough_explained.mp4)（76.7 秒）
  - Tracy の `GPU` 行には表示されない PhysX GPU ソルバ・Warp CUDA カーネル・GPU↔CPU メモリ転送を `nsys.exe` で定常切り取りし、`nsys-ui.exe` で読み解く手順を実演します。

---

## 2. Tracy と Nsight Systems の役割分担

Isaac Sim の `carb::profiler::IProfiler::createGpuContext` は Vulkan または Direct3D 12 の描画コンテキストしか登録できないため、`PhysXGpu_64.dll` や `warp.dll` が発行する CUDA カーネルは Tracy の `GPU` 行には現れません。調べたい対象に応じて次のとおり使い分けます。

| 調べたい対象 | 使うツール | 起動・計測ファイル |
| :--- | :--- | :--- |
| CPU 側の処理落ち・USD/Fabric 更新・RTX 描画パスの内訳 | Tracy (`Tracy.exe` / `capture.exe`) | `launchers/isaac-sim-tracy.bat` または `../tools/myext/run_with_tracy.py` |
| PhysX GPU ソルバ・Warp カーネル・GPU↔CPU メモリ読み戻し | NVIDIA Nsight Systems (`nsys.exe` / `nsys-ui.exe`) | `launchers/nsight_capture_and_open.bat` |

---

## 3. 録画から Nsight Systems 閲覧までの最短手順

Tracy は起動済みの Isaac Sim にあとから `Connect` できますが、Nsight Systems は「① `nsys.exe` 経由で起動 → ② `.nsys-rep` に保存 → ③ `nsys-ui.exe` で開く」の 3 段階を踏む必要があります。`launchers/nsight_capture_and_open.bat`（Isaac Sim ルート直下に配置して使用）を使うと ①〜③ が自動でつながります。

1. **録画済みファイルを今すぐ開いて試す場合**：`nsys-ui.exe` を起動し、`File` → `Open` から [traces/isaac_physx_warp_gpu.nsys-rep](traces/isaac_physx_warp_gpu.nsys-rep) を開きます。
2. **Isaac Sim GUI を操作して測る場合**：`nsight_capture_and_open.bat` を引数なしで実行し、画面が開いたら 45 秒以内に `Play` を押します。起動から 50 秒（45 秒待機＋5 秒録画）が過ぎたあとにウィンドウを閉じると、自動で `nsys-ui.exe` が立ち上がってタイムラインが開きます。
3. **Python スクリプトを測る場合**：`nsight_capture_and_open.bat your_script.py` を実行すると、スクリプト終了後に自動で `nsys-ui.exe` が開きます。

---

## 4. 実測から分かった CUDA カーネル内訳と WDDM 往復待ちの仕組み

![Nsight Systems 実測 CUDA カーネル累計実行時間](media/nsight_cuda_kernel_summary.svg)

![定常 1 フレームの CPU 待ち時間と GPU 実稼働の対応図](media/nsight_frame20_stall_anatomy.svg)

剛体 48 個＋ロボット 1 台の小規模シーンを `backend="numpy"` で動かすと、メモリ転送そのものの通信時間は極小であるにもかかわらず、①大まかな衝突判定・②詳細接触判定・③拘束ソルバ完了後の `syncDmaBack()` の計 3 回の CPU↔GPU 同期と、Windows WDDM ドライバによる小規模 CUDA 命令の送信バッチ遅延が重なり、CPU メインスレッドの `Thread waiting...` と `CUDA HW` 行の空白が同時に発生します。少数の剛体のみを扱う場合は CPU PhysX を使い、数百〜数千環境を並列化する場合は `backend="torch"`（Direct GPU API）と Fabric を組み合わせて毎フレームのホスト書き戻しを止めることで GPU を隙間なく稼働させられます。

---

## 5. ディレクトリ構成

| パス | 内容 |
| :--- | :--- |
| `media/` | 解説動画 MP4（3 本）および実測内訳 SVG 図表（2 枚） |
| `launchers/` | Isaac Sim ルート配置用のプロファイラ起動バッチ（`isaac-sim-tracy.bat`, `isaac-sim-nsight.bat`, `nsight_capture_and_open.bat`） |
| `traces/` | 定番 4 設定の `.tracy` / タブ区切り `.csv` / `_self.csv`、および GPU PhysX + Warp 実測 `.nsys-rep` |
| `tracy_walkthrough/` | 動画①（Tracy 操作ウォークスルー）の自動操作録画・音声生成・合成スクリプト |
| `tracy_zones_4configs/` | 動画②（4 設定ゾーン辞典）の 4 設定ランナー・一括計測・画面取得・合成スクリプト |
| `nsight_walkthrough/` | 動画③（Nsight Systems 実践ガイド）の GPU シーン・自動操作録画・音声生成・合成スクリプト |
