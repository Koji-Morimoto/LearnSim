"""VOICEVOX 四国めたん（ノーマル）で「Nsight Systems 実践ガイド（GPU PhysX + Warp + NVTX）」全 6 シーンの音声を生成する.

technical-video-ergonomics スキルに従い、生成前に全 6 シーンの kana（読み）を出力して誤読を検査する。
"""

from __future__ import annotations

import json
import os
import urllib.parse
import urllib.request
import wave
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
AUDIO_DIR = BASE_DIR / "audio"
MANIFEST_PATH = AUDIO_DIR / "manifest.json"
VOICEVOX_URL = os.environ.get("VOICEVOX_URL", "http://127.0.0.1:50021")
DEFAULT_SPEAKER_ID = 2  # 四国めたん（ノーマル）

_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

SEGMENTS = [
    {
        "id": "01_why_nsight_and_cli",
        "title": "準備：Tracy で見えない CUDA を Nsight Systems で切り取って録る",
        "subtitle": "PhysX GPU や Warp の CUDA カーネルを見るには、nsys profile に cuda と nvtx を指定し、cudaProfilerStart で定常フレームだけを切り取ります。",
        "speech_text": "フィジックスジーピーユーや、ワープのクーダカーネルを見るには、エヌシスプロファイルに、クーダとエヌブイティーエックスを指定し、クーダプロファイラスタートで、ていじょうフレームだけを切り取ります。",
        "speed_scale": 1.10,
    },
    {
        "id": "02_open_nsys_overview",
        "title": "全体画面：nsys-ui で見るべき 3 つの行（CUDA HW・NVTX・CUDA API）",
        "subtitle": "nsys-ui でレポートを開いたら、上段の CUDA HW 行で GPU 実稼働を、下段スレッドの NVTX 行で Kit の処理区間を、CUDA API 行で起動元を確認します。",
        "speech_text": "エヌシスユーアイでレポートを開いたら、じょうだんのクーダハードウェアぎょうで、ジーピーユーのじっさいのうごきを、げだんスレッドの、エヌブイティーエックスぎょうでキットのしょりくかんを、クーダエーピーアイぎょうできどうもとを確認します。",
        "speed_scale": 1.10,
    },
    {
        "id": "03_zoom_single_frame",
        "title": "拡大操作：範囲ドラッグまたは Ctrl＋ホイールで 1〜2 フレームへ拡大",
        "subtitle": "タイムライン上をドラッグ選択して Zoom into selection を選ぶか、Ctrl キーを押しながらマウスホイールを回すと、1 フレームの内部へ拡大できます。",
        "speech_text": "タイムラインじょうをドラッグせんたくして、ズームイントゥセレクションを選ぶか、コントロールキーを押しながらマウスホイールをまわすと、いちフレームのないぶへかくだいできます。",
        "speed_scale": 1.10,
    },
    {
        "id": "04_inspect_physx_warp_kernels",
        "title": "CUDA Kernels 行：PhysX GPU ソルバと Warp カーネルの実稼働を確認",
        "subtitle": "拡大すると、Tracy では見えなかった solveBlockUnified や UR10e の関節拘束ソルバ、自作 Warp カーネルが GPU 上で連続稼働している様子が見えます。",
        "speech_text": "かくだいすると、トレイシーでは見えなかった、ソルブブロックユニファイドや、ユーアールじゅうイーのかんせつこうそくソルバ、じさくワープカーネルが、ジーピーユーじょうでれんぞくして動いているようすが見えます。",
        "speed_scale": 1.10,
    },
    {
        "id": "05_spot_memcpy_sync_stall",
        "title": "ボトルネック発見：Memory 行の読み戻し（DtoH）と同期待ちの隙間",
        "subtitle": "GPU 配列を numpy などで CPU へ読み戻すと、Memory 行に Device to Host 転送が現れ、CUDA API 行の同期待ちの間だけ GPU に空き時間が生まれます。",
        "speech_text": "ジーピーユーはいれつを、ナムパイなどでシーピーユーへ読み戻すと、メモリぎょうに、デバイス、トゥ、ホストてんそうがあらわれ、クーダエーピーアイぎょうのどうきまちのあいだだけ、ジーピーユーにあきじかんがうまれます。",
        "speed_scale": 1.10,
    },
    {
        "id": "06_bottom_stats_view",
        "title": "集計テーブル：下部パネルの CUDA GPU Kernel Summary で上位を特定",
        "subtitle": "下部パネルを Stats System View の CUDA GPU Kernel Summary に切り替えると、GPU 時間を占める上位カーネルの割合と平均時間を一覧で特定できます。",
        "speech_text": "かぶパネルを、スタッツシステムビューの、クーダジーピーユー、カーネルサマリーに切り替えると、ジーピーユーじかんをしめる、じょういカーネルのわりあいと、へいきんじかんをいちらんでとくていできます。",
        "speed_scale": 1.10,
    },
]


def _post_json(url: str, payload: dict | None = None) -> bytes:
    data = json.dumps(payload).encode("utf-8") if payload is not None else b""
    req = urllib.request.Request(url, data=data, method="POST")
    if payload is not None:
        req.add_header("Content-Type", "application/json")
    with _NO_PROXY_OPENER.open(req, timeout=30) as resp:
        return resp.read()


def main() -> int:
    AUDIO_DIR.mkdir(parents=True, exist_ok=True)
    manifest: list[dict] = []

    for seg in SEGMENTS:
        q_text = urllib.parse.quote(seg["speech_text"])
        query_url = f"{VOICEVOX_URL}/audio_query?text={q_text}&speaker={DEFAULT_SPEAKER_ID}"
        query = json.loads(_post_json(query_url).decode("utf-8"))
        query["speedScale"] = seg["speed_scale"]
        query["postPhonemeLength"] = 0.25

        kana = query.get("kana", "")
        print(f"[{seg['id']}] kana: {kana}")

        synth_url = f"{VOICEVOX_URL}/synthesis?speaker={DEFAULT_SPEAKER_ID}"
        wav_bytes = _post_json(synth_url, query)
        wav_path = AUDIO_DIR / f"{seg['id']}.wav"
        wav_path.write_bytes(wav_bytes)

        with wave.open(str(wav_path), "rb") as wf:
            dur = wf.getnframes() / float(wf.getframerate())

        print(f"  -> saved {wav_path.name} ({dur:.2f}s)")
        manifest.append(
            {
                **seg,
                "wav_path": str(wav_path),
                "duration_sec": round(dur, 3),
                "kana": kana,
            }
        )

    MANIFEST_PATH.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    total_dur = sum(x["duration_sec"] for x in manifest)
    print(f"\n生成完了: {len(manifest)} セグメント / 音声合計 {total_dur:.2f}s -> {MANIFEST_PATH}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
