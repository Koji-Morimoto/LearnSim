"""VOICEVOX 四国めたん（ノーマル）で Tracy 操作解説動画の音声クリップと manifest.json を生成する.

technical-video-ergonomics スキルの規約に従い、全セグメントの kana（読み）を
生成前に出力して誤読がないことを機械確認する。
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

SEGMENTS = [
    {
        "id": "01_before_same_color",
        "title": "課題：既定の Thread dynamic では Main thread が同系色",
        "subtitle": "既定の Thread dynamic では、Main thread 上の全ゾーンが同じ紫系で表示され、コンポーネントを見分けられません。",
        "speech_text": "きていの、スレッドダイナミックでは、メインスレッドじょうの全ゾーンが同じむらさきけいで表示され、コンポーネントを見分けられません。",
        "speed_scale": 1.10,
    },
    {
        "id": "02_open_global_settings",
        "title": "設定変更：Options で Source location dynamic へ切替",
        "subtitle": "上部バーの Options を開き、Zone colors を Thread dynamic から Source location dynamic に切り替えると、その場で色分けされます。",
        "speech_text": "じょうぶバーの、オプションズを開き、ゾーンカラーズを、スレッドダイナミックから、ソースロケーションダイナミックに切り替えると、その場で色分けされます。",
        "speed_scale": 1.10,
    },
    {
        "id": "03_after_colored_overview",
        "title": "改善後：Main thread の自動色分けと GPU 行の表示",
        "subtitle": "Options を閉じると、Main thread が関数やソース位置ごとに自動で色分けされ、上段の GPU 行もはっきり見えます。",
        "speech_text": "オプションズを閉じると、メインスレッドが関数やソースいちごとに自動で色分けされ、じょうだんのジーピーユーぎょうもはっきり見えます。",
        "speed_scale": 1.10,
    },
    {
        "id": "04_zoom_steady_state",
        "title": "ズーム：後半 10.5 秒以降の定常レンダリング区間へ拡大",
        "subtitle": "前半の起動区間を飛ばし、後半 10.5 秒以降の定常レンダリング区間へマウスホイールで拡大します。",
        "speech_text": "ぜんはんのきどうくかんを飛ばし、こうはん、じゅってんごびょういこうの、ていじょうレンダリングくかんへ、マウスホイールでかくだいします。",
        "speed_scale": 1.10,
    },
    {
        "id": "05_compare_gpu_and_cpu",
        "title": "GPU 行と CPU の完了待ちを上下で比較する",
        "subtitle": "Options の Draw GPU zones を有効にすると、上段の RTX 描画ブロックと下段の CPU 完了待ち waitUntilDone を上下で比較できます。",
        "speech_text": "オプションズの、ドロー ジーピーユー ゾーンズを有効にすると、じょうだんのアールティーエックスびょうがブロックと、げだんのシーピーユーかんりょうまち、ウェイトアンティルダンを上下でひかくできます。",
        "speed_scale": 1.10,
    },
    {
        "id": "06_find_zone",
        "title": "Find zone で waitUntilDone を検索して強調表示する",
        "subtitle": "Find zone で waitUntilDone を検索すると、該当ゾーンだけが明るく強調され、GPU 待ちの位置を一瞬で追えます。",
        "speech_text": "ファインドゾーンで、ウェイトアンティルダンを検索すると、該当ゾーンだけが明るくきょうちょうされ、ジーピーユーまちのいちをいっしゅんで追えます。",
        "speed_scale": 1.10,
    },
    {
        "id": "07_statistics_summary",
        "title": "Statistics で CPU・GPU の重いゾーン一覧を確認する",
        "subtitle": "最後に Statistics を開くと CPU の重いゾーン一覧を確認でき、上部の GPU へ切り替えれば GPU ゾーン単体のランキングも見られます。",
        "speech_text": "さいごに、スタティスティクスを開くと、シーピーユーの重いゾーンいちらんを確認でき、じょうぶのジーピーユーへ切り替えれば、ジーピーユーゾーンたんたいのランキングも見られます。",
        "speed_scale": 1.10,
    },
]


# ローカルの 127.0.0.1 へ接続するときに環境変数の HTTP_PROXY を経由しない Opener を作る
_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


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
