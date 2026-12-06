"""VOICEVOX 四国めたん（ノーマル）で「4 設定で学ぶ Tracy ゾーン名・関数辞典」全 8 シーンの音声を生成する.

technical-video-ergonomics スキルに従い、生成前に全 8 シーンの kana（読み）を出力して誤読を検査する。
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
        "id": "01_global_map",
        "title": "全体地図：Tracy に並ぶ関数名は 4 つの役割に分かれる",
        "subtitle": "Tracy の 1 フレームに並ぶ関数名は、進行とスクリプト、物理と姿勢転送、描画準備、GPU 実行と完了待ちの 4 区画に整理できます。",
        "speech_text": "トレイシーの、いちフレームに並ぶ関数名は、進行とスクリプト、物理と姿勢転送、描画準備、ジーピーユー実行とかんりょうまちの、よっつのくかくに整理できます。",
        "speed_scale": 1.10,
    },
    {
        "id": "02_startup_vs_steady",
        "title": "注意点：前半の起動・シェーダ構築関数と定常フレームを分ける",
        "subtitle": "前半の UniversalManagerImpl は拡張の読み込み、CreatePipeline と buildShader は初回シェーダ構築なので、後半の定常ループと分けて見ます。",
        "speech_text": "ぜんはんの、ユニバーサルマネージャインプルは、かくちょうの読み込み、クリエイトパイプラインと、ビルドシェーダは、しょかいシェーダこうちくなので、こうはんのていじょうループと分けて見ます。",
        "speed_scale": 1.10,
    },
    {
        "id": "03_cfg1_dispatcher_script",
        "title": "設定① Play ON＋Real-Time：フレーム進行とスクリプトの関数",
        "subtitle": "App Update が 1 フレーム全体の親枠で、その中の internalDispatch2 と Notify observers が物理・Python・OmniGraph を順番に呼び出します。",
        "speech_text": "アップアップデートが、いちフレームぜんたいのおやわくで、そのなかの、インターナルディスパッチツーと、ノーティファイオブザーバーズが、物理、パイソン、オムニグラフを順番に呼び出します。",
        "speed_scale": 1.10,
    },
    {
        "id": "04_cfg1_physx_and_fsd",
        "title": "設定① Play ON＋Real-Time：物理ソルバと Fabric 橋渡しの関数",
        "subtitle": "PhysXUpdate の中では PhysX simulate が衝突と関節を計算し、updateRenderTransforms と FSD が計算後の姿勢をレンダラへ引き渡します。",
        "speech_text": "フィジックスアップデートのなかでは、フィジックスシミュレートが、しょうとつとかんせつを計算し、アップデート、レンダートランスフォームズと、エフエスディーが、計算後の姿勢をレンダラへ引き渡します。",
        "speed_scale": 1.10,
    },
    {
        "id": "05_cfg1_render_and_gpu",
        "title": "設定① Play ON＋Real-Time：描画コマンド投入と GPU 完了待ち",
        "subtitle": "UsdContext::Impl::render が描画全体を統括し、RenderGraph::execute が Vulkan 命令を記録、waitUntilDone が前フレームの GPU 完了を待ちます。",
        "speech_text": "ユーエスディーコンテキスト、インプル、レンダーが、びょうがぜんたいをとうかつし、レンダーグラフ、エグゼキュートが、ヴァルカンめいれいを記録、ウェイトアンティルダンが、まえフレームのジーピーユーかんりょうを待ちます。",
        "speed_scale": 1.10,
    },
    {
        "id": "06_cfg2_play_off",
        "title": "設定② Play OFF：物理関数が消え、描画関数だけが残る",
        "subtitle": "Play OFF にすると PhysXUpdate と姿勢書き戻しが丸ごと消えて ErrorEventStreamPump だけになり、UsdContext::Impl::render と GPU 行は動き続けます。",
        "speech_text": "プレイオフにすると、フィジックスアップデートとしせい書き戻しがまるごと消えて、エラーイベントストリームポンプだけになり、ユーエスディーコンテキスト、インプル、レンダーと、ジーピーユーぎょうは動き続けます。",
        "speed_scale": 1.10,
    },
    {
        "id": "07_cfg3_pathtracing",
        "title": "設定③ PathTracing＋カメラ取得：waitUntilDone 膨張と読み戻し出現",
        "subtitle": "PathTracing とカメラ取得を入れると GPU 行の描画負荷が増え、CPU の waitUntilDone が 2.2 倍に伸びて get_annotator_data も現れます。",
        "speech_text": "パストレーシングとカメラしゅとくを入れると、ジーピーユーぎょうの描画負荷が増え、シーピーユーのウェイトアンティルダンが、にてんにばいに伸びて、ゲット、アノテータ、データもあらわれます。",
        "speed_scale": 1.10,
    },
    {
        "id": "08_cfg4_headless_and_chart",
        "title": "設定④ Headless 描画 OFF：App Update ごと省略した純粋物理ループ",
        "subtitle": "world.step(render=False) では App Update も描画も GPU 行も走らず、PhysXUpdateNonRender と PhysX simulate だけが約 0.25 ミリ秒で高速に回ります。",
        "speech_text": "ワールドドットステップ、レンダーフォルスでは、アップアップデートも描画もジーピーユーぎょうも走らず、フィジックスアップデート、ノンレンダーと、フィジックスシミュレートだけが、やく、れいてん、にいごミリびょうで高速にまわります。",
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
