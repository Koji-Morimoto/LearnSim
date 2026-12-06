"""録画済み Tracy 生クリップ（7 セグメント）と VOICEVOX 音声・字幕・引き出し線コールアウトを合成し、
1920x1080 / 30fps の解説 MP4 を生成・自動検証するスクリプト.

technical-video-ergonomics スキルの規約に従い、以下を自動で強制・検証する:
  1. 不要装飾（話者名バッジ・波形アニメ等）を排除し、上部ヘッダと下部字幕帯へ情報を整理する
  2. 意味的カラーパレットを 3 色に厳格固定する（青=操作UI / 緑=RTX GPU実行 / 橙=CPU完了待ち・検索強調）
  3. 全コールアウトの表示時間が 3.0 秒未満にならないことを合成前に自動検証する
  4. 生成後に ffprobe / volumedetect および全 7 シーンの代表キーフレーム抽出を実行する
"""

from __future__ import annotations

import json
import os
import subprocess
import wave
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

BASE_DIR = Path(__file__).resolve().parent
MANIFEST_PATH = BASE_DIR / "audio" / "manifest.json"
RAW_DIR = BASE_DIR / "raw"
KEYFRAME_DIR = BASE_DIR / "verify_keyframes"
OUT_MP4 = BASE_DIR / "tracy_gpu_walkthrough_explained.mp4"
STITCHED_WAV = BASE_DIR / "audio" / "_stitched_narration.wav"

FFMPEG_EXE = os.environ.get("FFMPEG_EXE", r"C:\Users\TaskM\.pixi\bin\ffmpeg.exe")
FFPROBE_EXE = os.environ.get("FFPROBE_EXE", r"C:\Users\TaskM\.pixi\bin\ffprobe.exe")

# 録画時の生フレーム解像度と 1920x1080 キャンバス上の 1:1 配置オフセット
RAW_W, RAW_H = 1584, 892
CANVAS_W, CANVAS_H = 1920, 1080
VP_X, VP_Y = (CANVAS_W - RAW_W) // 2, 48  # (168, 48) -> 下端 940px、残 140px を字幕専用帯にする
FPS = 30
SEG_PAD_SEC = 0.65

# 厳格固定の 3 色意味的カラーパレット（全シーン・凡例・引き出し線で 1 対 1 統一）
SEMANTIC_COLORS: dict[str, tuple[int, int, int]] = {
    "ui": (56, 189, 248),     # 青 (#38bdf8): 操作・設定 UI
    "gpu": (52, 211, 153),    # 緑 (#34d399): RTX GPU 実行（Vulkan）
    "wait": (251, 191, 36),   # 橙 (#fbbf24): CPU 完了待ち・検索強調
}

BG_DARK = (11, 17, 32)
BAR_DARK = (7, 11, 20)
BORDER_COL = (30, 41, 59)
TEXT_MAIN = (248, 250, 252)
TEXT_MUTED = (148, 163, 184)


def _load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    candidates = (
        [r"C:\Windows\Fonts\meiryob.ttc", r"C:\Windows\Fonts\YuGothB.ttc", r"C:\Windows\Fonts\msgothic.ttc"]
        if bold
        else [r"C:\Windows\Fonts\meiryo.ttc", r"C:\Windows\Fonts\YuGothM.ttc", r"C:\Windows\Fonts\msgothic.ttc"]
    )
    for path in candidates:
        if os.path.isfile(path):
            return ImageFont.truetype(path, size=size)
    return ImageFont.load_default()


FONT_HEADER = _load_font(20, bold=True)
FONT_LEGEND = _load_font(16, bold=True)
FONT_SUBTITLE = _load_font(28, bold=True)
FONT_CALLOUT = _load_font(20, bold=True)


def win_to_canvas(rx: int, ry: int) -> tuple[int, int]:
    """Tracy ウィンドウ相対座標 (rx, ry) を 1920x1080 キャンバス座標へ 1:1 変換する."""
    # 生録画は (WIN_X + 8, WIN_Y + 1) から切り出しているため、そのオフセットを差し引く
    return VP_X + (rx - 8), VP_Y + (ry - 1)


@dataclass(frozen=True)
class CalloutSpec:
    t_start: float
    t_end: float
    color_key: str               # SEMANTIC_COLORS のキー（"ui" / "gpu" / "wait"）
    target_win: tuple[int, int]  # Tracy ウィンドウ相対座標 (rx, ry)
    box_canvas: tuple[int, int]  # 吹き出し左上座標（1920x1080 キャンバス上）
    lines: tuple[str, ...]       # 吹き出し内テキスト（1〜2 行）


# 全 7 セグメントの引き出し線コールアウト定義（すべて 3.5 秒以上表示）
SEGMENT_CALLOUTS: dict[str, list[CalloutSpec]] = {
    "01_before_same_color": [
        CalloutSpec(
            t_start=0.5,
            t_end=8.3,
            color_key="wait",
            target_win=(460, 345),
            box_canvas=(1160, 620),
            lines=("既定（Thread dynamic）では", "Main thread の全ゾーンが同じ紫系"),
        ),
    ],
    "02_open_global_settings": [
        CalloutSpec(
            t_start=1.6,
            t_end=9.8,
            color_key="ui",
            target_win=(225, 342),
            box_canvas=(860, 620),
            lines=("Options → Zone colors：", "Source location dynamic を選択"),
        ),
    ],
    "03_after_colored_overview": [
        CalloutSpec(
            t_start=0.5,
            t_end=8.2,
            color_key="ui",
            target_win=(450, 315),
            box_canvas=(220, 640),
            lines=("関数・ソース位置ごとに自動で色分け",),
        ),
        CalloutSpec(
            t_start=2.8,
            t_end=8.2,
            color_key="gpu",
            target_win=(1340, 225),
            box_canvas=(1140, 640),
            lines=("上段の GPU 行（RTX Vulkan）：", "後半 10.5〜14.3 秒に 284 ゾーン"),
        ),
    ],
    "04_zoom_steady_state": [
        CalloutSpec(
            t_start=3.9,
            t_end=8.4,
            color_key="gpu",
            target_win=(920, 225),
            box_canvas=(1080, 660),
            lines=("拡大した GPU 行（PathTracing / DLSS）：", "1 フレーム単位で描画パスが見える"),
        ),
    ],
    "05_compare_gpu_and_cpu": [
        CalloutSpec(
            t_start=0.8,
            t_end=4.6,
            color_key="ui",
            target_win=(195, 215),
            box_canvas=(820, 640),
            lines=("Options → Draw GPU zones：", "チェック ON で GPU 行を表示"),
        ),
        CalloutSpec(
            t_start=5.5,
            t_end=12.3,
            color_key="gpu",
            target_win=(860, 225),
            box_canvas=(230, 670),
            lines=("上段：GPU が RTX 描画を実行中",),
        ),
        CalloutSpec(
            t_start=5.5,
            t_end=12.3,
            color_key="wait",
            target_win=(860, 496),
            box_canvas=(1020, 670),
            lines=("下段：CPU は waitUntilDone で", "GPU の完了を待機（＝ GPU が稼働中）"),
        ),
    ],
    "06_find_zone": [
        CalloutSpec(
            t_start=2.5,
            t_end=8.6,
            color_key="wait",
            target_win=(790, 496),
            box_canvas=(960, 680),
            lines=("Find zone で waitUntilDone を強調表示", "（610 回 / 合計 1.57 s / 平均 2.57 ms）"),
        ),
    ],
    "07_statistics_summary": [
        CalloutSpec(
            t_start=0.5,
            t_end=4.3,
            color_key="ui",
            target_win=(260, 128),
            box_canvas=(1160, 825),
            lines=("Statistics 上部の GPU 切替で", "GPU ゾーン単体のランキングを表示"),
        ),
        CalloutSpec(
            t_start=5.1,
            t_end=11.0,
            color_key="gpu",
            target_win=(420, 215),
            box_canvas=(1040, 825),
            lines=("GPU ゾーン上位（全 68 種類）：", "RTX Render Tile 3.81 s / DLSS 2.10 s"),
        ),
    ],
}

# 各シーンで目視検品用に切り出す代表時刻（セグメント内の秒数）
KEYFRAME_TIMES: dict[str, float] = {
    "01_before_same_color": 4.0,
    "02_open_global_settings": 5.5,
    "03_after_colored_overview": 5.5,
    "04_zoom_steady_state": 6.5,
    "05_compare_gpu_and_cpu": 9.0,
    "06_find_zone": 6.0,
    "07_statistics_summary": 8.0,
}


def audit_callouts() -> None:
    """全コールアウトの継続時間と意味的カラーを合成前に機械検証する."""
    for seg_id, callouts in SEGMENT_CALLOUTS.items():
        for idx, c in enumerate(callouts):
            dur = c.t_end - c.t_start
            if c.color_key not in SEMANTIC_COLORS:
                raise ValueError(f"[{seg_id}#{idx}] 未定義の color_key: {c.color_key}")
            if dur < 3.0:
                raise ValueError(f"[{seg_id}#{idx}] コールアウト表示時間が 3.0 秒未満です: {dur:.2f}s")
            if dur < 3.5:
                print(f"[WARN] [{seg_id}#{idx}] コールアウト表示時間が 3.5 秒未満: {dur:.2f}s")
    print("[AUDIT] 全コールアウトの継続時間（>= 3.0s）と意味的カラー 3 色統一を確認しました。")


def stitch_audio(manifest: list[dict]) -> list[tuple[dict, int]]:
    """各セグメントの WAV を SEG_PAD_SEC の無音を挟んで 1 本の WAV へ結合し、各セグメントのフレーム数を返す."""
    sample_rate = None
    sampwidth = None
    nchannels = None
    pcm_chunks: list[bytes] = []
    seg_frames: list[tuple[dict, int]] = []

    for seg in manifest:
        with wave.open(seg["wav_path"], "rb") as wf:
            if sample_rate is None:
                sample_rate = wf.getframerate()
                sampwidth = wf.getsampwidth()
                nchannels = wf.getnchannels()
            raw_pcm = wf.readframes(wf.getnframes())
            audio_dur = wf.getnframes() / float(sample_rate)

        total_seg_dur = audio_dur + SEG_PAD_SEC
        n_frames = int(round(total_seg_dur * FPS))
        exact_dur = n_frames / float(FPS)
        target_samples = int(round(exact_dur * sample_rate))
        actual_samples = len(raw_pcm) // (sampwidth * nchannels)
        pad_samples = max(0, target_samples - actual_samples)
        pcm_chunks.append(raw_pcm + b"\x00" * (pad_samples * sampwidth * nchannels))
        seg_frames.append((seg, n_frames))

    assert sample_rate is not None and sampwidth is not None and nchannels is not None
    with wave.open(str(STITCHED_WAV), "wb") as out_wf:
        out_wf.setnchannels(nchannels)
        out_wf.setsampwidth(sampwidth)
        out_wf.setframerate(sample_rate)
        out_wf.writeframes(b"".join(pcm_chunks))

    return seg_frames


def wrap_japanese(draw: ImageDraw.ImageDraw, text: str, font: ImageFont.FreeTypeFont, max_w: int) -> list[str]:
    """日本語字幕を指定幅以内で自然に折り返し、2 行になる場合は読点や中央付近で均等に分割して 1 文字だけの孤立行を防ぐ."""
    if draw.textlength(text, font=font) <= max_w:
        return [text]

    # 2 行で収まる場合は、読点「、」優先で左右の長さが揃う分割点を選ぶ
    best_split: int | None = None
    best_score = float("inf")
    for idx in range(1, len(text)):
        left, right = text[:idx], text[idx:]
        lw = draw.textlength(left, font=font)
        rw = draw.textlength(right, font=font)
        if lw <= max_w and rw <= max_w:
            # 句読点「、」の直後で切れる位置を強く優先し、さらに左右の幅差が小さい位置を選ぶ
            comma_bonus = -500.0 if left.endswith("、") else 0.0
            score = abs(lw - rw) + comma_bonus
            if score < best_score:
                best_score = score
                best_split = idx
    if best_split is not None:
        return [text[:best_split], text[best_split:]]

    lines: list[str] = []
    cur = ""
    for ch in text:
        cand = cur + ch
        if draw.textlength(cand, font=font) <= max_w:
            cur = cand
        else:
            lines.append(cur)
            cur = ch
    if cur:
        lines.append(cur)
    return lines


def draw_header(draw: ImageDraw.ImageDraw, seg_idx: int, total_segs: int, title: str) -> None:
    """上部ヘッダ帯にシーン番号・タイトル・3 色の静的凡例を描画する."""
    draw.rectangle([0, 0, CANVAS_W, 47], fill=BAR_DARK)
    draw.line([(0, 47), (CANVAS_W, 47)], fill=BORDER_COL, width=1)

    badge_text = f"{seg_idx}/{total_segs}"
    draw.rounded_rectangle([24, 10, 82, 38], radius=6, fill=(30, 58, 138))
    draw.text((34, 12), badge_text, font=FONT_HEADER, fill=TEXT_MAIN)
    draw.text((96, 12), title, font=FONT_HEADER, fill=TEXT_MAIN)

    # 右側に 3 色の静的意味的凡例を並べる（不要装飾は一切置かない）
    legend_items = [
        ("ui", "操作・設定 UI"),
        ("gpu", "RTX GPU 実行（Vulkan）"),
        ("wait", "CPU 完了待ち・検索強調"),
    ]
    x = CANVAS_W - 28
    for key, label in reversed(legend_items):
        tw = int(draw.textlength(label, font=FONT_LEGEND))
        x -= tw
        draw.text((x, 15), label, font=FONT_LEGEND, fill=TEXT_MUTED)
        x -= 20
        draw.rounded_rectangle([x, 17, x + 13, 30], radius=3, fill=SEMANTIC_COLORS[key])
        x -= 24


def draw_callout(draw: ImageDraw.ImageDraw, spec: CalloutSpec) -> None:
    """対象 UI 要素へのターゲットリング＋引き出し線＋角丸吹き出しカードを描画する."""
    col = SEMANTIC_COLORS[spec.color_key]
    tx, ty = win_to_canvas(*spec.target_win)
    bx, by = spec.box_canvas

    pad_x, pad_y = 16, 11
    line_h = 28
    max_tw = max(int(draw.textlength(line, font=FONT_CALLOUT)) for line in spec.lines)
    bw = max_tw + pad_x * 2
    bh = len(spec.lines) * line_h + pad_y * 2 - 4

    # 吹き出しが録画領域からはみ出さないように安全クランプする
    bx = max(VP_X + 12, min(bx, VP_X + RAW_W - bw - 12))
    by = max(VP_Y + 12, min(by, VP_Y + RAW_H - bh - 12))

    # 吹き出しの最も近い辺の中点からターゲット点へ引き出し線を引く
    anchor_x = bx + bw // 2
    anchor_y = by if ty < by else (by + bh if ty > by + bh else by + bh // 2)

    # 視認性確保のため黒縁取りの上に色付き線を描く
    draw.line([(anchor_x, anchor_y), (tx, ty)], fill=(0, 0, 0), width=6)
    draw.line([(anchor_x, anchor_y), (tx, ty)], fill=col, width=3)

    # ターゲットドットと外周リング
    draw.ellipse([tx - 11, ty - 11, tx + 11, ty + 11], outline=(0, 0, 0), width=5)
    draw.ellipse([tx - 10, ty - 10, tx + 10, ty + 10], outline=col, width=3)
    draw.ellipse([tx - 4, ty - 4, tx + 4, ty + 4], fill=col)

    # 吹き出しカード本体
    draw.rounded_rectangle([bx - 2, by - 2, bx + bw + 2, by + bh + 2], radius=10, fill=(0, 0, 0))
    draw.rounded_rectangle([bx, by, bx + bw, by + bh], radius=8, fill=(15, 23, 42), outline=col, width=3)
    for i, line in enumerate(spec.lines):
        draw.text((bx + pad_x, by + pad_y + i * line_h), line, font=FONT_CALLOUT, fill=TEXT_MAIN)


def draw_subtitle(draw: ImageDraw.ImageDraw, subtitle: str, progress: float) -> None:
    """下部の専用字幕帯（y=940..1080）に中央揃えの日本語字幕と進捗バーを描画する."""
    draw.rectangle([0, 940, CANVAS_W, CANVAS_H], fill=BAR_DARK)
    draw.line([(0, 940), (CANVAS_W, 940)], fill=BORDER_COL, width=2)

    lines = wrap_japanese(draw, subtitle, FONT_SUBTITLE, max_w=1720)
    line_h = 42
    total_h = len(lines) * line_h
    start_y = 940 + (136 - total_h) // 2
    for i, line in enumerate(lines):
        tw = int(draw.textlength(line, font=FONT_SUBTITLE))
        draw.text(((CANVAS_W - tw) // 2, start_y + i * line_h), line, font=FONT_SUBTITLE, fill=TEXT_MAIN)

    # 最下端 4px の静的プログレスバー
    draw.rectangle([0, CANVAS_H - 4, CANVAS_W, CANVAS_H], fill=(30, 41, 59))
    draw.rectangle([0, CANVAS_H - 4, int(CANVAS_W * max(0.0, min(1.0, progress))), CANVAS_H], fill=SEMANTIC_COLORS["ui"])


def iter_raw_frames(mp4_path: Path, need_frames: int):
    """raw MP4 から RGB24 フレームを順次読み出し、不足時は最終フレームを保持する."""
    cmd = [
        FFMPEG_EXE,
        "-v",
        "error",
        "-i",
        str(mp4_path),
        "-vf",
        f"fps={FPS}",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-",
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    assert proc.stdout is not None
    frame_bytes = RAW_W * RAW_H * 3
    last_frame: Image.Image | None = None
    yielded = 0
    try:
        while yielded < need_frames:
            buf = proc.stdout.read(frame_bytes)
            if len(buf) < frame_bytes:
                break
            img = Image.frombytes("RGB", (RAW_W, RAW_H), buf)
            last_frame = img
            yield img
            yielded += 1
        while yielded < need_frames and last_frame is not None:
            yield last_frame
            yielded += 1
    finally:
        proc.stdout.close()
        proc.wait()


def verify_output() -> None:
    """ffprobe と volumedetect で出力 MP4 の映像・音声ストリームを自動検証する."""
    probe = subprocess.check_output(
        [
            FFPROBE_EXE,
            "-v",
            "error",
            "-show_entries",
            "format=duration,size:stream=codec_type,codec_name,width,height,r_frame_rate,sample_rate",
            "-of",
            "json",
            str(OUT_MP4),
        ],
        text=True,
    )
    print("\n=== ffprobe ===")
    print(probe.strip())

    vol = subprocess.run(
        [FFMPEG_EXE, "-i", str(OUT_MP4), "-af", "volumedetect", "-f", "null", "-"],
        capture_output=True,
        text=True,
    )
    print("=== volumedetect ===")
    for line in vol.stderr.splitlines():
        if "mean_volume" in line or "max_volume" in line:
            print(" ", line.strip())


def main() -> int:
    audit_callouts()
    KEYFRAME_DIR.mkdir(parents=True, exist_ok=True)
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    seg_frames = stitch_audio(manifest)
    total_frames = sum(nf for _, nf in seg_frames)
    print(f"[COMPOSE] 全 {len(seg_frames)} セグメント / 合計 {total_frames} フレーム ({total_frames / FPS:.2f}s)")

    enc_cmd = [
        FFMPEG_EXE,
        "-y",
        "-f",
        "rawvideo",
        "-vcodec",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{CANVAS_W}x{CANVAS_H}",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-i",
        str(STITCHED_WAV),
        "-c:v",
        "libx264",
        "-preset",
        "medium",
        "-crf",
        "18",
        "-pix_fmt",
        "yuv420p",
        "-c:a",
        "aac",
        "-b:a",
        "192k",
        "-movflags",
        "+faststart",
        "-shortest",
        str(OUT_MP4),
    ]
    enc = subprocess.Popen(enc_cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    assert enc.stdin is not None

    global_frame = 0
    try:
        for seg_idx, (seg, n_frames) in enumerate(seg_frames, start=1):
            seg_id = seg["id"]
            raw_mp4 = RAW_DIR / f"{seg_id}.mp4"
            callouts = SEGMENT_CALLOUTS.get(seg_id, [])
            kf_frame = int(round(KEYFRAME_TIMES.get(seg_id, 3.0) * FPS))
            print(f"  [{seg_idx}/{len(seg_frames)}] {seg_id} ({n_frames} frames)")

            for f_idx, raw_img in enumerate(iter_raw_frames(raw_mp4, n_frames)):
                t_local = f_idx / float(FPS)
                canvas = Image.new("RGB", (CANVAS_W, CANVAS_H), BG_DARK)
                canvas.paste(raw_img, (VP_X, VP_Y))
                draw = ImageDraw.Draw(canvas)

                # ビューポート境界線
                draw.rectangle([VP_X - 1, VP_Y - 1, VP_X + RAW_W, VP_Y + RAW_H], outline=BORDER_COL, width=1)
                draw_header(draw, seg_idx, len(seg_frames), seg["title"])

                for c in callouts:
                    if c.t_start <= t_local <= c.t_end:
                        draw_callout(draw, c)

                draw_subtitle(draw, seg["subtitle"], progress=(global_frame + 1) / float(total_frames))

                if f_idx == kf_frame:
                    canvas.save(KEYFRAME_DIR / f"kf_{seg_id}.png")

                enc.stdin.write(canvas.tobytes())
                global_frame += 1
    finally:
        enc.stdin.close()
        stderr_out = enc.stderr.read().decode("utf-8", errors="replace") if enc.stderr else ""
        rc = enc.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg encode failed (rc={rc}): {stderr_out[-800:]}")

    print(f"\n[DONE] 最終 MP4 を生成しました: {OUT_MP4} ({OUT_MP4.stat().st_size / (1024*1024):.2f} MB)")
    verify_output()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
