"""「Isaac Sim × Nsight Systems 実践ガイド（GPU PhysX + Warp + NVTX）」1920x1080 / 30fps 動画合成スクリプト.

technical-video-ergonomics / data-visualization-ergonomics / learning-cognition-design に従い:
  1. シーン 1 で録画コマンドの定石（--trace=cuda,nvtx と cudaProfilerStart による定常切り取り＋権限ルール）を図解する
  2. 3 色の意味的カラー（青=CUDAカーネル実稼働 / 紫=NVTX区間・操作UI / 橙=メモリ転送・同期待ち・空き時間）を 1:1 固定する
  3. シーン 2〜6 で実録画した nsys-ui.exe の映像に引き出し線コールアウトと実測ランキング横棒グラフを重ねる
  4. 合成前に全コールアウトの表示時間 >= 3.0s を検証し、合成後に ffprobe / volumedetect / 全 6 シーンキーフレーム抽出を実行する
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import wave
from dataclasses import dataclass
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

BASE_DIR = Path(__file__).resolve().parent
MANIFEST_PATH = BASE_DIR / "audio" / "manifest.json"
RAW_DIR = BASE_DIR / "raw"
KEYFRAME_DIR = BASE_DIR / "verify_keyframes"
OUT_MP4 = BASE_DIR / "nsight_systems_walkthrough_explained.mp4"
STITCHED_WAV = BASE_DIR / "audio" / "_stitched_narration.wav"

FFMPEG_EXE = os.environ.get("FFMPEG_EXE", r"C:\Users\TaskM\.pixi\bin\ffmpeg.exe")
FFPROBE_EXE = os.environ.get("FFPROBE_EXE", r"C:\Users\TaskM\.pixi\bin\ffprobe.exe")

RAW_W, RAW_H = 1584, 892
CANVAS_W, CANVAS_H = 1920, 1080
VP_X, VP_Y = (CANVAS_W - RAW_W) // 2, 48  # (168, 48)
FPS = 30
SEG_PAD_SEC = 0.65

SEMANTIC_COLORS: dict[str, tuple[int, int, int]] = {
    "cuda": (56, 189, 248),    # 青 (#38bdf8): CUDA カーネル実稼働（PhysX GPU / Warp）
    "nvtx": (192, 132, 252),   # 紫 (#c084fc): NVTX 区間・操作 UI
    "stall": (251, 191, 36),   # 橙 (#fbbf24): メモリ転送（DtoH/HtoD）・同期待ち・空き時間
}

BG_DARK = (11, 17, 32)
BAR_DARK = (7, 11, 20)
CARD_DARK = (15, 23, 42)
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
FONT_LEGEND = _load_font(15, bold=True)
FONT_SUBTITLE = _load_font(27, bold=True)
FONT_CALLOUT = _load_font(19, bold=True)
FONT_DIAG_TITLE = _load_font(24, bold=True)
FONT_DIAG_BODY = _load_font(18, bold=False)
FONT_CODE = _load_font(17, bold=True)


@dataclass(frozen=True)
class CalloutSpec:
    t_start: float
    t_end: float
    color_key: str
    target_crop: tuple[int, int]  # 1584x892 録画フレーム内座標 (x, y)
    box_canvas: tuple[int, int]   # 1920x1080 キャンバス上の吹き出し左上座標
    lines: tuple[str, ...]


# 50px グリッド画像で実測した厳密座標（全コールアウト >= 4.0s）
SEGMENT_CALLOUTS: dict[str, list[CalloutSpec]] = {
    "02_open_nsys_overview": [
        CalloutSpec(
            t_start=2.8,
            t_end=13.6,
            color_key="cuda",
            target_crop=(740, 225),
            box_canvas=(360, 580),
            lines=("① 上段 CUDA HW 行（GPU 実稼働）：", "Stream 32 = PhysX GPU (86.3%) / Stream 30 = Warp (7.1%)"),
        ),
        CalloutSpec(
            t_start=5.2,
            t_end=13.6,
            color_key="nvtx",
            target_crop=(980, 355),
            box_canvas=(1020, 580),
            lines=("② NVTX 行 ＋ ③ CUDA API 行：", "Kit の App Update（40 フレーム）とカーネル起動元"),
        ),
    ],
    "03_zoom_single_frame": [
        CalloutSpec(
            t_start=4.0,
            t_end=10.0,
            color_key="nvtx",
            target_crop=(980, 355),
            box_canvas=(380, 590),
            lines=("Ctrl＋ホイールで 1 フレーム（約 47.6 ms）へ拡大：", "App Main loop / App Update の境界が明確に見える"),
        ),
        CalloutSpec(
            t_start=4.5,
            t_end=10.0,
            color_key="stall",
            target_crop=(1164, 395),
            box_canvas=(1040, 590),
            lines=("CUDA API 行の赤いブロック：", "フレーム境界の同期待ち・メモリコピー呼び出し"),
        ),
    ],
    "04_inspect_physx_warp_kernels": [
        CalloutSpec(
            t_start=1.2,
            t_end=12.5,
            color_key="cuda",
            target_crop=(1060, 232),
            box_canvas=(360, 580),
            lines=("96.5% Kernels（青い山）：", "Tracy で見えなかった PhysX GPU ソルバと Warp カーネル"),
        ),
        CalloutSpec(
            t_start=3.6,
            t_end=12.5,
            color_key="nvtx",
            target_crop=(1035, 345),
            box_canvas=(1010, 580),
            lines=("GPU 側へ投影された NVTX（PxgGpuTask）：", "どの Kit タスクが投げた CUDA カーネルかが対応づく"),
        ),
    ],
    "05_spot_memcpy_sync_stall": [
        CalloutSpec(
            t_start=0.8,
            t_end=13.6,
            color_key="stall",
            target_crop=(925, 282),
            box_canvas=(1000, 590),
            lines=("3.5% Memory 行（DtoH / HtoD）：", ".numpy() 読み戻しによる GPU→CPU 転送が発生"),
        ),
        CalloutSpec(
            t_start=3.4,
            t_end=13.6,
            color_key="stall",
            target_crop=(865, 232),
            box_canvas=(360, 590),
            lines=("青い山の間にある白い空白：", "CPU 側の描画・同期が終わるまで GPU CUDA が待機中"),
        ),
    ],
    "06_bottom_stats_view": [
        CalloutSpec(
            t_start=2.4,
            t_end=12.5,
            color_key="nvtx",
            target_crop=(465, 582),
            box_canvas=(210, 395),
            lines=("Stats System View → CUDA GPU Kernel Summary：", "レポート一覧から選ぶと右側に上位カーネル集計が出る"),
        ),
    ],
}

KEYFRAME_TIMES: dict[str, float] = {
    "01_why_nsight_and_cli": 6.0,
    "02_open_nsys_overview": 8.5,
    "03_zoom_single_frame": 7.0,
    "04_inspect_physx_warp_kernels": 7.5,
    "05_spot_memcpy_sync_stall": 8.0,
    "06_bottom_stats_view": 7.5,
}


def audit_callouts() -> None:
    for seg_id, callouts in SEGMENT_CALLOUTS.items():
        for idx, c in enumerate(callouts):
            dur = c.t_end - c.t_start
            if c.color_key not in SEMANTIC_COLORS:
                raise ValueError(f"[{seg_id}#{idx}] 未定義の color_key: {c.color_key}")
            if dur < 3.0:
                raise ValueError(f"[{seg_id}#{idx}] コールアウト表示時間が 3.0s 未満: {dur:.2f}s")
    print("[AUDIT] 全コールアウトの継続時間（>= 3.0s）と 3 色意味的カラー統一を確認しました。")


def _tokenize_keep_ascii(text: str) -> list[str]:
    return re.findall(r"[A-Za-z0-9_:.()=\[\]+/-]+|.", text)


def wrap_japanese(draw: ImageDraw.ImageDraw, text: str, font: ImageFont.FreeTypeFont, max_w: int) -> list[str]:
    if draw.textlength(text, font=font) <= max_w:
        return [text]
    tokens = _tokenize_keep_ascii(text)
    best_split: int | None = None
    best_score = float("inf")
    for idx in range(1, len(tokens)):
        left = "".join(tokens[:idx]).rstrip()
        right = "".join(tokens[idx:]).lstrip()
        lw, rw = draw.textlength(left, font=font), draw.textlength(right, font=font)
        if lw <= max_w and rw <= max_w:
            comma_bonus = -500.0 if left.endswith("、") else 0.0
            score = abs(lw - rw) + comma_bonus
            if score < best_score:
                best_score = score
                best_split = idx
    if best_split is not None:
        return ["".join(tokens[:best_split]).rstrip(), "".join(tokens[best_split:]).lstrip()]
    lines, cur = [], ""
    for tok in tokens:
        cand = cur + tok
        if draw.textlength(cand, font=font) <= max_w or not cur:
            cur = cand
        else:
            lines.append(cur.rstrip())
            cur = tok.lstrip()
    if cur:
        lines.append(cur.rstrip())
    return lines


def stitch_audio(manifest: list[dict]) -> list[tuple[dict, int]]:
    sample_rate = sampwidth = nchannels = None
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


def draw_header(draw: ImageDraw.ImageDraw, seg_idx: int, total_segs: int, title: str) -> None:
    draw.rectangle([0, 0, CANVAS_W, 47], fill=BAR_DARK)
    draw.line([(0, 47), (CANVAS_W, 47)], fill=BORDER_COL, width=1)
    draw.rounded_rectangle([20, 10, 78, 38], radius=6, fill=(30, 58, 138))
    draw.text((30, 12), f"{seg_idx}/{total_segs}", font=FONT_HEADER, fill=TEXT_MAIN)
    draw.text((92, 12), title, font=FONT_HEADER, fill=TEXT_MAIN)

    legend_items = [
        ("cuda", "CUDA カーネル実稼働"),
        ("nvtx", "NVTX 区間・操作 UI"),
        ("stall", "Memcpy・同期待ち・空き時間"),
    ]
    x = CANVAS_W - 24
    for key, label in reversed(legend_items):
        tw = int(draw.textlength(label, font=FONT_LEGEND))
        x -= tw
        draw.text((x, 15), label, font=FONT_LEGEND, fill=TEXT_MUTED)
        x -= 18
        draw.rounded_rectangle([x, 17, x + 12, 29], radius=3, fill=SEMANTIC_COLORS[key])
        x -= 22


def draw_subtitle(draw: ImageDraw.ImageDraw, subtitle: str, progress: float) -> None:
    draw.rectangle([0, 940, CANVAS_W, CANVAS_H], fill=BAR_DARK)
    draw.line([(0, 940), (CANVAS_W, 940)], fill=BORDER_COL, width=2)
    lines = wrap_japanese(draw, subtitle, FONT_SUBTITLE, max_w=1760)
    line_h = 40
    start_y = 940 + (136 - len(lines) * line_h) // 2
    for i, line in enumerate(lines):
        tw = int(draw.textlength(line, font=FONT_SUBTITLE))
        draw.text(((CANVAS_W - tw) // 2, start_y + i * line_h), line, font=FONT_SUBTITLE, fill=TEXT_MAIN)
    draw.rectangle([0, CANVAS_H - 4, CANVAS_W, CANVAS_H], fill=(30, 41, 59))
    draw.rectangle([0, CANVAS_H - 4, int(CANVAS_W * max(0.0, min(1.0, progress))), CANVAS_H], fill=SEMANTIC_COLORS["cuda"])


def draw_callout(draw: ImageDraw.ImageDraw, spec: CalloutSpec) -> None:
    col = SEMANTIC_COLORS[spec.color_key]
    tx, ty = VP_X + spec.target_crop[0], VP_Y + spec.target_crop[1]
    bx, by = spec.box_canvas

    pad_x, pad_y, line_h = 15, 10, 27
    max_tw = max(int(draw.textlength(line, font=FONT_CALLOUT)) for line in spec.lines)
    bw = max_tw + pad_x * 2
    bh = len(spec.lines) * line_h + pad_y * 2 - 4
    bx = max(VP_X + 10, min(bx, VP_X + RAW_W - bw - 10))
    by = max(VP_Y + 10, min(by, VP_Y + RAW_H - bh - 10))

    anchor_x = bx + bw // 2
    anchor_y = by if ty < by else (by + bh if ty > by + bh else by + bh // 2)

    draw.line([(anchor_x, anchor_y), (tx, ty)], fill=(0, 0, 0), width=6)
    draw.line([(anchor_x, anchor_y), (tx, ty)], fill=col, width=3)
    draw.ellipse([tx - 11, ty - 11, tx + 11, ty + 11], outline=(0, 0, 0), width=5)
    draw.ellipse([tx - 10, ty - 10, tx + 10, ty + 10], outline=col, width=3)
    draw.ellipse([tx - 4, ty - 4, tx + 4, ty + 4], fill=col)

    draw.rounded_rectangle([bx - 2, by - 2, bx + bw + 2, by + bh + 2], radius=10, fill=(0, 0, 0))
    draw.rounded_rectangle([bx, by, bx + bw, by + bh], radius=8, fill=CARD_DARK, outline=col, width=3)
    for i, line in enumerate(spec.lines):
        draw.text((bx + pad_x, by + pad_y + i * line_h), line, font=FONT_CALLOUT, fill=TEXT_MAIN)


def render_scene01_cli_guide() -> Image.Image:
    """シーン 1：Nsight Systems で起動コストを除いて定常 CUDA フレームだけを録る実践手順図."""
    img = Image.new("RGB", (RAW_W, RAW_H), (13, 20, 36))
    dr = ImageDraw.Draw(img)

    dr.text((48, 30), "Tracy で見えない CUDA（PhysX GPU / Warp / PyTorch）を Nsight Systems で録る定石", font=FONT_DIAG_TITLE, fill=TEXT_MAIN)
    dr.text((48, 66), "起動から丸ごと録るとシェーダ構築だけで数 GB に膨らむため、定常ループだけを API で切り取ります", font=FONT_DIAG_BODY, fill=TEXT_MUTED)

    # 左カード：Python スクリプト側（cudaProfilerStart / Stop + NVTX）
    dr.rounded_rectangle([48, 118, 768, 668], radius=12, fill=CARD_DARK, outline=SEMANTIC_COLORS["nvtx"], width=3)
    dr.text((74, 138), "手順① スクリプト側：ウォームアップ後に記録開始", font=FONT_CALLOUT, fill=SEMANTIC_COLORS["nvtx"])
    py_lines = [
        "# 1. Kit の内部区間を NVTX として出力する設定",
        'extra_args = ["--/app/profilerBackend=nvtx",',
        '              "--/app/profileFromStart=true"]',
        "",
        "# 2. 初回シェーダ・Warp JIT をウォームアップで済ませる",
        "for _ in range(25):",
        "    world.step(render=True)",
        "",
        "# 3. 定常 40 フレームだけを Nsight の記録対象にする",
        "cudart = torch.cuda.cudart()",
        "cudart.cudaProfilerStart()",
        "try:",
        "    for step in range(40):",
        "        wp.launch(my_kernel, ...)",
        "        world.step(render=True)",
        "finally:",
        "    cudart.cudaProfilerStop()  # バッファを確実に書き出す",
    ]
    cy = 186
    for ln in py_lines:
        col = TEXT_MUTED if ln.startswith("#") else (SEMANTIC_COLORS["cuda"] if "cudaProfiler" in ln or "wp.launch" in ln else TEXT_MAIN)
        dr.text((74, cy), ln, font=_load_font(16, bold=("cudaProfiler" in ln)), fill=col)
        cy += 27

    # 右カード：PowerShell コマンド側
    dr.rounded_rectangle([804, 118, RAW_W - 48, 668], radius=12, fill=CARD_DARK, outline=SEMANTIC_COLORS["cuda"], width=3)
    dr.text((830, 138), "手順② PowerShell 側：nsys.exe profile で採取", font=FONT_CALLOUT, fill=SEMANTIC_COLORS["cuda"])
    ps_lines = [
        "# 管理者権限なしの通常 PowerShell でそのまま動く構成",
        '& "...\\Nsight Systems 2026.5.1\\target-windows-x64\\nsys.exe" profile `',
        "  --trace=cuda,nvtx `",
        "  --sample=none --cpuctxsw=none `",
        "  --capture-range=cudaProfilerApi `",
        "  --capture-range-end=stop `",
        "  --flush-on-cudaprofilerstop=true `",
        "  --output=isaac_physx_warp_gpu `",
        "  cmd /c tools\\myext\\run_sim.bat your_script.py",
    ]
    cy = 192
    for ln in ps_lines:
        col = TEXT_MUTED if ln.startswith("#") else (SEMANTIC_COLORS["cuda"] if "--trace" in ln or "--capture-range" in ln else TEXT_MAIN)
        dr.text((830, cy), ln, font=_load_font(16, bold=("--trace" in ln or "--capture-range" in ln)), fill=col)
        cy += 30

    dr.rounded_rectangle([830, 488, RAW_W - 74, 642], radius=8, fill=(22, 33, 56), outline=BORDER_COL, width=1)
    dr.text((848, 502), "GUI 全体を録りたい場合（コード変更なし）：", font=_load_font(17, bold=True), fill=TEXT_MAIN)
    dr.text((848, 536), "・作成した isaac-sim-nsight.bat を nsys-ui.exe の", font=_load_font(16), fill=TEXT_MUTED)
    dr.text((848, 564), "  Target application に指定するか、--delay=20 --duration=5 で録る", font=_load_font(16), fill=TEXT_MUTED)
    dr.text((848, 596), "・数秒分に絞ることで .nsys-rep が数 MB に収まり即座に開ける", font=_load_font(16), fill=SEMANTIC_COLORS["cuda"])

    # 下段：実機で確認した Windows 権限の注意点
    s_col = SEMANTIC_COLORS["stall"]
    dr.rounded_rectangle([48, 694, RAW_W - 48, 862], radius=10, fill=(36, 28, 16), outline=s_col, width=2)
    dr.text((74, 710), "実機で確認した Windows 権限の注意点（ここを知らないと起動エラーで詰まる）", font=FONT_CALLOUT, fill=s_col)
    dr.text((74, 750), "・通常の PowerShell（非管理者）：--trace=cuda,nvtx なら権限エラーなしで CUDA カーネル・Memcpy・NVTX をすべて記録できます。", font=FONT_DIAG_BODY, fill=TEXT_MAIN)
    dr.text((74, 788), "・管理者として実行した PowerShell：さらに --trace=cuda,nvtx,vulkan（RTX 描画）や --gpu-metrics-devices=all（SM 稼働率）も追加できます。", font=FONT_DIAG_BODY, fill=TEXT_MAIN)
    return img


def overlay_stats_chart(canvas_vp: Image.Image) -> None:
    """シーン 6：Stats System View の右側ペインに実測 CUDA GPU Kernel Summary 横棒グラフを描画する."""
    dr = ImageDraw.Draw(canvas_vp)
    x1, y1, x2, y2 = 626, 554, 1566, 874
    dr.rounded_rectangle([x1, y1, x2, y2], radius=8, fill=CARD_DARK, outline=SEMANTIC_COLORS["cuda"], width=2)
    dr.text((x1 + 22, y1 + 14), "CUDA GPU Kernel Summary 実測上位（定常 40 フレーム / RTX 3060）", font=FONT_CALLOUT, fill=TEXT_MAIN)
    dr.text((x1 + 22, y1 + 42), "Tracy では見えなかった PhysX GPU ソルバ群が GPU 計算時間の 9 割超を占めていることが一目で分かる", font=_load_font(15), fill=TEXT_MUTED)

    # 0 ms 基準の横棒グラフ (max 50 ms -> 360px => 7.2 px/ms)
    bx0 = x1 + 370
    scale = 7.2
    for ms_tick in (0, 15, 30, 45):
        tx = int(round(bx0 + ms_tick * scale))
        dr.line([(tx, y1 + 74), (tx, y2 - 28)], fill=BORDER_COL, width=1)
        dr.text((tx - 16, y2 - 24), f"{ms_tick}ms", font=_load_font(14), fill=TEXT_MUTED)

    kernels = [
        ("solveBlockUnified（剛体・接触ソルバ）", 48.27, "29.6% | 8,151回"),
        ("artiSolveInternalConstraintsTGS1T（関節拘束）", 32.21, "19.7% | 1,320回"),
        ("stepArticulation1TTGS（多関節の時間積分）", 10.55, " 6.5% | 1,280回"),
        ("artiPropagateImpulses2TGS（衝撃伝播）", 10.51, " 6.4% | 4,257回"),
        ("artiPropagateVelocityTGS（速度伝播）", 8.92, " 5.5% | 4,257回"),
        ("radixSortMulti...（GPU ブロードフェーズ）", 4.83, " 3.0% |   320回"),
    ]
    ry = y1 + 82
    for label, tot_ms, meta in kernels:
        dr.text((x1 + 20, ry + 3), label, font=_load_font(15, bold=True), fill=TEXT_MAIN)
        bw = max(4, int(round(tot_ms * scale)))
        dr.rounded_rectangle([bx0, ry + 3, bx0 + bw, ry + 25], radius=3, fill=SEMANTIC_COLORS["cuda"])
        dr.text((bx0 + bw + 10, ry + 3), f"{tot_ms:4.1f} ms ({meta})", font=_load_font(15), fill=TEXT_MAIN)
        ry += 34


def iter_raw_frames(mp4_path: Path, need_frames: int):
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
    print(f"[COMPOSE] 全 {len(seg_frames)} シーン / 合計 {total_frames} フレーム ({total_frames / FPS:.2f}s)")

    scene01_base = render_scene01_cli_guide()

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
            callouts = SEGMENT_CALLOUTS.get(seg_id, [])
            kf_frame = int(round(KEYFRAME_TIMES.get(seg_id, 5.0) * FPS))
            print(f"  [{seg_idx}/{len(seg_frames)}] {seg_id} ({n_frames} frames)")

            if seg_id == "01_why_nsight_and_cli":
                frame_iter = (scene01_base for _ in range(n_frames))
            else:
                frame_iter = iter_raw_frames(RAW_DIR / f"{seg_id}.mp4", n_frames)

            for f_idx, raw_img in enumerate(frame_iter):
                t_local = f_idx / float(FPS)
                vp_img = raw_img.copy() if seg_id == "06_bottom_stats_view" and t_local >= 2.4 else raw_img
                if seg_id == "06_bottom_stats_view" and t_local >= 2.4:
                    overlay_stats_chart(vp_img)

                canvas = Image.new("RGB", (CANVAS_W, CANVAS_H), BG_DARK)
                canvas.paste(vp_img, (VP_X, VP_Y))
                draw = ImageDraw.Draw(canvas)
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

    print(f"\n[DONE] 動画② を生成しました: {OUT_MP4} ({OUT_MP4.stat().st_size / (1024*1024):.2f} MB)")
    verify_output()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
