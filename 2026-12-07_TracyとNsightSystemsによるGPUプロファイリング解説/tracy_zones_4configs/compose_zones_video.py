"""「定番 4 設定で学ぶ Isaac Sim の Tracy 関数・ゾーン名辞典」1920x1080 / 30fps 動画合成スクリプト.

learning-cognition-design / technical-video-ergonomics / data-visualization-ergonomics に従い:
  1. シーン 1 で 1 フレームの全体 4 区画マップ（先行オーガナイザー）と前提制約を先出しする
  2. 4 色意味的カラー（青=進行・スクリプト / 紫=物理・姿勢転送 / 緑=描画・GPU / 橙=GPU待ち・初回構築）を動画全体で 1:1 固定する
  3. 全コールアウトの表示時間 >= 3.0s を合成前に自動検証する
  4. シーン 8 で Headless 拡大実画面と 0 基線の 4 設定比較横棒グラフを並べて提示する
  5. 生成後に ffprobe / volumedetect / 全 8 シーン代表キーフレーム抽出を実行する
"""

from __future__ import annotations

import json
import os
import subprocess
import wave
from dataclasses import dataclass
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

BASE_DIR = Path(__file__).resolve().parent
MANIFEST_PATH = BASE_DIR / "audio" / "manifest.json"
SCREENS_DIR = BASE_DIR / "screens"
KEYFRAME_DIR = BASE_DIR / "verify_keyframes"
OUT_MP4 = BASE_DIR / "tracy_zone_dictionary_4configs.mp4"
STITCHED_WAV = BASE_DIR / "audio" / "_stitched_narration.wav"

FFMPEG_EXE = os.environ.get("FFMPEG_EXE", r"C:\Users\TaskM\.pixi\bin\ffmpeg.exe")
FFPROBE_EXE = os.environ.get("FFPROBE_EXE", r"C:\Users\TaskM\.pixi\bin\ffprobe.exe")

RAW_W, RAW_H = 1584, 892
CANVAS_W, CANVAS_H = 1920, 1080
VP_X, VP_Y = (CANVAS_W - RAW_W) // 2, 48  # (168, 48)
FPS = 30
SEG_PAD_SEC = 0.65

# 厳格固定の 4 色意味的カラーパレット（全図解・凡例・コールアウト・比較グラフで 1 対 1 統一）
SEMANTIC_COLORS: dict[str, tuple[int, int, int]] = {
    "app": (56, 189, 248),      # 青 (#38bdf8): 進行・スクリプト・OmniGraph
    "physx": (192, 132, 252),   # 紫 (#c084fc): 物理ソルバ・姿勢転送（USD/Fabric/FSD）
    "render": (52, 211, 153),   # 緑 (#34d399): 描画コマンド記録・RTX GPU 実行
    "sync": (251, 191, 36),     # 橙 (#fbbf24): GPU 完了待ち・初回シェーダ構築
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
FONT_DIAG_CODE = _load_font(17, bold=True)


@dataclass(frozen=True)
class CalloutSpec:
    t_start: float
    t_end: float
    color_key: str
    target_crop: tuple[int, int]  # screens/*.png (1584x892) 内の座標 (x, y)
    box_canvas: tuple[int, int]   # 1920x1080 キャンバス上の吹き出し左上座標
    lines: tuple[str, ...]


# シーン 2〜7 の実画面コールアウト定義（すべて継続時間 >= 4.5s）
SEGMENT_CALLOUTS: dict[str, list[CalloutSpec]] = {
    "02_startup_vs_steady": [
        CalloutSpec(
            t_start=0.4,
            t_end=11.4,
            color_key="app",
            target_crop=(380, 290),
            box_canvas=(210, 560),
            lines=("UniversalManagerImpl（拡張管理）：", "起動時の拡張依存解決と初期化（定常時は走らない）"),
        ),
        CalloutSpec(
            t_start=2.0,
            t_end=11.4,
            color_key="sync",
            target_crop=(980, 685),
            box_canvas=(760, 560),
            lines=("CreatePipeline / buildShader / NGX：", "初回シェーダ構築（全設定とも固定回数）"),
        ),
        CalloutSpec(
            t_start=4.0,
            t_end=11.4,
            color_key="render",
            target_crop=(1320, 280),
            box_canvas=(1270, 430),
            lines=("後半 10.5 秒以降：", "毎フレームの定常ループ（ここを拡大して見る）"),
        ),
    ],
    "03_cfg1_dispatcher_script": [
        CalloutSpec(
            t_start=0.4,
            t_end=12.1,
            color_key="app",
            target_crop=(1030, 275),
            box_canvas=(1020, 585),
            lines=("App Main loop / App Update：", "Kit 1 フレーム全体の親枠（平均 22.2 ms）"),
        ),
        CalloutSpec(
            t_start=1.8,
            t_end=12.1,
            color_key="app",
            target_crop=(1030, 315),
            box_canvas=(860, 725),
            lines=("internalDispatch2 / Notify observers：", "登録された物理・Python・描画コールバックを順呼出し"),
        ),
        CalloutSpec(
            t_start=3.6,
            t_end=12.1,
            color_key="app",
            target_crop=(725, 390),
            box_canvas=(220, 620),
            lines=("Timeline::update → execute：", "タイムライン進行と OmniGraph / スクリプト処理"),
        ),
    ],
    "04_cfg1_physx_and_fsd": [
        CalloutSpec(
            t_start=0.4,
            t_end=12.5,
            color_key="physx",
            target_crop=(730, 420),
            box_canvas=(220, 615),
            lines=("PhysXUpdate（内部で PhysX simulate）：", "衝突・関節を計算し updateRenderTransforms で姿勢書出し"),
        ),
        CalloutSpec(
            t_start=3.2,
            t_end=12.5,
            color_key="physx",
            target_crop=(832, 445),
            box_canvas=(930, 615),
            lines=("FSD (SceneDelegate::ApplyPendingUpdates)：", "Fabric 上の姿勢・属性差分を RTX レンダラへ引き渡す橋渡し"),
        ),
    ],
    "05_cfg1_render_and_gpu": [
        CalloutSpec(
            t_start=0.4,
            t_end=13.4,
            color_key="render",
            target_crop=(1060, 355),
            box_canvas=(210, 600),
            lines=("UsdContext::Impl::render / MultiTick...：", "ビューポートと各センサーカメラの描画全体を統括"),
        ),
        CalloutSpec(
            t_start=2.4,
            t_end=13.4,
            color_key="sync",
            target_crop=(1050, 480),
            box_canvas=(210, 735),
            lines=("RenderGraph::beginFrame → waitUntilDone：", "前フレームの GPU 描画完了を CPU が待つ区間（平均 2.97 ms）"),
        ),
        CalloutSpec(
            t_start=4.2,
            t_end=13.4,
            color_key="render",
            target_crop=(955, 222),
            box_canvas=(1020, 600),
            lines=("上段 GPU 行（GBuffer RT / Path Tracing / DLSS）：", "RenderGraph::execute で投入された Vulkan 描画の実時間"),
        ),
    ],
    "06_cfg2_play_off": [
        CalloutSpec(
            t_start=0.5,
            t_end=13.3,
            color_key="physx",
            target_crop=(575, 405),
            box_canvas=(210, 625),
            lines=("Play OFF で PhysXUpdate が 0 回に消滅：", "ErrorEventStreamPump（0.6 us）だけで即 return する"),
        ),
        CalloutSpec(
            t_start=3.2,
            t_end=13.3,
            color_key="render",
            target_crop=(760, 355),
            box_canvas=(960, 625),
            lines=("UsdContext::Impl::render と上段 GPU 行：", "物理が止まっても GUI ビューポート描画は毎フレーム継続"),
        ),
    ],
    "07_cfg3_pathtracing": [
        CalloutSpec(
            t_start=0.5,
            t_end=11.7,
            color_key="sync",
            target_crop=(1080, 480),
            box_canvas=(860, 615),
            lines=("PathTracing 重負荷で waitUntilDone が 2.2 倍へ膨張：", "平均 2.97 ms → 6.49 ms（上段 GPU 行の完了を待機）"),
        ),
        CalloutSpec(
            t_start=3.0,
            t_end=11.7,
            color_key="app",
            target_crop=(552, 285),
            box_canvas=(210, 615),
            lines=("get_data / get_annotator_data が新規出現：", "カメラ RGB テクスチャの GPU→CPU 読み戻し処理"),
        ),
    ],
}

SEGMENT_SCREEN_MAP: dict[str, str] = {
    "02_startup_vs_steady": "cfg1_play_on_realtime_overview.png",
    "03_cfg1_dispatcher_script": "cfg1_play_on_realtime_zoomed.png",
    "04_cfg1_physx_and_fsd": "cfg1_play_on_realtime_zoomed.png",
    "05_cfg1_render_and_gpu": "cfg1_play_on_realtime_zoomed.png",
    "06_cfg2_play_off": "cfg2_play_off_realtime_zoomed.png",
    "07_cfg3_pathtracing": "cfg3_play_on_pathtracing_zoomed.png",
}


def audit_callouts() -> None:
    for seg_id, callouts in SEGMENT_CALLOUTS.items():
        for idx, c in enumerate(callouts):
            dur = c.t_end - c.t_start
            if c.color_key not in SEMANTIC_COLORS:
                raise ValueError(f"[{seg_id}#{idx}] 未定義の color_key: {c.color_key}")
            if dur < 3.0:
                raise ValueError(f"[{seg_id}#{idx}] コールアウト表示時間が 3.0s 未満: {dur:.2f}s")
    print("[AUDIT] 全コールアウトの継続時間（>= 3.0s）と 4 色意味的カラー統一を確認しました。")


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


def _tokenize_keep_ascii(text: str) -> list[str]:
    """英数字・記号からなる識別子（buildShader 等）を途中で割らない最小トークン列へ分解する."""
    import re
    return re.findall(r"[A-Za-z0-9_:.()=\[\]+-]+|.", text)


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


def draw_header(draw: ImageDraw.ImageDraw, seg_idx: int, total_segs: int, title: str) -> None:
    draw.rectangle([0, 0, CANVAS_W, 47], fill=BAR_DARK)
    draw.line([(0, 47), (CANVAS_W, 47)], fill=BORDER_COL, width=1)
    draw.rounded_rectangle([20, 10, 78, 38], radius=6, fill=(30, 58, 138))
    draw.text((30, 12), f"{seg_idx}/{total_segs}", font=FONT_HEADER, fill=TEXT_MAIN)
    draw.text((92, 12), title, font=FONT_HEADER, fill=TEXT_MAIN)

    legend_items = [
        ("app", "進行・Script"),
        ("physx", "物理・Fabric"),
        ("render", "描画・GPU行"),
        ("sync", "GPU待ち・初回構築"),
    ]
    x = CANVAS_W - 22
    for key, label in reversed(legend_items):
        tw = int(draw.textlength(label, font=FONT_LEGEND))
        x -= tw
        draw.text((x, 15), label, font=FONT_LEGEND, fill=TEXT_MUTED)
        x -= 18
        draw.rounded_rectangle([x, 17, x + 12, 29], radius=3, fill=SEMANTIC_COLORS[key])
        x -= 20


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
    draw.rectangle([0, CANVAS_H - 4, int(CANVAS_W * max(0.0, min(1.0, progress))), CANVAS_H], fill=SEMANTIC_COLORS["app"])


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


def render_scene01_global_map() -> Image.Image:
    """シーン 1：Tracy に出る関数群の 4 区画全体マップと前提制約を 1 枚で示す図解."""
    img = Image.new("RGB", (RAW_W, RAW_H), (13, 20, 36))
    dr = ImageDraw.Draw(img)

    dr.text((48, 32), "Isaac Sim の 1 フレーム（App Update）に並ぶ Tracy ゾーンの全体地図", font=FONT_DIAG_TITLE, fill=TEXT_MAIN)
    dr.text((48, 68), "何百個もある関数名は、すべて下の 4 区画のどれかに属します（設定を変えると特定の区画が消えたり伸びたりします）", font=FONT_DIAG_BODY, fill=TEXT_MUTED)

    # 上段 GPU 行バー
    g_col = SEMANTIC_COLORS["render"]
    dr.rounded_rectangle([48, 118, RAW_W - 48, 228], radius=12, fill=(18, 38, 36), outline=g_col, width=3)
    dr.text((72, 132), "④ 上段 GPU 行（Vulkan 描画の実時間 — RTX レンダラのみ表示）", font=FONT_CALLOUT, fill=g_col)
    gpu_chips = ["RTX Render Tile", "GBuffer RT", "Path Tracing / RT", "AntiAliasing", "DLSS RenderOp"]
    cx = 72
    for chip in gpu_chips:
        w = int(dr.textlength(chip, font=FONT_DIAG_CODE)) + 28
        dr.rounded_rectangle([cx, 172, cx + w, 210], radius=6, fill=CARD_DARK, outline=g_col, width=2)
        dr.text((cx + 14, 179), chip, font=FONT_DIAG_CODE, fill=TEXT_MAIN)
        cx += w + 16

    # 下段 Main thread 親枠
    a_col = SEMANTIC_COLORS["app"]
    dr.rounded_rectangle([48, 254, RAW_W - 48, 705], radius=12, fill=(17, 27, 48), outline=a_col, width=2)
    dr.text((72, 268), "Main thread：App Main loop → App Update → internalDispatch2 / Notify observers（全体の親枠）", font=FONT_CALLOUT, fill=a_col)

    boxes = [
        (
            "app",
            72,
            320,
            515,
            680,
            "① スクリプト・計算グラフ",
            [
                ("PyEval_EvalCode", "Python スクリプト本体の実行"),
                ("[UserScript] ...", "carb.profiler で付けた自作区間"),
                ("ExecutionController", "ActionGraph / OmniGraph 駆動"),
                ("ComputeGraph::update", "各グラフノードの計算更新"),
                ("get_annotator_data", "カメラ画像の GPU→CPU 読み戻し"),
            ],
        ),
        (
            "physx",
            538,
            320,
            1025,
            680,
            "② 物理ステップと姿勢転送",
            [
                ("PhysXUpdate", "Play ON 時のみ動く物理全体の親枠"),
                ("PhysX simulate", "衝突判定・関節拘束・時間積分の本体"),
                ("updateRenderTransforms", "計算後の姿勢を USD / Fabric へ書出し"),
                ("FSD::ApplyPendingUpdates", "Fabric 差分を RTX 描画側へ引き渡す"),
                ("ErrorEventStreamPump", "Play OFF 時も残る 0.6us のエラー確認"),
            ],
        ),
        (
            "render",
            1048,
            320,
            RAW_W - 72,
            680,
            "③ 描画準備と GPU 完了待ち",
            [
                ("UsdContext::Impl::render", "ビューポート・センサー描画の統括"),
                ("MultiTickRateSensor...", "カメラ・Lidar 毎の描画分割管理"),
                ("waitUntilDone", "【橙】前フレームの GPU 完了待ち"),
                ("RenderGraph::execute", "今フレームの Vulkan 命令を記録"),
                ("Graphics submit", "記録した命令を GPU キューへ投入"),
            ],
        ),
    ]

    for key, x1, y1, x2, y2, heading, items in boxes:
        col = SEMANTIC_COLORS[key]
        dr.rounded_rectangle([x1, y1, x2, y2], radius=10, fill=CARD_DARK, outline=col, width=3)
        dr.text((x1 + 18, y1 + 14), heading, font=FONT_CALLOUT, fill=col)
        iy = y1 + 56
        for fn_name, desc in items:
            item_col = SEMANTIC_COLORS["sync"] if fn_name == "waitUntilDone" else col
            dr.rounded_rectangle([x1 + 16, iy, x2 - 16, iy + 52], radius=6, fill=(22, 33, 56), outline=item_col, width=1)
            dr.text((x1 + 26, iy + 4), fn_name, font=FONT_DIAG_CODE, fill=item_col)
            dr.text((x1 + 26, iy + 27), desc, font=_load_font(15), fill=TEXT_MAIN)
            iy += 60

    # 下部の重要な前提制約ボックス（トランプタワー崩壊防止）
    s_col = SEMANTIC_COLORS["sync"]
    dr.rounded_rectangle([48, 730, RAW_W - 48, 862], radius=10, fill=(36, 28, 16), outline=s_col, width=2)
    dr.text((72, 744), "先に押さえる 2 つの前提制約（見誤り防止）", font=FONT_CALLOUT, fill=s_col)
    dr.text((72, 780), "1. 起動直後の UniversalManagerImpl・buildShader・CreatePipeline は初回限定コストなので、後半の定常ループと分けて見ます。", font=FONT_DIAG_BODY, fill=TEXT_MAIN)
    dr.text((72, 814), "2. PhysX GPU や Warp の CUDA カーネル本体は Tracy の GPU 行には出ません（CUDA カーネル本体は Nsight Systems で確認します）。", font=FONT_DIAG_BODY, fill=TEXT_MAIN)
    return img


def render_scene08_headless_and_chart(cfg4_img: Image.Image | None) -> Image.Image:
    """シーン 8：設定④ Headless (render=False) の特徴と、全 4 設定の 0 基線・実測比較グラフ."""
    img = Image.new("RGB", (RAW_W, RAW_H), (13, 20, 36))
    dr = ImageDraw.Draw(img)

    # 左半分：設定④ world.step(render=False) の実行構造カード（または拡大スクショ併用）
    dr.rounded_rectangle([36, 32, 740, 856], radius=12, fill=CARD_DARK, outline=SEMANTIC_COLORS["physx"], width=3)
    dr.text((60, 50), "設定④ Headless：world.step(render=False)", font=FONT_DIAG_TITLE, fill=SEMANTIC_COLORS["physx"])
    dr.text((60, 88), "simulation_context.py の分岐により _app.update() 自体を呼ばない", font=FONT_DIAG_BODY, fill=TEXT_MUTED)

    if cfg4_img is not None:
        thumb = cfg4_img.resize((656, 340), Image.Resampling.LANCZOS)
        img.paste(thumb, (60, 128))
        dr.rectangle([60, 128, 716, 468], outline=BORDER_COL, width=2)

    notes = [
        ("消える関数（0 回）", "App Update / UsdContext::Impl::render / GPU 行 / updateRenderTransforms", SEMANTIC_COLORS["render"]),
        ("動く関数（240 回）", "[UserScript] per_step_control + PhysXUpdateNonRender → PhysX simulate", SEMANTIC_COLORS["physx"]),
        ("実測ステップ時間", "描画・USD 書出しを省くため 1 ステップ約 0.25 ms（設定①の約 88 倍高速）", SEMANTIC_COLORS["app"]),
    ]
    ny = 492
    for title, body, col in notes:
        dr.rounded_rectangle([60, ny, 716, ny + 102], radius=8, fill=(22, 33, 56), outline=col, width=2)
        dr.text((78, ny + 12), title, font=FONT_CALLOUT, fill=col)
        for idx, line in enumerate(wrap_japanese(dr, body, _load_font(17), 600)):
            dr.text((78, ny + 44 + idx * 24), line, font=_load_font(17), fill=TEXT_MAIN)
        ny += 116

    # 右半分：data-visualization-ergonomics に従う 0 基線・横向き比較棒グラフ
    dr.rounded_rectangle([772, 32, RAW_W - 36, 856], radius=12, fill=CARD_DARK, outline=BORDER_COL, width=2)
    dr.text((798, 50), "実測比較：4 設定で変わる 1 ステップ処理時間と稼働内訳", font=FONT_DIAG_TITLE, fill=TEXT_MAIN)
    dr.text((798, 88), "共通シーン：UR10e + 剛体キューブ 12 個（RTX 3060 実測平均値、0 ms 基準線）", font=_load_font(16), fill=TEXT_MUTED)

    # 棒グラフ座標系 (x0=1020 .. x_max=1450 for 40 ms => 10.75 px/ms)
    x0 = 1030
    scale = 10.2  # 40ms -> 408px
    for ms_tick in (0, 10, 20, 30, 40):
        tx = int(round(x0 + ms_tick * scale))
        dr.line([(tx, 145), (tx, 640)], fill=BORDER_COL, width=1)
        dr.text((tx - 16, 652), f"{ms_tick} ms", font=_load_font(15), fill=TEXT_MUTED)

    bars = [
        (
            "③ PathTracing\n  ＋カメラ取得",
            36.11,
            [("physx", 2.26), ("sync", 6.49), ("render", 17.58), ("app", 9.78)],
            "36.1 ms",
        ),
        (
            "② Play OFF\n  (Real-Time)",
            22.57,
            [("sync", 3.75), ("render", 10.34), ("app", 8.48)],
            "22.6 ms（物理 0 ms）",
        ),
        (
            "① Play ON\n  (Real-Time)",
            22.20,
            [("physx", 2.21), ("sync", 2.97), ("render", 9.09), ("app", 7.93)],
            "22.2 ms",
        ),
        (
            "④ Headless\n  (render=False)",
            0.25,
            [("physx", 0.25)],
            "0.25 ms（描画 0 ms）",
        ),
    ]

    by = 175
    for label, total_ms, segs, right_label in bars:
        for li, ltxt in enumerate(label.split("\n")):
            dr.text((796, by + li * 24), ltxt, font=_load_font(17, bold=True), fill=TEXT_MAIN)
        cx = float(x0)
        for key, val in segs:
            w = max(4.0, val * scale)
            dr.rectangle([int(round(cx)), by + 6, int(round(cx + w)), by + 44], fill=SEMANTIC_COLORS[key])
            cx += w
        dr.text((int(round(cx)) + 10, by + 12), right_label, font=FONT_DIAG_CODE, fill=TEXT_MAIN)
        by += 118

    dr.rounded_rectangle([798, 700, RAW_W - 60, 832], radius=8, fill=(22, 33, 56), outline=BORDER_COL, width=1)
    dr.text((816, 714), "積み上げ色の内訳（すべて実測 CSV 値）：", font=_load_font(16, bold=True), fill=TEXT_MAIN)
    dr.text((816, 746), "・紫＝PhysXUpdate（物理＋姿勢書出し）  ・橙＝waitUntilDone（GPU 完了待ち）", font=_load_font(16), fill=TEXT_MUTED)
    dr.text((816, 778), "・緑＝UsdContext::Impl::render 残り    ・青＝App Update 内の Python / イベント他", font=_load_font(16), fill=TEXT_MUTED)
    return img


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

    # 事前レンダリング可能なベース画像を準備する
    loaded_screens: dict[str, Image.Image] = {}
    for fname in set(SEGMENT_SCREEN_MAP.values()):
        loaded_screens[fname] = Image.open(SCREENS_DIR / fname).convert("RGB")
    cfg4_path = SCREENS_DIR / "cfg4_headless_no_render_zoomed.png"
    cfg4_img = Image.open(cfg4_path).convert("RGB") if cfg4_path.is_file() else None

    scene01_base = render_scene01_global_map()
    scene08_base = render_scene08_headless_and_chart(cfg4_img)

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
            if seg_id == "01_global_map":
                vp_base = scene01_base
            elif seg_id == "08_cfg4_headless_and_chart":
                vp_base = scene08_base
            else:
                vp_base = loaded_screens[SEGMENT_SCREEN_MAP[seg_id]]

            callouts = SEGMENT_CALLOUTS.get(seg_id, [])
            kf_frame = int(round(min(n_frames - 5, max(30, n_frames * 0.65))))
            print(f"  [{seg_idx}/{len(seg_frames)}] {seg_id} ({n_frames} frames)")

            for f_idx in range(n_frames):
                t_local = f_idx / float(FPS)
                canvas = Image.new("RGB", (CANVAS_W, CANVAS_H), BG_DARK)
                canvas.paste(vp_base, (VP_X, VP_Y))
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

    print(f"\n[DONE] 動画① を生成しました: {OUT_MP4} ({OUT_MP4.stat().st_size / (1024*1024):.2f} MB)")
    verify_output()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
