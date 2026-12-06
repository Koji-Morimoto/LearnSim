"""Segment 02 / 06 / 07 だけを 25px グリッド実測済みの厳密座標で再録画する高速スクリプト（約 30 秒）.

  - 02_open_global_settings: トレース上で Options (80,44) を開き、Source location dynamic (160,342) をライブ切替
  - 06_find_zone           : 拡大済み画面で Find zone (250,44) → 入力欄 (220,130) → waitUntilDone → Find (104,155)
  - 07_statistics_summary  : Statistics (342,44) → CPU 一覧を確認 → GPU ラジオボタン (260,128) で GPU ゾーンランキング表示
"""

from __future__ import annotations

import json
import time
from pathlib import Path

from record_tracy_walkthrough import (
    MANIFEST_PATH,
    SEG_PAD_SEC,
    TRACE_FILE,
    VK_RETURN,
    SegmentRecorder,
    close_tracy,
    launch_tracy,
    left_click,
    move_smooth,
    save_debug,
    send_vk,
    set_dynamic_colors,
    type_text,
    wheel_scroll,
)


def main() -> int:
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    dur_map = {m["id"]: float(m["duration_sec"]) + SEG_PAD_SEC for m in manifest}

    print("============================================================")
    print("Segment 02 / 06 / 07 の再録画を 3 秒後に開始します（約 32 秒）。")
    print("完了までマウスとキーボードに触れずにお待ちください。")
    print("============================================================")
    time.sleep(3.0)

    # ------------------------------------------------------------------
    # Segment 02: Thread dynamic で開き、Options → Source location dynamic をライブ切替
    # ------------------------------------------------------------------
    set_dynamic_colors(1)
    p1, _ = launch_tracy(TRACE_FILE, wait_sec=2.6)
    try:
        move_smooth(420, 320, duration=0.1)
        with SegmentRecorder("02_open_global_settings") as rec:
            rec.wait_until(0.8)
            # 上部バーの Options (80, 44) をクリック
            left_click(80, 44, move_dur=0.7)
            time.sleep(0.55)
            save_debug("02_live_options_before")
            # Source location dynamic ラジオボタン (160, 342) をクリックしてリアルタイム色変化を見せる
            left_click(160, 342, move_dur=0.85)
            time.sleep(0.45)
            save_debug("02_live_options_after_source_dynamic")
            # 変更後のカラフルな Main thread が右側に広がっている状態をじっくり見せる
            move_smooth(680, 330, duration=1.0)
            rec.wait_until(dur_map["02_open_global_settings"])
    finally:
        close_tracy(p1)

    # ------------------------------------------------------------------
    # Segment 06 & 07: Source location dynamic + 後半ズーム状態で録画
    # ------------------------------------------------------------------
    set_dynamic_colors(2)
    p2, _ = launch_tracy(TRACE_FILE, wait_sec=2.6)
    try:
        # 録画開始前に 04/05 と同じ 10.5s〜14.3s 拡大位置までズームしておく
        move_smooth(1340, 265, duration=0.25)
        for _ in range(18):
            wheel_scroll(120)
            time.sleep(0.05)
        time.sleep(0.4)

        # Segment 06: Find zone → 入力欄 (220, 130) → waitUntilDone → Find (104, 155)
        with SegmentRecorder("06_find_zone") as rec:
            left_click(250, 44, move_dur=0.65)
            time.sleep(0.45)
            # テキスト入力欄を明示クリックして確実にフォーカスする
            left_click(220, 130, move_dur=0.45)
            time.sleep(0.15)
            type_text("waitUntilDone", char_delay=0.06)
            time.sleep(0.15)
            # Find ボタン (104, 155) をクリック（Enter 相当）
            left_click(104, 155, move_dur=0.4)
            time.sleep(0.6)
            save_debug("06_fixed_find_zone_results")
            # タイムライン右側に強調表示された waitUntilDone ゾーンへ視線を誘導する
            move_smooth(920, 440, duration=1.1)
            rec.wait_until(dur_map["06_find_zone"] - 0.65)
            # Find zone を閉じる
            left_click(250, 44, move_dur=0.45)
            rec.wait_until(dur_map["06_find_zone"])

        # Segment 07: Statistics → CPU 一覧 → GPU ラジオボタン (260, 128) で GPU ランキング表示
        with SegmentRecorder("07_statistics_summary") as rec:
            left_click(342, 44, move_dur=0.65)
            time.sleep(0.55)
            save_debug("07_fixed_stats_cpu")
            # まず CPU 一覧の上位（PyEval_EvalCode / CreatePipeline / waitUntilDone）を見せる
            move_smooth(420, 240, duration=1.1)
            rec.wait_until(4.4)
            # 上部の GPU ラジオボタン (260, 128) をクリックして GPU ゾーン単体ランキングへ切り替える
            left_click(260, 128, move_dur=0.75)
            time.sleep(0.5)
            save_debug("07_fixed_stats_gpu")
            move_smooth(420, 250, duration=1.0)
            rec.wait_until(dur_map["07_statistics_summary"])
    finally:
        close_tracy(p2)

    print("\nSegment 02 / 06 / 07 の再録画が完了しました！")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
