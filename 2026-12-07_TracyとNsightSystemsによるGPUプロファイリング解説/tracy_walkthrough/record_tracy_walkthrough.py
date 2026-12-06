"""Tracy.exe を実デスクトップ（Default）上で自動操作しながらセグメント別に MP4 録画するスクリプト.

audio/manifest.json の各セグメント尺に合わせて、以下の 7 シーンを連続自動操作・録画する:
  01_before_same_color     : Thread dynamic で Main thread が全部同じ色に見える課題
  02_open_global_settings  : 起動画面スパナ → Global settings → Source location dynamic へ切替
  03_after_colored_overview: 色分けされた Main thread と上段の GPU 行の全体像
  04_zoom_steady_state     : 10.5s〜14.3s の定常レンダリング区間へマウスホイールで拡大
  05_compare_gpu_and_cpu   : Options（Draw GPU zones 確認）→ GPU 行と CPU 完了待ちの上下比較
  06_find_zone             : Find zone で waitUntilDone を入力・検索して強調表示
  07_statistics_summary    : Statistics で処理時間の重いゾーン一覧を確認

実行中の約 65 秒間は Tracy.exe が前面に表示され、マウス・キーボードが自動で動くため、
完了メッセージが出るまでマウスとキーボードに触れずに待つこと。
"""

from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import json
import os
import re
import subprocess
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageGrab

BASE_DIR = Path(__file__).resolve().parent
MANIFEST_PATH = BASE_DIR / "audio" / "manifest.json"
RAW_DIR = BASE_DIR / "raw"
DEBUG_DIR = BASE_DIR / "debug_frames"
RAW_DIR.mkdir(parents=True, exist_ok=True)
DEBUG_DIR.mkdir(parents=True, exist_ok=True)

TRACY_EXE = r"C:\isaacsim-6.2.0\extscache\omni.kit.profiler.tracy-1.2.1+wx64\bin\Tracy.exe"
TRACE_FILE = r"C:\isaacsim-6.2.0\tracy_demo\multi_camera_gpu.tracy"
FFMPEG_EXE = os.environ.get("FFMPEG_EXE", r"C:\Users\TaskM\.pixi\bin\ffmpeg.exe")
TRACY_INI = Path(os.environ["APPDATA"]) / "tracy" / "tracy.ini"

# scout_tracy_coords.py で実測した固定ウィンドウ位置・サイズ
WIN_X, WIN_Y, WIN_W, WIN_H = 80, 50, 1600, 900
# Windows の透明影枠（左右各 8px・下 7px）を除いたクリーンな録画領域（偶数サイズ）
CROP_X, CROP_Y, CROP_W, CROP_H = WIN_X + 8, WIN_Y + 1, 1584, 892
FPS = 30
SEG_PAD_SEC = 0.65

user32 = ctypes.windll.user32
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)
except Exception:
    user32.SetProcessDPIAware()

# Win32 SendInput 構造体定義（マウス移動・クリック・ホイール・キーボード入力）
INPUT_MOUSE = 0
INPUT_KEYBOARD = 1
MOUSEEVENTF_LEFTDOWN = 0x0002
MOUSEEVENTF_LEFTUP = 0x0004
MOUSEEVENTF_WHEEL = 0x0800
KEYEVENTF_KEYUP = 0x0002
KEYEVENTF_UNICODE = 0x0004
VK_RETURN = 0x0D
VK_ESCAPE = 0x1B


class MOUSEINPUT(ctypes.Structure):
    _fields_ = [
        ("dx", wt.LONG),
        ("dy", wt.LONG),
        ("mouseData", wt.DWORD),
        ("dwFlags", wt.DWORD),
        ("time", wt.DWORD),
        ("dwExtraInfo", ctypes.c_void_p),
    ]


class KEYBDINPUT(ctypes.Structure):
    _fields_ = [
        ("wVk", wt.WORD),
        ("wScan", wt.WORD),
        ("dwFlags", wt.DWORD),
        ("time", wt.DWORD),
        ("dwExtraInfo", ctypes.c_void_p),
    ]


class _INPUT_UNION(ctypes.Union):
    _fields_ = [("mi", MOUSEINPUT), ("ki", KEYBDINPUT)]


class INPUT(ctypes.Structure):
    _fields_ = [("type", wt.DWORD), ("u", _INPUT_UNION)]


def _send_inputs(*inputs: INPUT) -> None:
    arr = (INPUT * len(inputs))(*inputs)
    user32.SendInput(len(inputs), ctypes.byref(arr), ctypes.sizeof(INPUT))


def get_cursor_pos() -> tuple[int, int]:
    pt = wt.POINT()
    user32.GetCursorPos(ctypes.byref(pt))
    return pt.x, pt.y


def move_smooth(rx: int, ry: int, duration: float = 0.55) -> None:
    """ウィンドウ相対座標 (rx, ry) へ三次イージングで滑らかにカーソルを移動する."""
    tx, ty = WIN_X + rx, WIN_Y + ry
    sx, sy = get_cursor_pos()
    steps = max(1, int(duration * 60))
    for i in range(1, steps + 1):
        t = i / steps
        # 三次 ease-in-out で人間らしい加減速を付ける
        e = 3 * t * t - 2 * t * t * t
        nx = int(round(sx + (tx - sx) * e))
        ny = int(round(sy + (ty - sy) * e))
        user32.SetCursorPos(nx, ny)
        time.sleep(duration / steps)


def left_click(rx: int | None = None, ry: int | None = None, move_dur: float = 0.5) -> None:
    if rx is not None and ry is not None:
        move_smooth(rx, ry, duration=move_dur)
        time.sleep(0.08)
    down = INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, 0, MOUSEEVENTF_LEFTDOWN, 0, None)))
    up = INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, 0, MOUSEEVENTF_LEFTUP, 0, None)))
    _send_inputs(down)
    time.sleep(0.04)
    _send_inputs(up)


def wheel_scroll(delta: int) -> None:
    """正の値で上スクロール（拡大）、負の値で下スクロール（縮小）を送る."""
    ev = INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, delta & 0xFFFFFFFF, MOUSEEVENTF_WHEEL, 0, None)))
    _send_inputs(ev)


def send_vk(vk: int) -> None:
    down = INPUT(type=INPUT_KEYBOARD, u=_INPUT_UNION(ki=KEYBDINPUT(vk, 0, 0, 0, None)))
    up = INPUT(type=INPUT_KEYBOARD, u=_INPUT_UNION(ki=KEYBDINPUT(vk, 0, KEYEVENTF_KEYUP, 0, None)))
    _send_inputs(down)
    time.sleep(0.03)
    _send_inputs(up)


def type_text(text: str, char_delay: float = 0.065) -> None:
    """Unicode 文字を 1 文字ずつ送信し、入力している様子が動画で見えるようにする."""
    for ch in text:
        code = ord(ch)
        down = INPUT(type=INPUT_KEYBOARD, u=_INPUT_UNION(ki=KEYBDINPUT(0, code, KEYEVENTF_UNICODE, 0, None)))
        up = INPUT(type=INPUT_KEYBOARD, u=_INPUT_UNION(ki=KEYBDINPUT(0, code, KEYEVENTF_UNICODE | KEYEVENTF_KEYUP, 0, None)))
        _send_inputs(down)
        time.sleep(0.02)
        _send_inputs(up)
        time.sleep(char_delay)


def grab_window_arr() -> np.ndarray:
    """現在の Tracy ウィンドウ全体（1600x900）を NumPy RGB 配列として取得する."""
    img = ImageGrab.grab(bbox=(WIN_X, WIN_Y, WIN_X + WIN_W, WIN_Y + WIN_H))
    return np.array(img.convert("RGB"))


def save_debug(name: str, arr: np.ndarray | None = None) -> np.ndarray:
    if arr is None:
        arr = grab_window_arr()
    Image.fromarray(arr).save(DEBUG_DIR / f"{name}.png")
    return arr


def find_diff_bbox(before: np.ndarray, after: np.ndarray, threshold: int = 18) -> tuple[int, int, int, int] | None:
    """クリック前後の差分から新しく開いた ImGui ポップアップのウィンドウ相対矩形を検出する."""
    diff = np.abs(after.astype(np.int16) - before.astype(np.int16)).max(axis=2)
    mask = diff > threshold
    # カーソル自体の小さな差分を除外するため、行・列の有効ピクセル数が 30 以上の範囲を取る
    ys = np.where(mask.sum(axis=1) > 30)[0]
    xs = np.where(mask.sum(axis=0) > 30)[0]
    if len(xs) == 0 or len(ys) == 0:
        return None
    return int(xs[0]), int(ys[0]), int(xs[-1]), int(ys[-1])


def find_window_by_pid(pid: int, timeout: float = 12.0) -> int:
    t0 = time.time()
    found: list[int] = []
    enum_proc = ctypes.WINFUNCTYPE(ctypes.c_bool, wt.HWND, wt.LPARAM)

    def _cb(hwnd: int, _lparam: int) -> bool:
        if not user32.IsWindowVisible(hwnd):
            return True
        proc_id = wt.DWORD()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(proc_id))
        if proc_id.value == pid:
            rect = wt.RECT()
            user32.GetWindowRect(hwnd, ctypes.byref(rect))
            if (rect.right - rect.left) > 300 and (rect.bottom - rect.top) > 200:
                found.append(hwnd)
                return False
        return True

    while time.time() - t0 < timeout:
        found.clear()
        user32.EnumWindows(enum_proc(_cb), 0)
        if found:
            return found[0]
        time.sleep(0.2)
    raise RuntimeError(f"Tracy.exe (pid={pid}) のウィンドウが見つかりませんでした。")


def launch_tracy(trace_path: str | None, wait_sec: float) -> tuple[subprocess.Popen, int]:
    cmd = [TRACY_EXE] if trace_path is None else [TRACY_EXE, trace_path]
    proc = subprocess.Popen(cmd)
    hwnd = find_window_by_pid(proc.pid)
    user32.ShowWindow(hwnd, 9)
    user32.MoveWindow(hwnd, WIN_X, WIN_Y, WIN_W, WIN_H, True)
    user32.SetForegroundWindow(hwnd)
    time.sleep(wait_sec)
    user32.SetForegroundWindow(hwnd)
    return proc, hwnd


def close_tracy(proc: subprocess.Popen) -> None:
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
    time.sleep(0.4)


def set_dynamic_colors(value: int) -> None:
    if not TRACY_INI.is_file():
        return
    text = TRACY_INI.read_text(encoding="utf-8")
    if re.search(r"^dynamicColors\s*=\s*\d+", text, flags=re.MULTILINE):
        text = re.sub(r"^dynamicColors\s*=\s*\d+", f"dynamicColors = {value}", text, flags=re.MULTILINE)
    else:
        text += f"\n[timeline]\ndynamicColors = {value}\n"
    TRACY_INI.write_text(text, encoding="utf-8")


class SegmentRecorder:
    """1 セグメント分の ffmpeg gdigrab 録画を管理するコンテキストマネージャ."""

    def __init__(self, seg_id: str) -> None:
        self.seg_id = seg_id
        self.out_path = RAW_DIR / f"{seg_id}.mp4"
        self.proc: subprocess.Popen | None = None
        self.t_start = 0.0

    def __enter__(self) -> SegmentRecorder:
        cmd = [
            FFMPEG_EXE,
            "-y",
            "-f",
            "gdigrab",
            "-framerate",
            str(FPS),
            "-draw_mouse",
            "1",
            "-offset_x",
            str(CROP_X),
            "-offset_y",
            str(CROP_Y),
            "-video_size",
            f"{CROP_W}x{CROP_H}",
            "-i",
            "desktop",
            "-c:v",
            "libx264",
            "-preset",
            "ultrafast",
            "-crf",
            "16",
            "-pix_fmt",
            "yuv420p",
            str(self.out_path),
        ]
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        time.sleep(0.35)  # gdigrab がフレーム取得を開始するまで少し待つ
        self.t_start = time.perf_counter()
        print(f"[REC START] {self.seg_id}")
        return self

    def wait_until(self, target_sec: float) -> None:
        rem = target_sec - (time.perf_counter() - self.t_start)
        if rem > 0:
            time.sleep(rem)

    def __exit__(self, *_exc) -> None:
        if self.proc is not None:
            try:
                if self.proc.stdin is not None:
                    self.proc.stdin.write(b"q\n")
                    self.proc.stdin.flush()
            except Exception:
                pass
            try:
                self.proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
        dur = time.perf_counter() - self.t_start
        size_kb = self.out_path.stat().st_size / 1024 if self.out_path.is_file() else 0
        print(f"[REC DONE ] {self.seg_id}: {dur:.2f}s ({size_kb:.0f} KB)")


def main() -> int:
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    dur_map = {m["id"]: float(m["duration_sec"]) + SEG_PAD_SEC for m in manifest}
    record_meta: dict[str, dict] = {}

    print("============================================================")
    print("Tracy.exe の実画面自動操作＋録画を 3 秒後に開始します。")
    print("完了まで（約 70 秒）マウスとキーボードを触らずにお待ちください。")
    print("============================================================")
    time.sleep(3.0)

    # ------------------------------------------------------------------
    # Segment 01: Before (Thread dynamic: Main thread が全部紫系)
    # ------------------------------------------------------------------
    set_dynamic_colors(1)
    p1, _ = launch_tracy(TRACE_FILE, wait_sec=2.6)
    try:
        move_smooth(200, 350, duration=0.1)
        with SegmentRecorder("01_before_same_color") as rec:
            rec.wait_until(1.2)
            move_smooth(520, 340, duration=1.8)
            rec.wait_until(4.0)
            move_smooth(1050, 340, duration=1.8)
            rec.wait_until(dur_map["01_before_same_color"])
    finally:
        close_tracy(p1)

    # ------------------------------------------------------------------
    # Segment 02: Welcome → スパナ (331, 129) → Global settings → Source location dynamic
    # ------------------------------------------------------------------
    set_dynamic_colors(1)
    p2, _ = launch_tracy(None, wait_sec=1.8)
    try:
        move_smooth(200, 200, duration=0.1)
        with SegmentRecorder("02_open_global_settings") as rec:
            rec.wait_until(0.8)
            before_about = grab_window_arr()
            left_click(331, 129, move_dur=0.7)
            time.sleep(0.55)
            after_about = save_debug("02a_about_open")
            about_box = find_diff_bbox(before_about, after_about)
            print(f"  [02] about_box={about_box}")

            gs_clicked = False
            radio_clicked = False
            if about_box is not None:
                ax1, ay1, ax2, ay2 = about_box
                # Global settings は About ウィンドウ最下部のヘッダバーにある
                gs_x = (ax1 + ax2) // 2
                gs_y = ay2 - 20
                before_gs = after_about
                left_click(gs_x, gs_y, move_dur=0.7)
                gs_clicked = True
                time.sleep(0.55)
                after_gs = save_debug("02b_global_settings_expanded")
                gs_box = find_diff_bbox(before_gs, after_gs)
                print(f"  [02] gs_box={gs_box}")

                # 展開された Global settings 内からアクティブなラジオボタン（Thread dynamic）の青丸を探す
                search_x1 = ax1 + 6
                search_x2 = min(WIN_W, ax1 + 60)
                search_y1 = ay2 - 10
                search_y2 = min(WIN_H, (gs_box[3] if gs_box else ay2 + 340))
                region = after_gs[search_y1:search_y2, search_x1:search_x2]
                # ImGui のラジオボタン選択中ドットは明るい青（B > 180 かつ B - R > 60）
                blue_mask = (region[:, :, 2] > 180) & ((region[:, :, 2].astype(int) - region[:, :, 0].astype(int)) > 60)
                # 下側半分（Zone colors 付近）にあるアクティブ青丸（Thread dynamic）を特定する
                half_y = region.shape[0] // 3
                sub_ys, sub_xs = np.where(blue_mask[half_y:, :])
                if len(sub_ys) > 0:
                    # 縦方向に連結する最初の塊（= Thread dynamic の青丸）の中心を取る
                    cy_local = int(np.median(sub_ys[:40])) + half_y
                    cx_local = int(np.median(sub_xs[:40]))
                    # Source location dynamic は Thread dynamic のちょうど 1 行下（約 +23px）
                    src_dyn_x = search_x1 + cx_local + 40
                    src_dyn_y = search_y1 + cy_local + 23
                    print(f"  [02] found Thread dynamic dot at ({search_x1+cx_local}, {search_y1+cy_local}) -> clicking Source location dynamic ({src_dyn_x}, {src_dyn_y})")
                    left_click(src_dyn_x, src_dyn_y, move_dur=0.75)
                    radio_clicked = True
                    time.sleep(0.4)
                    save_debug("02c_after_source_dynamic_click")
            record_meta["02_open_global_settings"] = {
                "about_box": about_box,
                "gs_clicked": gs_clicked,
                "radio_clicked": radio_clicked,
            }
            rec.wait_until(dur_map["02_open_global_settings"])
    finally:
        close_tracy(p2)

    # 念のため確実に dynamicColors = 2 が反映されているか確認する
    ini_after = TRACY_INI.read_text(encoding="utf-8") if TRACY_INI.is_file() else ""
    print(f"  [02] tracy.ini dynamicColors line: {[l for l in ini_after.splitlines() if 'dynamicColors' in l]}")
    if "dynamicColors = 2" not in ini_after:
        set_dynamic_colors(2)

    # ------------------------------------------------------------------
    # Segments 03〜07: Source location dynamic で開いたトレース上を連続操作
    # ------------------------------------------------------------------
    p3, _ = launch_tracy(TRACE_FILE, wait_sec=2.6)
    try:
        # Segment 03: 色分けされた Main thread と上段 GPU 行の全体像
        move_smooth(260, 320, duration=0.1)
        with SegmentRecorder("03_after_colored_overview") as rec:
            rec.wait_until(1.2)
            move_smooth(720, 320, duration=1.6)
            rec.wait_until(3.8)
            move_smooth(1340, 225, duration=1.6)
            save_debug("03_overview")
            rec.wait_until(dur_map["03_after_colored_overview"])

        # Segment 04: 後半 10.5s〜14.3s の定常レンダリング区間へマウスホイール拡大
        with SegmentRecorder("04_zoom_steady_state") as rec:
            move_smooth(1340, 265, duration=0.7)
            time.sleep(0.25)
            # 18 段階に分けて滑らかに拡大し、GPU ブロックと Main thread フレームを見やすく広げる
            for _ in range(18):
                wheel_scroll(120)
                time.sleep(0.16)
            time.sleep(0.35)
            save_debug("04_zoomed")
            # 拡大後の GPU 行から Main thread へ視線を誘導する
            move_smooth(920, 225, duration=0.9)
            rec.wait_until(dur_map["04_zoom_steady_state"])

        # Segment 05: Options → Draw GPU zones 確認 → GPU 行と Main thread の上下比較
        with SegmentRecorder("05_compare_gpu_and_cpu") as rec:
            left_click(81, 46, move_dur=0.75)
            time.sleep(0.45)
            save_debug("05a_options_open")
            # Draw GPU zones 付近へカーソルを置いて 3.5 秒見せる
            move_smooth(115, 290, duration=0.7)
            rec.wait_until(4.8)
            # Options を閉じる
            left_click(81, 46, move_dur=0.45)
            time.sleep(0.3)
            # 上段の GPU 行（RTX 描画ブロック）をホバーして見せる
            move_smooth(820, 225, duration=0.8)
            time.sleep(2.2)
            save_debug("05b_hover_gpu")
            # 同じ時刻軸のまま真下の Main thread（waitUntilDone 付近）へ降りて比較を見せる
            move_smooth(820, 360, duration=0.9)
            save_debug("05c_hover_cpu")
            rec.wait_until(dur_map["05_compare_gpu_and_cpu"])

        # Segment 06: Find zone で waitUntilDone を入力・検索して強調表示
        with SegmentRecorder("06_find_zone") as rec:
            before_fz = grab_window_arr()
            left_click(250, 46, move_dur=0.7)
            time.sleep(0.45)
            after_fz = save_debug("06a_find_zone_open")
            fz_box = find_diff_bbox(before_fz, after_fz)
            print(f"  [06] fz_box={fz_box}")
            if fz_box is not None:
                fx1, fy1, fx2, fy2 = fz_box
                # Find zone ウィンドウ上部のテキスト入力欄をクリックして確実にフォーカスする
                left_click(fx1 + 120, fy1 + 42, move_dur=0.55)
                time.sleep(0.2)
            type_text("waitUntilDone", char_delay=0.06)
            time.sleep(0.15)
            send_vk(VK_RETURN)
            time.sleep(0.6)
            save_debug("06b_find_zone_results")
            record_meta["06_find_zone"] = {"fz_box": fz_box}
            rec.wait_until(dur_map["06_find_zone"] - 0.6)
            # Find zone を閉じて次の Statistics へ備える
            left_click(250, 46, move_dur=0.45)
            rec.wait_until(dur_map["06_find_zone"])

        # Segment 07: Statistics で処理時間の重いゾーン一覧を確認する
        with SegmentRecorder("07_statistics_summary") as rec:
            left_click(342, 46, move_dur=0.7)
            time.sleep(0.55)
            save_debug("07_statistics_open")
            move_smooth(520, 260, duration=1.4)
            rec.wait_until(4.8)
            move_smooth(520, 380, duration=1.4)
            rec.wait_until(dur_map["07_statistics_summary"])
    finally:
        close_tracy(p3)

    (RAW_DIR / "record_meta.json").write_text(json.dumps(record_meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n全 7 セグメントの録画が完了しました！出力先: {RAW_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
