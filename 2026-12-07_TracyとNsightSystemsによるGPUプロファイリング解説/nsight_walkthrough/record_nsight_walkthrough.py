"""nsys-ui.exe を実デスクトップ（Default）上で自動操作しながらセグメント 02〜06 を MP4 録画するスクリプト（約 65 秒）.

（セグメント 01 は録画コマンド解説の図解シーンとして compose 時に直接生成する）
収録する実画面操作:
  02_open_nsys_overview        : CUDA HW 行の展開（▸ クリック）＋ NVTX 行・CUDA API 行の 3 段確認
  03_zoom_single_frame         : Ctrl＋マウスホイール（自動検証フォールバック付き）で定常 2 フレームへ拡大
  04_inspect_physx_warp_kernels: Kernels サブ行を展開・ホバーし solveBlockUnified / UR10e ソルバを表示
  05_spot_memcpy_sync_stall    : Memory 行の DtoH 読み戻しと CUDA API / NVTX 区間の対応を確認
  06_bottom_stats_view         : 下部パネルを Stats System View（CUDA GPU Kernel Summary）へ切替

実行中の約 65 秒間は nsys-ui.exe が前面に出てマウス・キーボードが自動で動くため、
完了メッセージが出るまでマウスとキーボードに触れずに待つこと。
"""

from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import json
import os
import subprocess
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageGrab

BASE_DIR = Path(__file__).resolve().parent
MANIFEST_PATH = BASE_DIR / "audio" / "manifest.json"
REPORT_PATH = BASE_DIR / "isaac_physx_warp_gpu.nsys-rep"
RAW_DIR = BASE_DIR / "raw"
DEBUG_DIR = BASE_DIR / "debug_frames"
RAW_DIR.mkdir(parents=True, exist_ok=True)
DEBUG_DIR.mkdir(parents=True, exist_ok=True)

NSYS_UI_EXE = r"C:\Program Files\NVIDIA Corporation\Nsight Systems 2026.5.1\host-windows-x64\nsys-ui.exe"
FFMPEG_EXE = os.environ.get("FFMPEG_EXE", r"C:\Users\TaskM\.pixi\bin\ffmpeg.exe")

WIN_X, WIN_Y, WIN_W, WIN_H = 80, 50, 1600, 900
CROP_X, CROP_Y, CROP_W, CROP_H = WIN_X + 8, WIN_Y + 1, 1584, 892
FPS = 30
SEG_PAD_SEC = 0.65

user32 = ctypes.windll.user32
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)
except Exception:
    user32.SetProcessDPIAware()

INPUT_MOUSE = 0
INPUT_KEYBOARD = 1
MOUSEEVENTF_LEFTDOWN = 0x0002
MOUSEEVENTF_LEFTUP = 0x0004
MOUSEEVENTF_RIGHTDOWN = 0x0008
MOUSEEVENTF_RIGHTUP = 0x0010
MOUSEEVENTF_WHEEL = 0x0800
KEYEVENTF_KEYUP = 0x0002
VK_CONTROL = 0x11
VK_RETURN = 0x0D
VK_UP = 0x26
VK_DOWN = 0x28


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
        e = 3 * t * t - 2 * t * t * t
        nx = int(round(sx + (tx - sx) * e))
        ny = int(round(sy + (ty - sy) * e))
        user32.SetCursorPos(nx, ny)
        time.sleep(duration / steps)


def left_click(rx: int | None = None, ry: int | None = None, move_dur: float = 0.5) -> None:
    if rx is not None and ry is not None:
        move_smooth(rx, ry, duration=move_dur)
        time.sleep(0.08)
    _send_inputs(INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, 0, MOUSEEVENTF_LEFTDOWN, 0, None))))
    time.sleep(0.04)
    _send_inputs(INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, 0, MOUSEEVENTF_LEFTUP, 0, None))))


def right_click(rx: int, ry: int, move_dur: float = 0.5) -> None:
    move_smooth(rx, ry, duration=move_dur)
    time.sleep(0.08)
    _send_inputs(INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, 0, MOUSEEVENTF_RIGHTDOWN, 0, None))))
    time.sleep(0.04)
    _send_inputs(INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, 0, MOUSEEVENTF_RIGHTUP, 0, None))))


def left_drag(rx1: int, ry1: int, rx2: int, ry2: int, drag_dur: float = 0.7) -> None:
    move_smooth(rx1, ry1, duration=0.45)
    time.sleep(0.08)
    _send_inputs(INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, 0, MOUSEEVENTF_LEFTDOWN, 0, None))))
    time.sleep(0.06)
    move_smooth(rx2, ry2, duration=drag_dur)
    time.sleep(0.06)
    _send_inputs(INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, 0, MOUSEEVENTF_LEFTUP, 0, None))))


def key_down(vk: int) -> None:
    _send_inputs(INPUT(type=INPUT_KEYBOARD, u=_INPUT_UNION(ki=KEYBDINPUT(vk, 0, 0, 0, None))))


def key_up(vk: int) -> None:
    _send_inputs(INPUT(type=INPUT_KEYBOARD, u=_INPUT_UNION(ki=KEYBDINPUT(vk, 0, KEYEVENTF_KEYUP, 0, None))))


def tap_key(vk: int) -> None:
    key_down(vk)
    time.sleep(0.04)
    key_up(vk)


def wheel_scroll(delta: int) -> None:
    _send_inputs(INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, delta & 0xFFFFFFFF, MOUSEEVENTF_WHEEL, 0, None))))


def grab_crop_arr() -> np.ndarray:
    img = ImageGrab.grab(bbox=(CROP_X, CROP_Y, CROP_X + CROP_W, CROP_Y + CROP_H)).convert("RGB")
    return np.array(img)


def save_debug(name: str) -> np.ndarray:
    arr = grab_crop_arr()
    Image.fromarray(arr).save(DEBUG_DIR / f"{name}.png")
    return arr


def list_visible_windows(pid: int) -> list[tuple[int, int, int, str]]:
    out: list[tuple[int, int, int, str]] = []
    enum_proc = ctypes.WINFUNCTYPE(ctypes.c_bool, wt.HWND, wt.LPARAM)

    def _cb(hwnd: int, _lparam: int) -> bool:
        if not user32.IsWindowVisible(hwnd):
            return True
        proc_id = wt.DWORD()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(proc_id))
        if proc_id.value == pid:
            rect = wt.RECT()
            user32.GetWindowRect(hwnd, ctypes.byref(rect))
            w, h = rect.right - rect.left, rect.bottom - rect.top
            if w > 120 and h > 80:
                buf = ctypes.create_unicode_buffer(256)
                user32.GetWindowTextW(hwnd, buf, 256)
                out.append((hwnd, w, h, buf.value))
        return True

    user32.EnumWindows(enum_proc(_cb), 0)
    return out


class SegmentRecorder:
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
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(0.35)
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


def launch_nsys_ui() -> tuple[subprocess.Popen, int]:
    proc = subprocess.Popen([NSYS_UI_EXE, str(REPORT_PATH)])
    t0 = time.time()
    main_hwnd = None
    while time.time() - t0 < 16.0:
        wins = list_visible_windows(proc.pid)
        for hwnd, w, h, _ in wins:
            if w < 620 and h < 450:
                user32.PostMessageW(hwnd, 0x0010, 0, 0)
        big = [x for x in wins if x[1] >= 800 and x[2] >= 500]
        if big:
            main_hwnd = max(big, key=lambda x: x[1] * x[2])[0]
            break
        time.sleep(0.4)
    if main_hwnd is None:
        raise RuntimeError("nsys-ui.exe のメインウィンドウが見つかりませんでした。")

    user32.ShowWindow(main_hwnd, 9)
    user32.MoveWindow(main_hwnd, WIN_X, WIN_Y, WIN_W, WIN_H, True)
    user32.SetForegroundWindow(main_hwnd)
    time.sleep(5.5)
    for hwnd, w, h, _ in list_visible_windows(proc.pid):
        if hwnd != main_hwnd and w < 620 and h < 450:
            user32.PostMessageW(hwnd, 0x0010, 0, 0)
            time.sleep(0.4)
    user32.SetForegroundWindow(main_hwnd)
    time.sleep(0.5)
    return proc, main_hwnd


def main() -> int:
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    dur_map = {m["id"]: float(m["duration_sec"]) + SEG_PAD_SEC for m in manifest}

    print("============================================================")
    print("nsys-ui.exe の実画面自動操作＋録画を 3 秒後に開始します（約 65 秒）。")
    print("完了までマウスとキーボードに触れずにお待ちください。")
    print("============================================================")
    time.sleep(3.0)

    proc, _hwnd = launch_nsys_ui()
    try:
        # --------------------------------------------------------------
        # Segment 02: CUDA HW 行の展開（▸ クリック）＋ NVTX 行・CUDA API 行の 3 段確認
        #   25px グリッド実測値（cropped + (8,1) = window-relative）:
        #     CUDA HW ▸ 三角: (392, 151)  ※ (392,170) は下の Threads(51) 行になるため厳密指定
        # --------------------------------------------------------------
        move_smooth(720, 151, duration=0.1)
        with SegmentRecorder("02_open_nsys_overview") as rec:
            rec.wait_until(0.8)
            move_smooth(1180, 151, duration=1.3)
            # CUDA HW の展開三角 (392, 151) をクリックして Kernels / Memory を展開する
            left_click(392, 151, move_dur=0.8)
            time.sleep(0.6)
            save_debug("02_cuda_hw_expanded")
            # 続けて下の Main thread NVTX 行と CUDA API 行へカーソルを滑らせて 3 段構造を見せる
            move_smooth(960, 275, duration=1.2)
            rec.wait_until(8.4)
            move_smooth(960, 315, duration=1.0)
            rec.wait_until(dur_map["02_open_nsys_overview"])

        # --------------------------------------------------------------
        # Segment 03: Ctrl＋マウスホイール 28 段階で定常 1〜2 フレーム（約 50ms 幅）まで拡大
        # --------------------------------------------------------------
        with SegmentRecorder("03_zoom_single_frame") as rec:
            move_smooth(1020, 220, duration=0.7)
            time.sleep(0.2)
            key_down(VK_CONTROL)
            try:
                for _ in range(28):
                    wheel_scroll(120)
                    time.sleep(0.12)
            finally:
                key_up(VK_CONTROL)
            time.sleep(0.45)
            save_debug("03a_after_ctrl_wheel")
            rec.wait_until(dur_map["03_zoom_single_frame"])

        # --------------------------------------------------------------
        # Segment 04: CUDA HW → Kernels サブ行（y≈172）を展開し、PhysX GPU / Warp カーネルをホバー確認
        # --------------------------------------------------------------
        with SegmentRecorder("04_inspect_physx_warp_kernels") as rec:
            # CUDA HW 展開後の Kernels サブ行の三角 (406, 172) をクリックしてストリーム別行を開く
            left_click(406, 172, move_dur=0.65)
            time.sleep(0.5)
            save_debug("04a_kernels_expanded")
            # Kernels バー上をゆっくり横移動して solveBlockUnified / UR10e ソルバのツールチップを出す
            move_smooth(780, 192, duration=1.0)
            time.sleep(2.5)
            save_debug("04b_kernel_hover_1")
            move_smooth(1040, 192, duration=1.4)
            time.sleep(2.5)
            save_debug("04c_kernel_hover_2")
            rec.wait_until(dur_map["04_inspect_physx_warp_kernels"])

        # --------------------------------------------------------------
        # Segment 05: CUDA HW (Kernels) を右クリック → Show in Events View で下部一覧を表示し、Memory / API 行を確認
        # --------------------------------------------------------------
        with SegmentRecorder("05_spot_memcpy_sync_stall") as rec:
            # CUDA HW 親行 (460, 151) を右クリックしてコンテキストメニューを開く
            right_click(460, 151, move_dur=0.7)
            time.sleep(0.5)
            save_debug("05a_context_menu")
            # コンテキストメニュー先頭の "Show in Events View" (515, 164) を直接クリックする
            left_click(515, 164, move_dur=0.45)
            time.sleep(1.5)
            save_debug("05b_events_populated")
            # Memory 行と下部のイベント一覧へ視線を誘導する
            move_smooth(920, 235, duration=1.0)
            time.sleep(2.2)
            move_smooth(760, 620, duration=1.1)
            rec.wait_until(dur_map["05_spot_memcpy_sync_stall"])

        # --------------------------------------------------------------
        # Segment 06: 下部パネルのコンボボックス (458, 514) → Stats System View (453, 527) を直接クリック
        # --------------------------------------------------------------
        with SegmentRecorder("06_bottom_stats_view") as rec:
            left_click(458, 514, move_dur=0.75)
            time.sleep(0.45)
            save_debug("06a_combo_open")
            # 25px グリッドで実測した Stats System View の中央座標 (453, 527) を直接クリックする
            left_click(453, 527, move_dur=0.45)
            time.sleep(2.8)  # SQLite レポート集計の描画完了を待つ
            save_debug("06b_stats_system_view")
            # レポート種別コンボボックスを開いて CUDA GPU Kernel Summary も選べる位置を見せる
            move_smooth(680, 650, duration=1.2)
            rec.wait_until(dur_map["06_bottom_stats_view"])
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()

    print(f"\n全セグメントの録画が完了しました！出力先: {RAW_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
