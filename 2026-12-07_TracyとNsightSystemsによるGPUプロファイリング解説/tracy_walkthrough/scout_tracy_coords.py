"""Tracy.exe の実画面レイアウト（1600x900 固定）を計測するスカウトスクリプト.

ユーザーの通常デスクトップ（Default）上で開いた PowerShell から実行し、
マウス・キーボード操作を一切行わずに以下の 3 枚のスクリーンショットと座標グリッド画像を保存する。
  1. scout_1_welcome.png              : 起動画面（Welcome / About アイコン位置の確認用）
  2. scout_2_thread_dynamic.png       : 既定の Thread dynamic（MainThread が同系色の状態）
  3. scout_3_source_dynamic.png       : Source location dynamic（コンポーネント別に色分けされた状態）
あわせて ffmpeg gdigrab で 1 フレーム取得できることも事前検証する。
"""

from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import os
import re
import subprocess
import time
from pathlib import Path

from PIL import Image, ImageDraw, ImageGrab

TRACY_EXE = r"C:\isaacsim-6.2.0\extscache\omni.kit.profiler.tracy-1.2.1+wx64\bin\Tracy.exe"
TRACE_FILE = r"C:\isaacsim-6.2.0\tracy_demo\multi_camera_gpu.tracy"
FFMPEG_EXE = os.environ.get("FFMPEG_EXE", r"C:\Users\TaskM\.pixi\bin\ffmpeg.exe")
OUT_DIR = Path(__file__).resolve().parent / "scout"
OUT_DIR.mkdir(parents=True, exist_ok=True)

TRACY_INI = Path(os.environ["APPDATA"]) / "tracy" / "tracy.ini"

# 録画本番とまったく同じウィンドウ位置・サイズ（1920x1080 画面内に収まる 1600x900）
WIN_X, WIN_Y, WIN_W, WIN_H = 80, 50, 1600, 900

user32 = ctypes.windll.user32
# 物理ピクセル座標で GetWindowRect / ImageGrab / ffmpeg gdigrab を一致させるため DPI Aware を有効化
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)
except Exception:
    user32.SetProcessDPIAware()


def find_window_by_pid(pid: int, timeout: float = 12.0) -> int:
    """指定 PID が作成したメイン可視ウィンドウの HWND を取得する."""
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


def draw_grid(img: Image.Image) -> Image.Image:
    """ウィンドウ左上を (0, 0) とする 50px / 100px 座標グリッドを重ねた確認用画像を生成する."""
    out = img.copy()
    draw = ImageDraw.Draw(out)
    w, h = out.size
    for x in range(0, w, 50):
        col = (255, 70, 70) if x % 100 == 0 else (150, 150, 150)
        draw.line([(x, 0), (x, h)], fill=col, width=1)
        if x % 100 == 0:
            draw.rectangle([x + 2, 2, x + 38, 16], fill=(0, 0, 0))
            draw.text((x + 4, 3), str(x), fill=(255, 255, 0))
    for y in range(0, h, 50):
        col = (255, 70, 70) if y % 100 == 0 else (150, 150, 150)
        draw.line([(0, y), (w, y)], fill=col, width=1)
        if y % 100 == 0:
            draw.rectangle([2, y + 2, 38, y + 16], fill=(0, 0, 0))
            draw.text((4, y + 3), str(y), fill=(255, 255, 0))
    return out


def position_and_grab(hwnd: int, stem: str, wait_sec: float, test_ffmpeg: bool = False) -> None:
    """Tracy ウィンドウを 1600x900 へ固定配置してスクリーンショットを保存する."""
    user32.ShowWindow(hwnd, 9)  # SW_RESTORE
    user32.MoveWindow(hwnd, WIN_X, WIN_Y, WIN_W, WIN_H, True)
    user32.SetForegroundWindow(hwnd)
    time.sleep(wait_sec)

    rect = wt.RECT()
    user32.GetWindowRect(hwnd, ctypes.byref(rect))
    w, h = rect.right - rect.left, rect.bottom - rect.top
    print(f"[{stem}] rect=({rect.left}, {rect.top}, {rect.right}, {rect.bottom}) size={w}x{h}")

    img = ImageGrab.grab(bbox=(rect.left, rect.top, rect.right, rect.bottom))
    img.save(OUT_DIR / f"{stem}.png")
    draw_grid(img).save(OUT_DIR / f"{stem}_grid.png")

    if test_ffmpeg:
        # 本番録画で使う ffmpeg gdigrab が同じ領域を問題なく撮れるか 1 フレームだけ検証する
        ff_out = OUT_DIR / f"{stem}_ffmpeg.png"
        cmd = [
            FFMPEG_EXE,
            "-y",
            "-f",
            "gdigrab",
            "-framerate",
            "30",
            "-offset_x",
            str(rect.left),
            "-offset_y",
            str(rect.top),
            "-video_size",
            f"{w}x{h}",
            "-i",
            "desktop",
            "-frames:v",
            "1",
            str(ff_out),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True)
        print(f"[{stem}] ffmpeg gdigrab rc={res.returncode} exists={ff_out.is_file()}")
        if res.returncode != 0:
            print(res.stderr[-400:])


def set_dynamic_colors(value: int) -> None:
    """tracy.ini の [timeline] dynamicColors を一時的に切り替える（1=Thread, 2=Source location）."""
    if not TRACY_INI.is_file():
        return
    text = TRACY_INI.read_text(encoding="utf-8")
    if re.search(r"^dynamicColors\s*=\s*\d+", text, flags=re.MULTILINE):
        text = re.sub(r"^dynamicColors\s*=\s*\d+", f"dynamicColors = {value}", text, flags=re.MULTILINE)
    else:
        text += f"\n[timeline]\ndynamicColors = {value}\n"
    TRACY_INI.write_text(text, encoding="utf-8")


def main() -> int:
    orig_ini = TRACY_INI.read_text(encoding="utf-8") if TRACY_INI.is_file() else None
    try:
        # 1. Welcome 画面（Global settings の入口ボタン位置を確認する）
        set_dynamic_colors(1)
        p1 = subprocess.Popen([TRACY_EXE])
        try:
            hwnd1 = find_window_by_pid(p1.pid)
            position_and_grab(hwnd1, "scout_1_welcome", wait_sec=1.8, test_ffmpeg=True)
        finally:
            p1.terminate()
            p1.wait(timeout=5)
        time.sleep(0.5)

        # 2. Thread dynamic（MainThread が同系色に見える Before 状態）
        p2 = subprocess.Popen([TRACY_EXE, TRACE_FILE])
        try:
            hwnd2 = find_window_by_pid(p2.pid)
            position_and_grab(hwnd2, "scout_2_thread_dynamic", wait_sec=2.5)
        finally:
            p2.terminate()
            p2.wait(timeout=5)
        time.sleep(0.5)

        # 3. Source location dynamic（コンポーネント別に色分けされた After 状態）
        set_dynamic_colors(2)
        p3 = subprocess.Popen([TRACY_EXE, TRACE_FILE])
        try:
            hwnd3 = find_window_by_pid(p3.pid)
            position_and_grab(hwnd3, "scout_3_source_dynamic", wait_sec=2.5)
        finally:
            p3.terminate()
            p3.wait(timeout=5)
    finally:
        # 元の tracy.ini をそのまま復元する
        if orig_ini is not None:
            TRACY_INI.write_text(orig_ini, encoding="utf-8")

    print(f"\n完了: スクリーンショットを {OUT_DIR} に保存しました。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
