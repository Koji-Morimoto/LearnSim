"""4 設定の .tracy ファイルを Tracy.exe（1600x900 固定・Source location dynamic）で順番に開き、
全体俯瞰画像と定常フレーム拡大画像（＋座標確認用 50px グリッド画像）を自動撮影するスクリプト（約 22 秒）.

通常デスクトップ（Default）の PowerShell から 1 回実行するだけで、4 設定すべての実画面キャプチャが完了する。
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

BASE_DIR = Path(__file__).resolve().parent
TRACES_DIR = BASE_DIR / "traces"
SCREENS_DIR = BASE_DIR / "screens"
SCREENS_DIR.mkdir(parents=True, exist_ok=True)

TRACY_EXE = r"C:\isaacsim-6.2.0\extscache\omni.kit.profiler.tracy-1.2.1+wx64\bin\Tracy.exe"
TRACY_INI = Path(os.environ["APPDATA"]) / "tracy" / "tracy.ini"

WIN_X, WIN_Y, WIN_W, WIN_H = 80, 50, 1600, 900
CROP_BOX_REL = (8, 1, 1592, 893)  # DWM 影枠を除いた 1584x892 領域

user32 = ctypes.windll.user32
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)
except Exception:
    user32.SetProcessDPIAware()

INPUT_MOUSE = 0
MOUSEEVENTF_WHEEL = 0x0800


class MOUSEINPUT(ctypes.Structure):
    _fields_ = [
        ("dx", wt.LONG),
        ("dy", wt.LONG),
        ("mouseData", wt.DWORD),
        ("dwFlags", wt.DWORD),
        ("time", wt.DWORD),
        ("dwExtraInfo", ctypes.c_void_p),
    ]


class _INPUT_UNION(ctypes.Union):
    _fields_ = [("mi", MOUSEINPUT)]


class INPUT(ctypes.Structure):
    _fields_ = [("type", wt.DWORD), ("u", _INPUT_UNION)]


def wheel_up(steps: int) -> None:
    for _ in range(steps):
        ev = INPUT(type=INPUT_MOUSE, u=_INPUT_UNION(mi=MOUSEINPUT(0, 0, 120, MOUSEEVENTF_WHEEL, 0, None)))
        user32.SendInput(1, ctypes.byref(ev), ctypes.sizeof(INPUT))
        time.sleep(0.045)


def ensure_source_location_colors() -> None:
    """コンポーネントごとに色分けされるよう tracy.ini の dynamicColors = 2 を設定する."""
    TRACY_INI.parent.mkdir(parents=True, exist_ok=True)
    if TRACY_INI.is_file():
        text = TRACY_INI.read_text(encoding="utf-8")
        if re.search(r"^dynamicColors\s*=\s*\d+", text, flags=re.MULTILINE):
            text = re.sub(r"^dynamicColors\s*=\s*\d+", "dynamicColors = 2", text, flags=re.MULTILINE)
        else:
            text += "\n[timeline]\ndynamicColors = 2\n"
    else:
        text = "[timeline]\ndynamicColors = 2\n"
    TRACY_INI.write_text(text, encoding="utf-8")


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


def save_with_grid(img: Image.Image, stem: str) -> None:
    """クリーンな 1584x892 画像と、座標読み取り用の 50px グリッド画像をペアで保存する."""
    cropped = img.crop(CROP_BOX_REL)
    cropped.save(SCREENS_DIR / f"{stem}.png")

    g = cropped.copy()
    dr = ImageDraw.Draw(g)
    w, h = g.size
    for x in range(0, w, 50):
        col = (255, 65, 65) if x % 100 == 0 else (130, 130, 130)
        dr.line([(x, 0), (x, h)], fill=col, width=1)
        if x % 100 == 0:
            dr.rectangle([x + 2, 2, x + 38, 16], fill=(0, 0, 0))
            dr.text((x + 4, 3), str(x), fill=(255, 255, 0))
    for y in range(0, h, 50):
        col = (255, 65, 65) if y % 100 == 0 else (130, 130, 130)
        dr.line([(0, y), (w, y)], fill=col, width=1)
        if y % 100 == 0:
            dr.rectangle([2, y + 2, 38, y + 16], fill=(0, 0, 0))
            dr.text((4, y + 3), str(y), fill=(255, 255, 0))
    g.save(SCREENS_DIR / f"{stem}_grid.png")


# (トレース名, 定常ループがある X 座標, マウスホイール拡大段数)
SHOT_SPECS = [
    ("cfg1_play_on_realtime", 1360, 20),
    ("cfg2_play_off_realtime", 1360, 20),
    ("cfg3_play_on_pathtracing", 1340, 19),
    ("cfg4_headless_no_render", 1440, 26),
]


def main() -> int:
    ensure_source_location_colors()
    print("4 設定の Tracy トレース画面を順番に撮影します（約 22 秒・完了までマウスに触れずにお待ちください）...")
    time.sleep(2.0)

    for name, zoom_rx, wheel_steps in SHOT_SPECS:
        tracy_path = TRACES_DIR / f"{name}.tracy"
        if not tracy_path.is_file():
            raise FileNotFoundError(f"トレースが見つかりません: {tracy_path}")

        proc = subprocess.Popen([TRACY_EXE, str(tracy_path)])
        try:
            hwnd = find_window_by_pid(proc.pid)
            user32.ShowWindow(hwnd, 9)
            user32.MoveWindow(hwnd, WIN_X, WIN_Y, WIN_W, WIN_H, True)
            user32.SetForegroundWindow(hwnd)
            # ツールチップが邪魔にならないよう画面右下の空白へ一度カーソルを逃がす
            user32.SetCursorPos(WIN_X + 1540, WIN_Y + 860)
            time.sleep(2.4)

            ov = ImageGrab.grab(bbox=(WIN_X, WIN_Y, WIN_X + WIN_W, WIN_Y + WIN_H)).convert("RGB")
            save_with_grid(ov, f"{name}_overview")

            # 定常ループ付近へカーソルを合わせて拡大し、再度ツールチップが出ない位置へカーソルを逃がして撮る
            user32.SetCursorPos(WIN_X + zoom_rx, WIN_Y + 290)
            time.sleep(0.15)
            wheel_up(wheel_steps)
            time.sleep(0.35)
            user32.SetCursorPos(WIN_X + 1540, WIN_Y + 860)
            time.sleep(0.35)

            zm = ImageGrab.grab(bbox=(WIN_X, WIN_Y, WIN_X + WIN_W, WIN_Y + WIN_H)).convert("RGB")
            save_with_grid(zm, f"{name}_zoomed")
            print(f"  [OK] {name}: overview + zoomed saved")
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
            time.sleep(0.4)

    print(f"\n全 4 設定のスクリーンショット保存完了: {SCREENS_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
