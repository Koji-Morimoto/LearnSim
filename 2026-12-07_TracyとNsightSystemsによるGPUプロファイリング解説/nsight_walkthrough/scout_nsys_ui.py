"""nsys-ui.exe（1600x900 固定）で isaac_physx_warp_gpu.nsys-rep を開いた実画面座標を計測するスクリプト（約 10 秒）.

通常デスクトップ（Default）の PowerShell から実行し、タイムライン読み込み後の画面と 50px 座標グリッドを保存する。
"""

from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import subprocess
import time
from pathlib import Path

from PIL import Image, ImageDraw, ImageGrab

NSYS_UI_EXE = r"C:\Program Files\NVIDIA Corporation\Nsight Systems 2026.5.1\host-windows-x64\nsys-ui.exe"
REPORT_PATH = Path(__file__).resolve().parent / "isaac_physx_warp_gpu.nsys-rep"
OUT_DIR = Path(__file__).resolve().parent / "scout"
OUT_DIR.mkdir(parents=True, exist_ok=True)

WIN_X, WIN_Y, WIN_W, WIN_H = 80, 50, 1600, 900
CROP_BOX_REL = (8, 1, 1592, 893)  # 1584x892

user32 = ctypes.windll.user32
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)
except Exception:
    user32.SetProcessDPIAware()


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


def save_with_grid(img: Image.Image, stem: str) -> None:
    cropped = img.crop(CROP_BOX_REL)
    cropped.save(OUT_DIR / f"{stem}.png")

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
    g.save(OUT_DIR / f"{stem}_grid.png")


def main() -> int:
    if not REPORT_PATH.is_file():
        raise FileNotFoundError(f"レポートが見つかりません: {REPORT_PATH}")

    proc = subprocess.Popen([NSYS_UI_EXE, str(REPORT_PATH)])
    try:
        t0 = time.time()
        main_hwnd = None
        while time.time() - t0 < 15.0:
            wins = list_visible_windows(proc.pid)
            # 初回テレメトリ確認の小ダイアログが出ていれば WM_CLOSE で閉じる
            for hwnd, w, h, _title in wins:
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
        # レポートの読み込み完了を待つ
        time.sleep(5.5)
        # 起動直後に小ダイアログが遅れて出た場合も念のため閉じる
        for hwnd, w, h, _title in list_visible_windows(proc.pid):
            if hwnd != main_hwnd and w < 620 and h < 450:
                user32.PostMessageW(hwnd, 0x0010, 0, 0)
                time.sleep(0.5)

        user32.SetForegroundWindow(main_hwnd)
        time.sleep(0.6)
        raw = ImageGrab.grab(bbox=(WIN_X, WIN_Y, WIN_X + WIN_W, WIN_Y + WIN_H)).convert("RGB")
        save_with_grid(raw, "scout_nsys_overview")
        print(f"保存完了: {OUT_DIR / 'scout_nsys_overview_grid.png'}")
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
