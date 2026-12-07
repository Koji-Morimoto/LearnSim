"""Geometric Robot Explorer (Newton) を Tracy プロファイラ接続待機状態 (CPU + RTX GPU ゾーン有効) で起動するランナー。

使い方:
  1. `try_geometric_newton_explorer_tracy.bat` をダブルクリックまたはコマンド実行する。
  2. 既定では Isaac Sim 同梱の `Tracy.exe` も同時に起動するので、`Tracy.exe` 画面で [Connect] を押す。
     (CLI の `capture.exe -o out.tracy -f` を使う場合や自動テスト時は `--no-tracy-gui` または `TRACY_NO_OPEN=1` を指定する)
  3. `[GeometricExplorer]` でゾーン検索すると、`from_articulation` / `set_dof_positions` / `solve_ik` /
     `check_collisions` / `ignore_touching_pairs` / `set_variant` の所要時間をフレーム単位で確認できる。
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXT_DIR = HERE.parent
ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or EXT_DIR.parents[2]).resolve()
RUN_SIM_BAT = ISAAC_ROOT / "tools" / "myext" / "run_sim.bat"
LAUNCH_SCRIPT = HERE / "launch_explorer.py"


def _find_tracy_gui_exe() -> Path | None:
    hits = sorted((ISAAC_ROOT / "extscache").glob("omni.kit.profiler.tracy*"))
    for ext_dir in reversed(hits):
        candidate = ext_dir / "bin" / "Tracy.exe"
        if candidate.is_file():
            return candidate
    return None


def main(argv: list[str]) -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    open_tracy_gui = os.environ.get("TRACY_NO_OPEN", "").strip() != "1"
    forwarded: list[str] = []
    for arg in argv:
        if arg == "--no-tracy-gui":
            open_tracy_gui = False
        else:
            forwarded.append(arg)

    env = os.environ.copy()
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    # sim_app_launcher.py が TRACY_KIT_ARGS (CPU + RTX GPU ゾーン出力) を自動注入するフラグ
    env["ISAAC_TRACY_PROFILE"] = "1"
    env["TRACY_NO_SYS_TRACE"] = "1"

    tracy_exe = _find_tracy_gui_exe()
    print("=" * 78)
    print("[Tracy モード] Geometric Robot Explorer (Newton) を Tracy バックエンド有効で起動します。")
    if tracy_exe is not None:
        print(f"  同梱 Tracy GUI : {tracy_exe}")
        if open_tracy_gui:
            print("  -> Tracy.exe を同時起動します。立ち上がったら [Connect] ボタンを押してください。")
            subprocess.Popen([str(tracy_exe)], close_fds=True)
        else:
            print("  -> (--no-tracy-gui / TRACY_NO_OPEN=1 のため Tracy.exe の自動起動をスキップしました)")
    else:
        print("  [警告] extscache 内に Tracy.exe が見つかりませんでした。手元の Tracy から Connect してください。")
    print("  検索ヒント     : Tracy の Find Zone で [GeometricExplorer] を検索すると各 GUI 操作区間を追えます。")
    print("=" * 78, flush=True)

    cmd = ["cmd.exe", "/c", str(RUN_SIM_BAT), str(LAUNCH_SCRIPT), *forwarded]
    res = subprocess.run(cmd, cwd=str(ISAAC_ROOT), env=env)
    return int(res.returncode)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
