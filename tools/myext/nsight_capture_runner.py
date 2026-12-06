"""Isaac Sim（GUI または Python スクリプト）を Nsight Systems で録画し、自動で nsys-ui.exe を開くランナー.

なぜこのスクリプトが必要か:
  1. Tracy と異なり、Nsight Systems は起動済みの Isaac Sim にあとから Connect できない。
     必ず「nsys.exe 経由で起動 → .nsys-rep を保存 → nsys-ui.exe で開く」の 3 段階を踏む必要があるため、
     その一連の操作をワンクリック（またはコマンド 1 行）で完結させる。
  2. Windows のバッチファイル (.bat) 内で日本語と chcp 65001・行継続 (^) を混在させると
     cmd.exe のバイト位置ずれバグが起きるため、実処理を UTF-8 の Python 側に分離している。
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

ISAAC_ROOT = Path(__file__).resolve().parents[2]
NSYS_EXE = Path(r"C:\Program Files\NVIDIA Corporation\Nsight Systems 2026.5.1\target-windows-x64\nsys.exe")
NSYS_UI_EXE = Path(r"C:\Program Files\NVIDIA Corporation\Nsight Systems 2026.5.1\host-windows-x64\nsys-ui.exe")
OUT_DIR = ISAAC_ROOT / "nsight_traces"


def main(argv: list[str]) -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    if not NSYS_EXE.is_file():
        print(f"[エラー] nsys.exe が見つかりません: {NSYS_EXE}", file=sys.stderr)
        return 1

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env["ISAAC_NVTX_PROFILE"] = "1"

    if argv:
        # パターン B: 指定された Python スクリプトを run_sim.bat 経由で録画する
        out_base = OUT_DIR / "isaac_script_latest"
        rep_path = out_base.with_suffix(".nsys-rep")
        print("=" * 76)
        print("[1/3] Nsight Systems 経由で Python スクリプトを起動して録画します。")
        print(f"      対象引数 : {' '.join(argv)}")
        print(f"      保存予定 : {rep_path}")
        print("=" * 76, flush=True)

        cmd = [
            str(NSYS_EXE),
            "profile",
            "--force-overwrite=true",
            "--trace=cuda,nvtx",
            "--sample=none",
            "--cpuctxsw=none",
            f"--output={out_base}",
            "cmd.exe",
            "/c",
            str(ISAAC_ROOT / "tools" / "myext" / "run_sim.bat"),
            *argv,
        ]
    else:
        # パターン A: 引数なし（ダブルクリック等）のときは Isaac Sim GUI を起動し、定常状態だけ 5 秒録る
        delay_sec = env.get("NSYS_DELAY", "45").strip()
        dur_sec = env.get("NSYS_DURATION", "5").strip()
        out_base = OUT_DIR / "isaac_gui_latest"
        rep_path = out_base.with_suffix(".nsys-rep")
        print("=" * 76)
        print("[1/3] Nsight Systems 経由で Isaac Sim GUI を起動します。")
        print(f"[2/3] 起動から {delay_sec} 秒後に、自動で {dur_sec} 秒間だけ GPU と NVTX を録画します。")
        print("      ・Isaac Sim の画面が開いたら、シーンを開いて Play ボタンを押しておいてください。")
        print(f"      ・{delay_sec} 秒＋{dur_sec} 秒が過ぎたら、Isaac Sim のウィンドウを × ボタンで閉じてください。")
        print("      ・閉じると自動でレポートが保存され、Nsight Systems の画面が開きます。")
        print("=" * 76, flush=True)

        cmd = [
            str(NSYS_EXE),
            "profile",
            "--force-overwrite=true",
            "--trace=cuda,nvtx",
            "--sample=none",
            "--cpuctxsw=none",
            f"--delay={delay_sec}",
            f"--duration={dur_sec}",
            "--kill=false",
            f"--output={out_base}",
            "cmd.exe",
            "/c",
            str(ISAAC_ROOT / "isaac-sim-nsight.bat"),
        ]

    res = subprocess.run(cmd, env=env)
    if not rep_path.is_file():
        print(f"[エラー] レポートファイルが生成されませんでした (終了コード={res.returncode}): {rep_path}", file=sys.stderr)
        return 1

    size_mb = rep_path.stat().st_size / (1024 * 1024)
    print("=" * 76)
    print(f"[3/3] 録画ファイルを保存しました: {rep_path} ({size_mb:.2f} MB)")
    if env.get("NSYS_NO_OPEN", "").strip() == "1":
        print("      (NSYS_NO_OPEN=1 のため GUI 自動起動をスキップしました)")
        print("=" * 76)
        return 0

    if NSYS_UI_EXE.is_file():
        print("      Nsight Systems GUI (nsys-ui.exe) を自動で開きます...")
        print("=" * 76, flush=True)
        subprocess.Popen([str(NSYS_UI_EXE), str(rep_path)], close_fds=True)
    else:
        print(f"[警告] nsys-ui.exe が見つかりません: {NSYS_UI_EXE}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
