"""Geometric Robot Explorer (Newton) を Nsight Systems (CUDA + NVTX) と接続して計測・起動するランナー。

Nsight Systems は起動後のプロセスへ後からアタッチできないため、以下の 2 通りの接続方式の両方に自動対応する:
  方式 A (このバッチを直接ダブルクリック / コマンド実行した場合):
      `nsys.exe profile --trace=cuda,nvtx` 経由で Explorer GUI を起動して録画を開始する。
      GUI で関節・自己干渉 Filter・リアルタイム IK 等を操作したあとウィンドウを閉じると、
      `nsight_traces/geometric_explorer_latest.nsys-rep` を保存して `nsys-ui.exe` を自動で開く。
  方式 B (`nsys-ui.exe` の Target Application に `try_geometric_newton_explorer_nsight.bat` を指定して Start した場合、
          または `--nvtx-only` を付けた場合):
      二重に `nsys.exe` を被せず、`--/app/profilerBackend=nvtx` 有効のまま Explorer GUI を直接起動する。
"""

from __future__ import annotations

import glob
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXT_DIR = HERE.parent
ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or EXT_DIR.parents[2]).resolve()
RUN_SIM_BAT = ISAAC_ROOT / "tools" / "myext" / "run_sim.bat"
LAUNCH_SCRIPT = HERE / "launch_explorer.py"
OUT_DIR = ISAAC_ROOT / "nsight_traces"


def _find_nsys_binaries() -> tuple[Path | None, Path | None]:
    """ローカルにインストールされた Nsight Systems の `nsys.exe` と `nsys-ui.exe` を探す。"""
    candidates = sorted(
        glob.glob(r"C:\Program Files\NVIDIA Corporation\Nsight Systems *\target-windows-x64\nsys.exe")
    )
    nsys_exe: Path | None = Path(candidates[-1]) if candidates else None
    if nsys_exe is None:
        which_nsys = shutil.which("nsys")
        if which_nsys:
            nsys_exe = Path(which_nsys)

    ui_candidates = sorted(
        glob.glob(r"C:\Program Files\NVIDIA Corporation\Nsight Systems *\host-windows-x64\nsys-ui.exe")
    )
    nsys_ui_exe: Path | None = Path(ui_candidates[-1]) if ui_candidates else None
    return nsys_exe, nsys_ui_exe


def main(argv: list[str]) -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    nvtx_only = bool(os.environ.get("NSYS_PROFILING_SESSION_ID"))
    open_nsys_ui = os.environ.get("NSYS_NO_OPEN", "").strip() != "1"
    out_name = os.environ.get("NSYS_OUT_NAME", "geometric_explorer_latest").strip() or "geometric_explorer_latest"
    forwarded: list[str] = []
    for arg in argv:
        if arg == "--nvtx-only":
            nvtx_only = True
        elif arg == "--no-nsys-ui":
            open_nsys_ui = False
        else:
            forwarded.append(arg)

    env = os.environ.copy()
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    # sim_app_launcher.py と launch_explorer.py が NVTX バックエンド設定を自動注入するフラグ
    env["ISAAC_NVTX_PROFILE"] = "1"

    if nvtx_only:
        print("=" * 78)
        print("[Nsight Systems / NVTX モード] 外部 nsys セッション配下 (または --nvtx-only) として直接起動します。")
        print("=" * 78, flush=True)
        cmd = ["cmd.exe", "/c", str(RUN_SIM_BAT), str(LAUNCH_SCRIPT), *forwarded]
        return int(subprocess.run(cmd, cwd=str(ISAAC_ROOT), env=env).returncode)

    nsys_exe, nsys_ui_exe = _find_nsys_binaries()
    if nsys_exe is None or not nsys_exe.is_file():
        print(
            "[エラー] Nsight Systems の nsys.exe が見つかりません。"
            "NVIDIA Nsight Systems をインストールするか、--nvtx-only を指定してください。",
            file=sys.stderr,
        )
        return 1

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out_base = OUT_DIR / out_name
    rep_path = out_base.with_suffix(".nsys-rep")

    nsys_cmd = [
        str(nsys_exe),
        "profile",
        "--force-overwrite=true",
        "--trace=cuda,nvtx",
        "--sample=none",
        "--cpuctxsw=none",
    ]
    delay_sec = env.get("NSYS_DELAY", "").strip()
    dur_sec = env.get("NSYS_DURATION", "").strip()
    if delay_sec:
        nsys_cmd.append(f"--delay={delay_sec}")
    if dur_sec:
        nsys_cmd.extend([f"--duration={dur_sec}", "--kill=false"])
    nsys_cmd.extend(
        [
            f"--output={out_base}",
            "cmd.exe",
            "/c",
            str(RUN_SIM_BAT),
            str(LAUNCH_SCRIPT),
            *forwarded,
        ]
    )

    print("=" * 78)
    print("[1/3] Nsight Systems (CUDA + NVTX) 経由で Geometric Robot Explorer を起動して録画します。")
    print(f"      nsys.exe : {nsys_exe}")
    print(f"      保存先   : {rep_path}")
    print("[2/3] Explorer 画面が開いたら、関節スライダー・自己干渉 Filter・リアルタイム IK を操作してください。")
    print("      計測したい操作が終わったら Isaac Sim ウィンドウを × ボタンで閉じてください。")
    print("      閉じると自動で .nsys-rep が保存され、Nsight Systems GUI (nsys-ui.exe) が開きます。")
    print("=" * 78, flush=True)

    res = subprocess.run(nsys_cmd, cwd=str(ISAAC_ROOT), env=env)
    if not rep_path.is_file():
        print(f"[エラー] .nsys-rep が生成されませんでした (終了コード={res.returncode}): {rep_path}", file=sys.stderr)
        return int(res.returncode or 1)
    if res.returncode != 0:
        print(f"[警告] アプリケーションが終了コード {res.returncode} で終了しました。", file=sys.stderr)
        return int(res.returncode)

    size_mb = rep_path.stat().st_size / (1024 * 1024)
    print("=" * 78)
    print(f"[3/3] Nsight Systems レポートを保存しました: {rep_path} ({size_mb:.2f} MB)")
    if open_nsys_ui and nsys_ui_exe is not None and nsys_ui_exe.is_file():
        print(f"      nsys-ui.exe を開きます: {nsys_ui_exe}")
        subprocess.Popen([str(nsys_ui_exe), str(rep_path)], close_fds=True)
    else:
        print("      (--no-nsys-ui / NSYS_NO_OPEN=1 のため nsys-ui.exe の自動起動をスキップしました)")
    print("=" * 78, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
