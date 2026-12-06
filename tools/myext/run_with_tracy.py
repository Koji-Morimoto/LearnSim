"""Windows 環境で Isaac Sim スクリプトを Tracy キャプチャ付きで実行するラッパー.

profile-isaac-sim スキル（tools/profiling/tracy_capture.py）と同じ手順を
Windows（run_sim.bat / capture.exe / csvexport.exe）で再現し、以下の 4 ファイルを出力する:
  - <tracy_dir>/<name>.tracy       : 生の Tracy プロファイル（巨大になりやすいため別出力可）
  - <out_dir>/<name>.csv           : タブ区切り（\\t）のゾーン統計 CSV
  - <out_dir>/<name>_self.csv      : タブ区切り（\\t）の Self Time 統計 CSV（-e）
  - <out_dir>/<name>.log           : スクリプトの完全な標準出力・標準エラーログ
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

ISAAC_ROOT = Path(__file__).resolve().parents[2]
RUN_SIM_BAT = ISAAC_ROOT / "tools" / "myext" / "run_sim.bat"


def _find_tracy_bin(exe_name: str) -> Path:
    matches = sorted((ISAAC_ROOT / "extscache").glob("omni.kit.profiler.tracy*"))
    if not matches:
        raise FileNotFoundError(f"omni.kit.profiler.tracy が {ISAAC_ROOT / 'extscache'} に見つかりません。")
    bin_path = matches[-1] / "bin" / exe_name
    if not bin_path.is_file():
        raise FileNotFoundError(f"{exe_name} が見つかりません: {bin_path}")
    return bin_path


def _export_csv(csvexport_bin: Path, tracy_path: Path, csv_path: Path, *, self_times: bool) -> bool:
    cmd = [str(csvexport_bin), "-s", "\t"]
    if self_times:
        cmd.append("-e")
    cmd.append(str(tracy_path))
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if res.returncode != 0:
        print(f"[tracy] csvexport 失敗 (rc={res.returncode}): {res.stderr.strip()}", file=sys.stderr)
        return False
    csv_path.write_text(res.stdout, encoding="utf-8")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description="Run an Isaac Sim Python script with Tracy capture and CSV export.")
    parser.add_argument("--name", required=True, help="出力ファイルのベース名（拡張子なし）")
    parser.add_argument("--script", required=True, help="実行する Python スクリプトのパス")
    parser.add_argument("--out-dir", required=True, help=".csv / _self.csv / .log の出力先ディレクトリ")
    parser.add_argument("--tracy-dir", default=None, help=".tracy の保存先（未指定時は --out-dir と同じ）")
    parser.add_argument("--no-tracy", action="store_true", help="Tracy を接続せず .log のみ採取する（純 CPU 向け）")
    parser.add_argument("script_args", nargs=argparse.REMAINDER, help="対象スクリプトへ渡す引数（先頭の -- は除去）")
    args = parser.parse_args()

    extra = list(args.script_args)
    if extra and extra[0] == "--":
        extra = extra[1:]

    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    tracy_dir = Path(args.tracy_dir).resolve() if args.tracy_dir else out_dir
    tracy_dir.mkdir(parents=True, exist_ok=True)

    log_path = out_dir / f"{args.name}.log"
    tracy_path = tracy_dir / f"{args.name}.tracy"
    csv_path = out_dir / f"{args.name}.csv"
    csv_self_path = out_dir / f"{args.name}_self.csv"

    env = os.environ.copy()
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"

    capture_proc: list[subprocess.Popen | None] = [None]
    capture_thread: threading.Thread | None = None

    if not args.no_tracy:
        capture_bin = _find_tracy_bin("capture.exe")
        csvexport_bin = _find_tracy_bin("csvexport.exe")
        env["ISAAC_TRACY_PROFILE"] = "1"
        env["TRACY_NO_SYS_TRACE"] = "1"

        def _run_capture() -> None:
            cmd = [str(capture_bin), "-o", str(tracy_path), "-f"]
            p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
            capture_proc[0] = p
            p.communicate()

        capture_thread = threading.Thread(target=_run_capture, daemon=True)
        capture_thread.start()
        time.sleep(1.5)

    run_cmd = ["cmd", "/c", str(RUN_SIM_BAT), str(Path(args.script).resolve()), *extra]
    t0 = time.perf_counter()
    res = subprocess.run(
        run_cmd,
        cwd=str(ISAAC_ROOT),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    elapsed = time.perf_counter() - t0
    log_path.write_text(res.stdout, encoding="utf-8")
    print(f"[run_with_tracy] {args.name}: rc={res.returncode}, elapsed={elapsed:.1f}s, log={log_path}")

    if not args.no_tracy and capture_thread is not None:
        capture_thread.join(timeout=30.0)
        if capture_thread.is_alive() and capture_proc[0] is not None:
            capture_proc[0].terminate()
            try:
                capture_proc[0].wait(timeout=10)
            except subprocess.TimeoutExpired:
                capture_proc[0].kill()

        if tracy_path.is_file() and tracy_path.stat().st_size > 0:
            ok1 = _export_csv(csvexport_bin, tracy_path, csv_path, self_times=False)
            ok2 = _export_csv(csvexport_bin, tracy_path, csv_self_path, self_times=True)
            print(
                f"[run_with_tracy] tracy={tracy_path.stat().st_size / (1024*1024):.1f}MB "
                f"csv={ok1} csv_self={ok2}"
            )
        else:
            print(f"[run_with_tracy] WARNING: .tracy が生成されませんでした: {tracy_path}", file=sys.stderr)

    return res.returncode


if __name__ == "__main__":
    raise SystemExit(main())
