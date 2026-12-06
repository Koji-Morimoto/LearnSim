"""定番 4 設定すべての .tracy / .csv / _self.csv / .log を順番に採取するバッチスクリプト.

ポート 8086 の競合を防ぐため 1 設定ずつ直列に run_with_tracy.py を呼び出す。
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ISAAC_ROOT = Path(__file__).resolve().parents[2]
RUN_WITH_TRACY = ISAAC_ROOT / "tools" / "myext" / "run_with_tracy.py"
RUNNER = Path(__file__).resolve().parent / "tracy_4config_runner.py"
OUT_DIR = Path(__file__).resolve().parent / "traces"

CONFIGS = [
    ("cfg1_play_on_realtime", "play_on_realtime", 120),
    ("cfg2_play_off_realtime", "play_off_realtime", 120),
    ("cfg3_play_on_pathtracing", "play_on_pathtracing", 90),
    ("cfg4_headless_no_render", "headless_no_render", 240),
]


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for name, mode, n_frames in CONFIGS:
        print(f"\n=== Capturing {name} (mode={mode}, frames={n_frames}) ===", flush=True)
        cmd = [
            sys.executable,
            str(RUN_WITH_TRACY),
            "--name",
            name,
            "--script",
            str(RUNNER),
            "--out-dir",
            str(OUT_DIR),
            "--",
            "--mode",
            mode,
            "--num-frames",
            str(n_frames),
        ]
        res = subprocess.run(cmd, cwd=str(ISAAC_ROOT))
        if res.returncode != 0:
            print(f"[ERROR] {name} failed with rc={res.returncode}", file=sys.stderr)
            return res.returncode
    print("\n=== 全 4 設定の Tracy 採取が完了しました ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
