"""順運動学（CPU NumPy）の要因分解・境界探索・メモリ確保観測スクリプト。

本スクリプトは推測ではなく実測で以下 3 点を切り分けて観測できるように設計されている。
    1. 事前確保バッファの再利用 (`out=`) と毎回新規確保 (`c = a @ b`) の単価変化（48 KB 〜 144 MB）:
       「L3 キャッシュ溢れ」か「約 1 MB 超での OS 仮想メモリページ確保＋ゼロ埋め」かを実機で直接判定する。
    2. 行別メモリ確保インスペクタ (`inspect_allocations_by_line`):
       NumPy の裏側を暗記しなくても、`tracemalloc` のスナップショット差分で「どの行が何回・何 KB の配列を新規確保したか」を特定する。
    3. 少軸・直列（回転＋直動混在, J=2,3,4）から多軸・多分岐（J=48）までの境界探索:
       元の Script A コードそのままの実装（`M0素朴(元方法3)` と `M3元方法1そのまま`）を 1 行も削らずに残し、
       簡略化版（`M2深さ一括(簡略)`）や作業配列再利用版（`M1前計算+再利用`）と同一条件で比較する。

実行例:
    python tests_red_green/fk_ablation_benchmark.py
    python tests_red_green/fk_ablation_benchmark.py --topo serial_2_mixed serial_3_mixed branch8_48 --batch 1 64 1024
    python tests_red_green/fk_ablation_benchmark.py --skip-diag
"""
from __future__ import annotations

import argparse
import linecache
import os
import platform
import sys
import time
import tracemalloc
import unicodedata
from collections import deque
from typing import Callable

import numpy as np


# ==============================================================================
# 基本幾何ヘルパーと条件別ロボット生成器（少軸直列の境界条件〜48軸分岐まで）
# ==============================================================================


def make_translation(tx: float = 0.0, ty: float = 0.0, tz: float = 0.0) -> np.ndarray:
    """並進のみの列ベクトル形式 4x4 同次変換行列（float64）を返す。"""
    mat = np.eye(4, dtype=np.float64)
    mat[:3, 3] = [tx, ty, tz]
    return mat


def invert_rigid(mat: np.ndarray) -> np.ndarray:
    """剛体変換行列 `(..., 4, 4)` の逆行列を直交性（R^-1 = R^T）を使って求める。"""
    inv = np.zeros_like(mat)
    rot_t = np.swapaxes(mat[..., :3, :3], -1, -2)
    inv[..., :3, :3] = rot_t
    inv[..., :3, 3] = -np.einsum("...ij,...j->...i", rot_t, mat[..., :3, 3])
    inv[..., 3, 3] = 1.0
    return inv


def make_branched_robot(
    num_branches: int,
    depth_per_branch: int,
    *,
    mix_prismatic: bool = False,
) -> tuple[list[str], list[tuple]]:
    """根リンクから `num_branches` 本に分岐し、各枝に `depth_per_branch` 個の関節を持つロボットを生成する。

    `mix_prismatic=True` のときは偶数番目を回転関節 (`revolute`)、奇数番目を直動関節 (`prismatic`) にし、
    元の Script A で回転・直動の両パスが走る条件を再現する。
    """
    links = ["base"]
    joints: list[tuple] = []
    axes_cycle = [(0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)]
    j_counter = 0
    for b in range(num_branches):
        parent = "base"
        for d in range(depth_per_branch):
            child = f"b{b}_l{d}"
            links.append(child)
            jtype = "prismatic" if (mix_prismatic and (j_counter % 2 == 1)) else "revolute"
            axis = axes_cycle[(b + d) % 3]
            joints.append(
                (f"b{b}_j{d}", jtype, parent, child, make_translation(0.15, 0.05 * b, 0.02 * d), make_translation(), axis, None)
            )
            parent = child
            j_counter += 1
    return links, joints


TOPOLOGY_REGISTRY: dict[str, tuple[Callable[[], tuple[list[str], list[tuple]]], str]] = {
    "serial_2_mixed": (
        lambda: make_branched_robot(1, 2, mix_prismatic=True),
        "2軸・直列・回転+直動混在 (D=2, W=1) [全Nで素朴が勝つ境界]",
    ),
    "serial_3_mixed": (
        lambda: make_branched_robot(1, 3, mix_prismatic=True),
        "3軸・直列・回転+直動混在 (D=3, W=1) [全Nで素朴が勝つ境界]",
    ),
    "serial_4_mixed": (
        lambda: make_branched_robot(1, 4, mix_prismatic=True),
        "4軸・直列・回転+直動混在 (D=4, W=1) [N=1で拮抗・N>=16で素朴勝ち]",
    ),
    "serial_8": (
        lambda: make_branched_robot(1, 8, mix_prismatic=False),
        "8軸・完全直列・回転のみ  (D=8, W=1)",
    ),
    "branch4_8": (
        lambda: make_branched_robot(4, 2, mix_prismatic=False),
        "8軸・4股分岐・回転のみ   (D=2, W=4)",
    ),
    "serial_48": (
        lambda: make_branched_robot(1, 48, mix_prismatic=False),
        "48軸・完全直列・回転のみ (D=48, W=1)",
    ),
    "branch4_48": (
        lambda: make_branched_robot(4, 12, mix_prismatic=False),
        "48軸・4股分岐・回転のみ  (D=12, W=4)",
    ),
    "branch8_48": (
        lambda: make_branched_robot(8, 6, mix_prismatic=False),
        "48軸・8股分岐・回転のみ  (D=6,  W=8)",
    ),
}


# ==============================================================================
# モデル前計算キャッシュの構築（元の Script A の全キー＋再利用用キーを両方保持）
# ==============================================================================


def build_fk_cache(links: list[str], joints: list[tuple]) -> dict:
    """元の Script A のキャッシュ構造を 1 つも省かず構築し、比較用の逐次ステップ情報も添える。"""
    link_idx = {name: i for i, name in enumerate(links)}
    n_links = len(links)
    children: dict[int, list[tuple[int, int]]] = {i: [] for i in range(n_links)}
    for j_idx, j in enumerate(joints):
        children[link_idx[j[2]]].append((link_idx[j[3]], j_idx))

    root = 0
    order, depth, parent_joint = [root], {root: 0}, [-1] * n_links
    queue = deque([root])
    while queue:
        u = queue.popleft()
        for v, j_idx in children[u]:
            depth[v] = depth[u] + 1
            parent_joint[v] = j_idx
            order.append(v)
            queue.append(v)

    groups: dict[int, list[tuple[int, int, int]]] = {}
    for li in order[1:]:
        j_idx = parent_joint[li]
        groups.setdefault(depth[li], []).append((li, link_idx[joints[j_idx][2]], j_idx))
    fk_levels = [tuple(np.array(col, dtype=int) for col in zip(*groups[d])) for d in sorted(groups)]

    parent_frames = np.stack([j[4] for j in joints], axis=0)
    child_inv = invert_rigid(np.stack([j[5] for j in joints], axis=0))
    axes = np.array([j[6] for j in joints], dtype=np.float64)
    axes /= np.linalg.norm(axes, axis=-1, keepdims=True)

    dof_joints = [j_idx for j_idx, j in enumerate(joints) if j[1] in ("revolute", "prismatic")]
    dof_names = [joints[j][0] for j in dof_joints]
    dof_of_name = {name: d for d, name in enumerate(dof_names)}
    n_dofs = len(dof_joints)
    dof_of_joint = {j: d for d, j in enumerate(dof_joints)}

    rev = [(d, j) for d, j in enumerate(dof_joints) if joints[j][1] == "revolute"]
    pri = [(d, j) for d, j in enumerate(dof_joints) if joints[j][1] == "prismatic"]
    rev_axes = axes[[j for _, j in rev]] if rev else np.zeros((0, 3), dtype=np.float64)
    rev_skew = np.zeros((len(rev), 3, 3), dtype=np.float64)
    if len(rev):
        rev_skew[:, 0, 1], rev_skew[:, 0, 2], rev_skew[:, 1, 2] = -rev_axes[:, 2], rev_axes[:, 1], -rev_axes[:, 0]
        rev_skew[:, 1, 0], rev_skew[:, 2, 0], rev_skew[:, 2, 1] = rev_axes[:, 2], -rev_axes[:, 1], rev_axes[:, 0]

    # 全関節インデックスで引ける歪対称行列（M1, M2 用）
    all_skew = np.zeros((len(joints), 3, 3), dtype=np.float64)
    all_skew[:, 0, 1], all_skew[:, 0, 2], all_skew[:, 1, 2] = -axes[:, 2], axes[:, 1], -axes[:, 0]
    all_skew[:, 1, 0], all_skew[:, 2, 0], all_skew[:, 2, 1] = axes[:, 2], -axes[:, 1], axes[:, 0]

    independent = [d for d, j in enumerate(dof_joints) if joints[j][7] is None]
    ind_pos = {d: k for k, d in enumerate(independent)}
    mimic_matrix = np.zeros((n_dofs, len(independent)), dtype=np.float64)
    mimic_offset = np.zeros(n_dofs, dtype=np.float64)
    for d, j in enumerate(dof_joints):
        mim = joints[j][7]
        if mim is None:
            mimic_matrix[d, ind_pos[d]] = 1.0
        else:
            ref_name, mult, offs = mim
            mimic_matrix[d, ind_pos[dof_of_name[ref_name]]] = mult
            mimic_offset[d] = offs

    seq_steps = [
        (li, link_idx[joints[parent_joint[li]][2]], parent_joint[li], joints[parent_joint[li]][1], dof_of_joint[parent_joint[li]])
        for li in order[1:]
    ]

    return {
        "joints_raw": joints,
        "link_idx": link_idx,
        "n_links": n_links,
        "n_joints": len(joints),
        "n_dofs": n_dofs,
        "depth": len(fk_levels),
        "order": order,
        "parent_joint": parent_joint,
        "dof_of_joint": dof_of_joint,
        "seq_steps": seq_steps,
        "fk_levels": fk_levels,
        "parent_frames": parent_frames,
        "child_inv": child_inv,
        "axes": axes,
        "skew": all_skew,
        "skew2": all_skew @ all_skew,
        "fk_fixed_local": parent_frames @ child_inv,
        "fk_rev_dofs": np.array([d for d, _ in rev], dtype=int),
        "fk_rev_joints": np.array([j for _, j in rev], dtype=int),
        "fk_rev_skew": rev_skew,
        "fk_rev_skew2": rev_skew @ rev_skew,
        "fk_pri_dofs": np.array([d for d, _ in pri], dtype=int),
        "fk_pri_joints": np.array([j for _, j in pri], dtype=int),
        "fk_pri_axes": axes[[j for _, j in pri]] if pri else np.zeros((0, 3), dtype=np.float64),
        "independent": np.array(independent, dtype=int),
        "mimic_matrix": mimic_matrix,
        "mimic_offset": mimic_offset,
    }


def resolve_mimic(cache: dict, q: np.ndarray) -> np.ndarray:
    """元の Script A と同一の従動関節（mimic）解決処理。"""
    return q[..., cache["independent"]] @ cache["mimic_matrix"].T + cache["mimic_offset"]


# ==============================================================================
# 比較する 4 つの順運動学実装（元の Script A 2 種＋切り分け用 2 種）
# ==============================================================================


def fk_m0_naive_orig(cache: dict, q: np.ndarray) -> np.ndarray:
    """方式 M0（元の Script A の `fk_method3_naive` そのまま）: 1 関節ずつスカラー添字ビューで計算する。"""
    joints = cache["joints_raw"]
    q = resolve_mimic(cache, np.asarray(q, dtype=np.float64))
    batch = q.shape[:-1]
    out = np.empty(batch + (cache["n_links"], 4, 4), dtype=np.float64)
    out[..., cache["order"][0], :, :] = np.eye(4)
    for li in cache["order"][1:]:
        j = cache["parent_joint"][li]
        jtype = joints[j][1]
        d = cache["dof_of_joint"][j]
        mot = np.broadcast_to(np.eye(4), batch + (4, 4)).copy()
        if jtype == "revolute":
            ax = cache["axes"][j]
            skew = np.array([[0.0, -ax[2], ax[1]], [ax[2], 0.0, -ax[0]], [-ax[1], ax[0], 0.0]], dtype=np.float64)
            ang = q[..., d][..., None, None]
            mot[..., :3, :3] = np.eye(3) + np.sin(ang) * skew + (1.0 - np.cos(ang)) * (skew @ skew)
        elif jtype == "prismatic":
            mot[..., :3, 3] = q[..., d, None] * cache["axes"][j]
        pi = cache["link_idx"][joints[j][2]]
        # `pi` は整数スカラーのため、`out[..., pi, :, :]` は新規配列を作らずビュー参照になる
        out[..., li, :, :] = out[..., pi, :, :] @ cache["parent_frames"][j] @ mot @ cache["child_inv"][j]
    return out


def fk_m1_precomp_reuse(cache: dict, q: np.ndarray) -> np.ndarray:
    """方式 M1（前計算＋作業配列再利用）: ループ内の新規配列確保をゼロにし、`out=` で 1 関節分の作業領域を使い回す。"""
    q = np.asarray(q, dtype=np.float64)
    batch = q.shape[:-1]
    out = np.empty(batch + (cache["n_links"], 4, 4), dtype=np.float64)
    out[..., cache["order"][0], :, :] = np.eye(4)
    sin_q = np.sin(q)
    omc_q = 1.0 - np.cos(q)
    eye3 = np.eye(3, dtype=np.float64)
    # ループ外で 1 関節分の作業配列 `mot`, `tmp1`, `tmp2` を 1 回だけ確保し、全関節で上書き再利用する。
    # 注意: `np.matmul(tmp, mot, out=tmp)` のように入力と `out=` に同じ配列を渡すと、
    # NumPy が上書き競合を避けるために裏で一時配列を毎回確保してしまうため、`tmp1` と `tmp2` に分ける。
    mot = np.zeros(batch + (4, 4), dtype=np.float64)
    mot[..., 3, 3] = 1.0
    tmp1 = np.empty(batch + (4, 4), dtype=np.float64)
    tmp2 = np.empty(batch + (4, 4), dtype=np.float64)
    skew, skew2, axes = cache["skew"], cache["skew2"], cache["axes"]
    pf, ci = cache["parent_frames"], cache["child_inv"]
    for li, pi, j, jtype, d in cache["seq_steps"]:
        if jtype == "revolute":
            mot[..., :3, :3] = eye3 + sin_q[..., d, None, None] * skew[j] + omc_q[..., d, None, None] * skew2[j]
            mot[..., :3, 3] = 0.0
        else:
            mot[..., :3, :3] = eye3
            mot[..., :3, 3] = q[..., d, None] * axes[j]
        np.matmul(out[..., pi, :, :], pf[j], out=tmp1)
        np.matmul(tmp1, mot, out=tmp2)
        np.matmul(tmp2, ci[j], out=out[..., li, :, :])
    return out


def fk_m2_level_simple(cache: dict, q: np.ndarray) -> np.ndarray:
    """方式 M2（深さ一括・簡略版）: `resolve_mimic` と `fk_fixed_local` 初期コピーを省いた深さ一括実装。

    前回の比較で M3（元 Script A そのまま）より速く見えていた原因を確認するための対照系列。
    """
    q = np.asarray(q, dtype=np.float64)
    batch = q.shape[:-1]
    mot = np.zeros(batch + (cache["n_joints"], 4, 4), dtype=np.float64)
    mot[..., 3, 3] = 1.0
    if len(cache["fk_pri_joints"]) == 0:
        mot[..., :3, :3] = (
            np.eye(3)
            + np.sin(q)[..., None, None] * cache["skew"]
            + (1.0 - np.cos(q))[..., None, None] * cache["skew2"]
        )
    else:
        rj, rd = cache["fk_rev_joints"], cache["fk_rev_dofs"]
        pj, pd = cache["fk_pri_joints"], cache["fk_pri_dofs"]
        if len(rj):
            ang = q[..., rd]
            mot_r = np.zeros(ang.shape + (4, 4), dtype=np.float64)
            mot_r[..., :3, :3] = (
                np.eye(3)
                + np.sin(ang)[..., None, None] * cache["fk_rev_skew"]
                + (1.0 - np.cos(ang))[..., None, None] * cache["fk_rev_skew2"]
            )
            mot_r[..., 3, 3] = 1.0
            mot[..., rj, :, :] = mot_r
        if len(pj):
            mot_p = np.zeros(batch + (len(pj), 4, 4), dtype=np.float64)
            mot_p[..., :3, :3] = np.eye(3)
            mot_p[..., :3, 3] = q[..., pd, None] * cache["fk_pri_axes"]
            mot_p[..., 3, 3] = 1.0
            mot[..., pj, :, :] = mot_p
    local = cache["parent_frames"] @ mot @ cache["child_inv"]
    out = np.empty(batch + (cache["n_links"], 4, 4), dtype=np.float64)
    out[..., cache["order"][0], :, :] = np.eye(4)
    for child, parent, joint in cache["fk_levels"]:
        out[..., child, :, :] = out[..., parent, :, :] @ local[..., joint, :, :]
    return out


def fk_m3_orig_method1(cache: dict, q: np.ndarray) -> np.ndarray:
    """方式 M3（元の Script A の `fk_method1_level_batched` 1行も省略なし）:

    `resolve_mimic`、`fk_fixed_local` の全体コピー、回転 `rj` と直動 `pj` のファンシーインデックス代入、
    および各深さでの `out[..., parent]` / `local[..., joint]` の抽出コピーをすべて元のまま実行する。
    """
    q = resolve_mimic(cache, np.asarray(q, dtype=np.float64))
    batch = q.shape[:-1]
    local = np.broadcast_to(cache["fk_fixed_local"], batch + cache["fk_fixed_local"].shape).copy()
    rj = cache["fk_rev_joints"]
    if len(rj):
        ang = q[..., cache["fk_rev_dofs"]]
        mot = np.zeros(ang.shape + (4, 4), dtype=np.float64)
        mot[..., :3, :3] = (
            np.eye(3)
            + np.sin(ang)[..., None, None] * cache["fk_rev_skew"]
            + (1.0 - np.cos(ang))[..., None, None] * cache["fk_rev_skew2"]
        )
        mot[..., 3, 3] = 1.0
        local[..., rj, :, :] = cache["parent_frames"][rj] @ mot @ cache["child_inv"][rj]
    pj = cache["fk_pri_joints"]
    if len(pj):
        mot = np.broadcast_to(np.eye(4), batch + (len(pj), 4, 4)).copy()
        mot[..., :3, 3] = q[..., cache["fk_pri_dofs"], None] * cache["fk_pri_axes"]
        local[..., pj, :, :] = cache["parent_frames"][pj] @ mot @ cache["child_inv"][pj]
    out = np.empty(batch + (cache["n_links"], 4, 4), dtype=np.float64)
    out[..., cache["order"][0], :, :] = np.eye(4)
    for child, parent, joint in cache["fk_levels"]:
        out[..., child, :, :] = out[..., parent, :, :] @ local[..., joint, :, :]
    return out


# ==============================================================================
# 東アジア文字幅対応コンソール表出力
# ==============================================================================


def _display_width(text: str) -> int:
    return sum(2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1 for ch in text)


def _pad(text: str, width: int, align: str = "left") -> str:
    gap = max(0, width - _display_width(text))
    return (" " * gap + text) if align == "right" else (text + " " * gap)


def print_aligned_table(headers: list[str], rows: list[list[str]], aligns: list[str]) -> None:
    """日本語全角文字を含んでも列罫線が崩れない標準ライブラリのみの表フォーマッタ。"""
    widths = [max(_display_width(h), *(_display_width(r[i]) for r in rows)) for i, h in enumerate(headers)]
    sep = "+-" + "-+-".join("-" * w for w in widths) + "-+"
    print(sep)
    print("| " + " | ".join(_pad(h, widths[i], "left") for i, h in enumerate(headers)) + " |")
    print(sep.replace("-", "="))
    for row in rows:
        print("| " + " | ".join(_pad(row[i], widths[i], aligns[i]) for i in range(len(headers))) + " |")
    print(sep)


# ==============================================================================
# 診断 1: 事前確保バッファ再利用 vs 毎回新規確保のサイズ別単価計測（48 KB 〜 144 MB）
# ==============================================================================


def run_alloc_vs_reuse_diagnostic() -> None:
    """4x4 行列積の配列サイズだけを変え、キャッシュ影響と新規メモリ確保コストを実測で切り分ける。"""
    print("\n=== [診断 1] 4x4 行列積 1 回あたりの時間 [ns]：事前確保再利用 (out=) vs 毎回新規確保 (c = a @ b) ===")
    print("見方: 30 MB 付近で再利用版も跳ねれば L3 キャッシュ律速、約 1 MB で新規確保版だけ跳ねれば OS ページ確保律速。")
    rng = np.random.default_rng(0)
    headers = ["要素数M", "合計メモリ", "再利用(out=)[ns]", "毎回新規確保[ns]", "新規確保の悪化率"]
    aligns = ["right", "right", "right", "right", "right"]
    rows: list[list[str]] = []
    for m_count in (128, 512, 2048, 8192, 32768, 131072, 393216):
        a = rng.standard_normal((m_count, 4, 4))
        b = rng.standard_normal((m_count, 4, 4))
        out = np.empty_like(a)
        total_bytes = a.nbytes * 3
        mem_str = f"{total_bytes / 1024:.0f} KB" if total_bytes < 1024 * 1024 else f"{total_bytes / (1024 * 1024):.1f} MB"
        reps = max(4, min(400, 262144 // m_count))

        np.matmul(a, b, out=out)
        t_reuse = []
        for _ in range(5):
            t0 = time.perf_counter()
            for _ in range(reps):
                np.matmul(a, b, out=out)
            t_reuse.append((time.perf_counter() - t0) * 1e9 / (reps * m_count))

        _ = a @ b
        t_alloc = []
        for _ in range(5):
            t0 = time.perf_counter()
            for _ in range(reps):
                _ = a @ b
            t_alloc.append((time.perf_counter() - t0) * 1e9 / (reps * m_count))

        ns_r = float(np.median(t_reuse))
        ns_a = float(np.median(t_alloc))
        diff_pct = (ns_a / ns_r - 1.0) * 100.0
        rows.append([str(m_count), mem_str, f"{ns_r:.1f}", f"{ns_a:.1f}", f"{diff_pct:+.1f}%"])
    print_aligned_table(headers, rows, aligns)


# ==============================================================================
# 診断 2: NumPy の裏側を暗記せずに「どの行がメモリ確保したか」を特定する観測器
# ==============================================================================


def inspect_allocations_by_line(fn: Callable, *args, target_filename: str | None = None) -> tuple[float, list[tuple[int, int, float, str]]]:
    """関数 `fn(*args)` を 1 回実行する間に発生したメモリ確保をソース行単位で集計する。

    注意: `tracemalloc.Snapshot.compare_to` は「実行後に生き残っているブロック」しか出さないため、
    関数内部で作られてすぐ捨てられる一時配列を取り逃がす。
    そのため、この関数では以下の 2 つを組み合わせて観測する:
      - 関数全体のピーク一時メモリ [MB]（作られてすぐ消えた一時配列も含む真の最大値）
      - 各行を実行する前後のピーク増加分（ここでは簡易に行単位トレースを使って一時配列も捕捉する）
    """
    fname = os.path.abspath(target_filename or __file__)
    line_stats: dict[int, list[float]] = {}  # lineno -> [alloc_events, total_peak_delta_bytes]

    # Python の sys.settrace で対象ファイル内の各行を実行するたびに tracemalloc のピーク増分を記録する。
    # これにより、`c = a @ b` のように同じ行の中で確保されて次行で解放される一時配列も 1 行ずつ確実に捕まえられる。
    state = {"prev_line": None}

    def tracer(frame, event, _arg):
        if os.path.abspath(frame.f_code.co_filename) != fname:
            return None
        if event in ("line", "return"):
            if state["prev_line"] is not None:
                cur, peak = tracemalloc.get_traced_memory()
                delta = peak - cur_before[0]
                if delta > 0:
                    entry = line_stats.setdefault(state["prev_line"], [0, 0.0])
                    entry[0] += 1
                    entry[1] += delta
            cur_now, _ = tracemalloc.get_traced_memory()
            cur_before[0] = cur_now
            tracemalloc.reset_peak()
            state["prev_line"] = frame.f_lineno if event == "line" else None
        return tracer

    fn(*args)  # 初回ウォームアップ
    tracemalloc.start()
    cur_before = [tracemalloc.get_traced_memory()[0]]
    tracemalloc.reset_peak()
    old_trace = sys.gettrace()
    sys.settrace(tracer)
    try:
        fn(*args)
    finally:
        sys.settrace(old_trace)
        tracemalloc.stop()

    # 関数全体のピーク値も別途 1 回素直に測る
    tracemalloc.start()
    fn(*args)
    _, total_peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()

    results: list[tuple[int, int, float, str]] = []
    for lineno, (cnt, total_b) in sorted(line_stats.items(), key=lambda kv: kv[1][1], reverse=True):
        code_line = linecache.getline(fname, lineno).strip()
        results.append((lineno, int(cnt), total_b / 1024.0, code_line))
    return total_peak / (1024.0 * 1024.0), results


def run_line_allocation_diagnostic() -> None:
    """48軸・8股分岐・N=1024 において、M1(再利用) と M3(元方法1そのまま) のどの行が何 KB 確保しているかを表示する。"""
    print("\n=== [診断 2] 行別メモリ確保インスペクタ（48軸・8股分岐, N=1024 で 1 回呼び出したときの行別一時確保量） ===")
    print("見方: どの演算がメモリ確保するかを暗記しなくても、合計確保量[KB]が大きい行を見れば犯人が一目でわかる。")
    links, joints = TOPOLOGY_REGISTRY["branch8_48"][0]()
    cache = build_fk_cache(links, joints)
    q = np.random.default_rng(42).uniform(-0.8, 0.8, size=(1024, cache["n_dofs"]))

    for title, fn in [
        ("M1前計算+再利用 (fk_m1_precomp_reuse)", fk_m1_precomp_reuse),
        ("M3元方法1そのまま (fk_m3_orig_method1)", fk_m3_orig_method1),
    ]:
        peak_mb, line_rows = inspect_allocations_by_line(fn, cache, q)
        print(f"\n  >> {title} | 関数全体のピーク一時メモリ: {peak_mb:.2f} MB")
        headers = ["行番号", "実行回数", "累積確保量[KB]", "該当コード"]
        aligns = ["right", "right", "right", "left"]
        rows = [
            [str(ln), str(cnt), f"{kb:,.1f}", code[:68]]
            for ln, cnt, kb, code in line_rows[:6]
        ]
        print_aligned_table(headers, rows, aligns)


# ==============================================================================
# 本計測（少軸直列〜多軸分岐 × バッチサイズ N）
# ==============================================================================


def measure_clean_and_memory(fn: Callable, cache: dict, q: np.ndarray, reps: int) -> tuple[np.ndarray, float, float]:
    """純粋実行時間（tracemalloc オフ・5 セット中央値 [ms]）とピーク一時メモリ（[MB]）を分離計測する。"""
    ref = fn(cache, q)
    samples = []
    for _ in range(5):
        t0 = time.perf_counter()
        for _ in range(reps):
            fn(cache, q)
        samples.append((time.perf_counter() - t0) * 1e3 / reps)
    dt_ms = float(np.median(samples))

    tracemalloc.start()
    fn(cache, q)
    _, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    return ref, dt_ms, peak / (1024.0 * 1024.0)


def main() -> None:
    parser = argparse.ArgumentParser(description="CPU NumPy FK 要因分解・境界探索・メモリ確保診断スクリプト")
    parser.add_argument("--topo", nargs="+", choices=list(TOPOLOGY_REGISTRY), default=list(TOPOLOGY_REGISTRY))
    parser.add_argument("--batch", nargs="+", type=int, default=[1, 16, 64, 256, 1024, 4096])
    parser.add_argument("--skip-diag", action="store_true", help="冒頭のメモリ確保診断 1・2 をスキップしてトポロジ比較表のみ出力する")
    args = parser.parse_args()

    print(f"実行環境: Python {sys.version.split()[0]} / NumPy {np.__version__} / {platform.platform()}")
    print("計測ルール: 時間は tracemalloc オフ（5セット中央値 [ms]）、メモリは 1 回呼び出しピーク値 [MB]")

    if not args.skip_diag:
        run_alloc_vs_reuse_diagnostic()
        run_line_allocation_diagnostic()

    rng = np.random.default_rng(2026)
    headers = [
        "N",
        "M0素朴(元3)[ms]",
        "M1再利用[ms]",
        "M2簡略一括[ms]",
        "M3元方法1[ms]",
        "元3 vs 元1",
        "M0メモリ[MB]",
        "M3メモリ[MB]",
    ]
    aligns = ["right", "right", "right", "right", "right", "left", "right", "right"]

    print("\n=== [本計測] ロボット構造（少軸直列〜多軸分岐）× 同時姿勢数 N の境界探索 ===")
    for key in args.topo:
        builder_fn, label = TOPOLOGY_REGISTRY[key]
        links, joints = builder_fn()
        cache = build_fk_cache(links, joints)
        print(f"\n[{key}] {label}")
        rows: list[list[str]] = []
        for n_batch in args.batch:
            reps = (
                150
                if n_batch <= 1
                else (60 if n_batch <= 16 else (30 if n_batch <= 64 else (12 if n_batch <= 256 else (6 if n_batch <= 1024 else 3))))
            )
            q = rng.uniform(-0.8, 0.8, size=(n_batch, cache["n_dofs"]))
            r0, t0, m0 = measure_clean_and_memory(fk_m0_naive_orig, cache, q, reps)
            r1, t1, _ = measure_clean_and_memory(fk_m1_precomp_reuse, cache, q, reps)
            r2, t2, _ = measure_clean_and_memory(fk_m2_level_simple, cache, q, reps)
            r3, t3, m3 = measure_clean_and_memory(fk_m3_orig_method1, cache, q, reps)
            assert float(np.max(np.abs(r0 - r1))) < 1e-12
            assert float(np.max(np.abs(r0 - r2))) < 1e-12
            assert float(np.max(np.abs(r0 - r3))) < 1e-12
            winner = f"元3勝 ({t3 / t0:.2f}x速)" if t0 < t3 else f"元1勝 ({t0 / t3:.2f}x速)"
            rows.append([
                str(n_batch),
                f"{t0:.3f}",
                f"{t1:.3f}",
                f"{t2:.3f}",
                f"{t3:.3f}",
                winner,
                f"{m0:.3f}",
                f"{m3:.3f}",
            ])
        print_aligned_table(headers, rows, aligns)


if __name__ == "__main__":
    main()
