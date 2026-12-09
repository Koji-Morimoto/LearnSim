"""DOF (可動関節軸) 入力の正規化・角度単位換算・可動範囲リミット検査・高速名前バインダー。

`GeometricRobot` 本体から「辞書・軸名リスト・インデックス配列・`ignore_unknown`・`clip_length`・角度単位・
可動範囲ポリシーの分岐」を分離し、`robot.py` が中核の運動学・パイプライン制御だけに集中できるようにするモジュール。
"""

from __future__ import annotations

import dataclasses
from typing import TYPE_CHECKING, Literal, Mapping, Sequence, get_args

import numpy as np

from ..model import AngleUnit, GeometricJointSpec
from ..model.command import check_angle_unit

if TYPE_CHECKING:
    from .robot import GeometricRobot

__all__ = [
    "LimitPolicy",
    "GeometricLimitViolation",
    "GeometricDofBinder",
    "log_warn",
    "as_indices",
    "compute_unit_scale",
    "resolve_dof_selector",
    "normalize_dof_positions_input",
    "apply_dof_limits",
    "collect_limit_violations",
]

LimitPolicy = Literal["clip", "reject", "warn", "error", "ignore"]


def log_warn(message: str) -> None:
    """Kit 起動中は `carb.log_warn`、純 Python 単体テスト中は標準出力へ警告を出す。"""
    try:
        import carb

        carb.log_warn(f"[myext.robot.geometric_newton_clean] {message}")
    except ImportError:
        print(f"[myext.robot.geometric_newton_clean] 警告: {message}")


def as_indices(indices, count: int) -> np.ndarray:
    """`None`・整数・スライス風シーケンスを `0..count-1` (負数添字対応) の 1 次元整数配列へ変換する。"""
    if indices is None:
        return np.arange(count, dtype=int)
    out = np.atleast_1d(np.asarray(indices, dtype=int))
    if out.size and (out.min() < -count or out.max() >= count):
        raise IndexError(f"番号が範囲外: {out.tolist()}(個数 {count})")
    return out


def compute_unit_scale(
    revolute_mask: np.ndarray,
    idx: np.ndarray,
    effective_unit: AngleUnit,
) -> np.ndarray | None:
    """入力値に掛けると内部単位 (回転=rad, 直動=m) になる換算係数を返す。`"rad"` なら乗算省略のため `None`。"""
    if effective_unit == "rad":
        return None
    return np.where(revolute_mask[idx], np.pi / 180.0, 1.0)


def resolve_dof_selector(
    dof_indices,
    dof_names: str | Sequence[str] | None,
    num_dofs: int,
    name_to_idx: dict[str, int],
    all_dof_names: Sequence[str],
) -> np.ndarray:
    """`dof_indices` または `dof_names` を DOF 番号配列へ解決する (`dof_indices` 単独時は辞書引きゼロ)。"""
    if dof_names is None:
        return as_indices(dof_indices, num_dofs)
    if dof_indices is not None:
        raise ValueError("dof_indices と dof_names は同時に指定できない")
    names = [dof_names] if isinstance(dof_names, str) else list(dof_names)
    missing = [n for n in names if n not in name_to_idx]
    if missing:
        raise KeyError(f"存在しない DOF 名: {missing} (利用可能: {list(all_dof_names)})")
    return np.fromiter((name_to_idx[n] for n in names), dtype=int, count=len(names))


def normalize_dof_positions_input(
    positions,
    *,
    dof_indices,
    dof_names: str | Sequence[str] | None,
    num_dofs: int,
    name_to_idx: dict[str, int],
    all_dof_names: Sequence[str],
    ignore_unknown: bool,
    clip_length: bool,
) -> tuple[np.ndarray, np.ndarray] | None:
    """配列・辞書・`dof_names` 指定の関節入力を `(対象 DOF 番号配列 idx, 入力値配列 values)` へ正規化する。

    更新対象が 0 軸になる場合 (空辞書や `ignore_unknown=True` で全軸未一致のとき) は `None` を返す。
    毎フレーム呼ばれる最速ホットパス (`dof_names is None` かつ非辞書) を先頭で即座に処理する。
    """
    if dof_names is None and not isinstance(positions, Mapping):
        idx = as_indices(dof_indices, num_dofs)
        values = np.asarray(positions, dtype=float).reshape(-1)
        if values.shape[0] != idx.shape[0]:
            if not clip_length:
                raise ValueError(f"positions の個数 {values.shape[0]} が DOF の個数 {idx.shape[0]} と合わない")
            n = min(values.shape[0], idx.shape[0])
            if n == 0:
                return None
            return idx[:n], values[:n]
        return idx, values

    if isinstance(positions, Mapping):
        if dof_indices is not None or dof_names is not None:
            raise ValueError("positions に辞書を渡すときは dof_indices / dof_names を併用できない")
        if not positions:
            return None
        if ignore_unknown:
            matched = [(name_to_idx[k], v) for k, v in positions.items() if k in name_to_idx]
            if not matched:
                return None
            idx = np.fromiter((i for i, _ in matched), dtype=int, count=len(matched))
            values = np.fromiter((v for _, v in matched), dtype=float, count=len(matched))
            return idx, values
        keys = list(positions.keys())
        missing = [k for k in keys if k not in name_to_idx]
        if missing:
            raise KeyError(f"存在しない DOF 名: {missing} (利用可能: {list(all_dof_names)})")
        idx = np.fromiter((name_to_idx[k] for k in keys), dtype=int, count=len(keys))
        values = np.fromiter((positions[k] for k in keys), dtype=float, count=len(keys))
        return idx, values

    if dof_indices is not None:
        raise ValueError("dof_indices と dof_names は同時に指定できない")
    names = [dof_names] if isinstance(dof_names, str) else list(dof_names)
    raw_values = np.asarray(positions, dtype=float).reshape(-1)
    if raw_values.shape[0] != len(names):
        if not clip_length:
            raise ValueError(f"positions の個数 {raw_values.shape[0]} が DOF の個数 {len(names)} と合わない")
        n = min(raw_values.shape[0], len(names))
        if n == 0:
            return None
        raw_values = raw_values[:n]
        names = names[:n]
    if ignore_unknown:
        keep_src = [i for i, n in enumerate(names) if n in name_to_idx]
        if not keep_src:
            return None
        idx = np.fromiter((name_to_idx[names[i]] for i in keep_src), dtype=int, count=len(keep_src))
        return idx, raw_values[keep_src]
    missing = [n for n in names if n not in name_to_idx]
    if missing:
        raise KeyError(f"存在しない DOF 名: {missing} (利用可能: {list(all_dof_names)})")
    idx = np.fromiter((name_to_idx[n] for n in names), dtype=int, count=len(names))
    return idx, raw_values


def apply_dof_limits(
    values_rad: np.ndarray,
    idx: np.ndarray,
    *,
    current_q: np.ndarray,
    last_requested_q: np.ndarray,
    lower: np.ndarray,
    upper: np.ndarray,
    dof_names: Sequence[str],
    policy: LimitPolicy,
) -> np.ndarray:
    """`LimitPolicy` に従って可動範囲を適用し、適用後の内部単位配列を返す (`last_requested_q` も更新する)。"""
    last_requested_q[idx] = values_rad
    if policy == "ignore":
        return values_rad
    lo, hi = lower[idx], upper[idx]
    outside = (values_rad < lo - 1e-12) | (values_rad > hi + 1e-12)
    if outside.any():
        if policy == "reject":
            return current_q[idx].copy()
        if policy in ("warn", "error"):
            bad = dict(zip([dof_names[i] for i in idx[outside]], values_rad[outside].tolist()))
            message = f"可動範囲の外の値(ラジアン): {bad}"
            if policy == "error":
                raise ValueError(message)
            log_warn(message + "(範囲内に切り詰めた)")
    return np.clip(values_rad, lo, hi)


@dataclasses.dataclass(frozen=True)
class GeometricLimitViolation:
    """関節リミットに到達・超過している 1 軸の詳細情報 (リミット到達リンクの着色・UI 警告用途)。"""

    dof_index: int
    dof_name: str
    joint_name: str
    child_link: str
    child_link_path: str | None
    parent_link: str
    side: Literal["lower", "upper"]
    requested_value: float
    actual_value: float
    lower_limit: float
    upper_limit: float
    exceeded: bool
    at_limit: bool


def collect_limit_violations(
    dof_joints: Sequence[GeometricJointSpec],
    *,
    current_q: np.ndarray,
    last_requested_q: np.ndarray,
    lower: np.ndarray,
    upper: np.ndarray,
    link_path_map: Mapping[str, str],
    scale: np.ndarray | None,
    atol: float = 1e-6,
    include_at_limit: bool = True,
) -> list[GeometricLimitViolation]:
    """可動範囲の上下限に到達または超過している全 DOF の `GeometricLimitViolation` 一覧を返す。"""
    n = len(dof_joints)
    if n == 0:
        return []
    out: list[GeometricLimitViolation] = []
    for d, js in enumerate(dof_joints):
        lo = float(lower[d])
        hi = float(upper[d])
        req = float(last_requested_q[d])
        act = float(current_q[d])
        has_lo = bool(np.isfinite(lo))
        has_hi = bool(np.isfinite(hi))
        exc_lo = has_lo and (req < lo - atol or act < lo - atol)
        exc_hi = has_hi and (req > hi + atol or act > hi + atol)
        at_lo = has_lo and (act <= lo + atol)
        at_hi = has_hi and (act >= hi - atol)
        side: Literal["lower", "upper"] | None = None
        exceeded = False
        at_limit = False
        if exc_lo or (include_at_limit and at_lo):
            side = "lower"
            exceeded = exc_lo
            at_limit = at_lo or exc_lo
        elif exc_hi or (include_at_limit and at_hi):
            side = "upper"
            exceeded = exc_hi
            at_limit = at_hi or exc_hi
        if side is None:
            continue
        inv = 1.0 if scale is None else (1.0 / float(scale[d]))
        out.append(
            GeometricLimitViolation(
                dof_index=d,
                dof_name=js.name,
                joint_name=js.name,
                child_link=js.child_link,
                child_link_path=link_path_map.get(js.child_link),
                parent_link=js.parent_link,
                side=side,
                requested_value=req * inv,
                actual_value=act * inv,
                lower_limit=(lo * inv) if has_lo else lo,
                upper_limit=(hi * inv) if has_hi else hi,
                exceeded=exceeded,
                at_limit=at_limit,
            )
        )
    return out


class GeometricDofBinder:
    """VariantSet 切替で DOF 数や並びが変わっても安全かつ高速に配列書き込みできる名前バインダー。

    内部に `(structure_version, src_indices, dst_indices)` を NumPy 整数配列としてキャッシュするため、
    定常フレームの `set_positions(values)` は整数比較 1 回だけで辞書引きゼロの配列速度で動作する。
    """

    def __init__(self, robot: "GeometricRobot", dof_names: Sequence[str], *, ignore_unknown: bool = True) -> None:
        self._robot = robot
        self._requested_names: tuple[str, ...] = tuple(dof_names)
        self._ignore_unknown = bool(ignore_unknown)
        self._version: int = -1
        self._src_idx: np.ndarray = np.zeros(0, dtype=int)
        self._dst_idx: np.ndarray = np.zeros(0, dtype=int)
        self._active_names: tuple[str, ...] = ()
        self._missing_names: tuple[str, ...] = ()
        self._rebind()

    def _rebind(self) -> None:
        self._robot._ensure_current()
        ver = self._robot.structure_version
        if ver == self._version:
            return
        name_to_idx = self._robot._dof_name_to_idx
        src: list[int] = []
        dst: list[int] = []
        active: list[str] = []
        missing: list[str] = []
        for i, nm in enumerate(self._requested_names):
            idx = name_to_idx.get(nm)
            if idx is None:
                missing.append(nm)
            else:
                src.append(i)
                dst.append(idx)
                active.append(nm)
        if missing and not self._ignore_unknown:
            raise KeyError(f"現在のロボット構成に存在しない DOF 名: {missing} (利用可能: {self._robot.dof_names})")
        self._src_idx = np.asarray(src, dtype=int)
        self._dst_idx = np.asarray(dst, dtype=int)
        self._active_names = tuple(active)
        self._missing_names = tuple(missing)
        self._version = ver

    @property
    def requested_names(self) -> tuple[str, ...]:
        return self._requested_names

    @property
    def active_names(self) -> tuple[str, ...]:
        self._rebind()
        return self._active_names

    @property
    def missing_names(self) -> tuple[str, ...]:
        self._rebind()
        return self._missing_names

    def set_positions(self, values, *, unit: AngleUnit | None = None) -> None:
        self._rebind()
        arr = np.asarray(values, dtype=float).reshape(-1)
        if arr.shape[0] != len(self._requested_names):
            raise ValueError(f"values の個数 {arr.shape[0]} がバインド軸数 {len(self._requested_names)} と合わない")
        if len(self._dst_idx) == 0:
            return
        self._robot.set_dof_positions(arr[self._src_idx], dof_indices=self._dst_idx, unit=unit)

    def get_positions(self, *, fill_value: float = float("nan"), unit: AngleUnit | None = None) -> np.ndarray:
        self._rebind()
        out = np.full(len(self._requested_names), float(fill_value), dtype=float)
        if len(self._dst_idx) > 0:
            out[self._src_idx] = self._robot.get_dof_positions(dof_indices=self._dst_idx, unit=unit)
        return out


def validate_limit_policy(value: str) -> LimitPolicy:
    if value not in get_args(LimitPolicy):
        raise ValueError(f"limit_policy は {get_args(LimitPolicy)} のどれか: {value!r}")
    return value  # type: ignore[return-value]


def validate_angle_unit(value: str) -> AngleUnit:
    return check_angle_unit(value)
