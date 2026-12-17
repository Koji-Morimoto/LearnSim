"""DOF (可動関節軸) 入力の正規化・角度単位換算・可動範囲リミット検査・高速名前バインダー。

このモジュールの役割:
    `GeometricRobot.set_dof_positions()` や `get_dof_positions()` に渡される多様なユーザー入力
    (NumPy 配列・Python リスト・`{軸名: 値}` の辞書・`dof_names=` 部分指定・`"deg"` 度数法入力) を、
    運動学エンジンがそのまま扱える **「対象 DOF 番号配列 `idx` と内部単位 (`rad` / `m`) の値配列 `values`」** へ
    統一変換する責務と、可動範囲 (`limit_policy`) の適用・超過検査を担当する。

ホットパス設計 (なぜ分岐の順番にこだわっているか):
    毎フレームの制御ループで最も頻繁に呼ばれる `robot.set_dof_positions(q_array)` (全軸または事前取得済み `dof_indices` 配列)
    の経路では、辞書の生成や文字列検索を一切行わず、`normalize_dof_positions_input()` の先頭 `if` ブロックだけで
    即座に `(idx, values)` を返せる順序にしている。
    VariantSet 切替で軸数が変わるロボットを毎フレーム名前ベースで駆動したい場合は、`GeometricDofBinder` を使うと
    構造が変わったフレームだけ名前解決を行い、通常フレームは整数インデックス配列のみで高速動作する。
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
    "subscribe_kit_update",
    "as_indices",
    "compute_unit_scale",
    "resolve_dof_selector",
    "normalize_dof_positions_input",
    "apply_dof_limits",
    "collect_limit_violations",
    "validate_limit_policy",
    "validate_angle_unit",
]

# 関節の可動範囲 (lower / upper) を超える値が入力されたときの振る舞い:
#   - "clip"   : 上下限で切り詰めて適用する (既定)
#   - "reject" : 超えた呼び出しでは更新対象軸を現在値のまま維持する
#   - "warn"   : 警告ログを出したうえで上下限に切り詰める
#   - "error"  : ValueError を送出して停止する
#   - "ignore" : 可動範囲を無視して入力値をそのまま適用する
LimitPolicy = Literal["clip", "reject", "warn", "error", "ignore"]


def log_warn(message: str) -> None:
    """Kit 起動中は `carb.log_warn`、Kit 外の単体テスト中は標準出力へ警告メッセージを出力する。"""
    try:
        import carb

        carb.log_warn(f"[myext.robot.geometric_newton_moreclean] {message}")
    except ImportError:
        print(f"[myext.robot.geometric_newton_moreclean] 警告: {message}")


def subscribe_kit_update(callback, stream_name: str):
    """Kit アプリ起動中であれば毎フレームの `update_event_stream` を購読し、Kit 未起動 (`tests_pure`) では `None` を返す。

    なぜ `ImportError` だけでなく `RuntimeError` も捕捉するのか:
        `python.bat` 単体実行 (`SimulationApp` 未起動) では `omni.kit.app` の Python ラッパー自体は import できるが、
        Carbonite カーネルに `omni::kit::IApp` プラグインがロードされていないため `get_app()` が `RuntimeError` を送出する。
    """
    try:
        import omni.kit.app

        app = omni.kit.app.get_app()
    except (ImportError, RuntimeError):
        return None
    if app is None:
        return None
    return app.get_update_event_stream().create_subscription_to_pop(callback, name=stream_name)


def as_indices(indices, count: int) -> np.ndarray:
    """`None`・単一整数・整数列を、要素数 `count` に対する 1 次元整数インデックス配列へ正規化する。

    Args:
        indices: `None` (全要素 `0..count-1` を意味する)、整数、または整数シーケンス (`-count <= i < count`)。
        count: 対象配列の全要素数。

    Returns:
        1 次元 `np.ndarray` (`dtype=int`)。
    """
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
    """外部入力値に掛けると内部標準単位 (回転関節=`rad`, 直動関節=`m`) へ揃う換算係数配列を返す。

    なぜ直動関節 (`prismatic`) と回転関節 (`revolute`) が混在しても安全なのか:
        `revolute_mask[idx]` が `True` の軸だけに `pi / 180.0` を掛け、直動関節 (`False`) には `1.0` を掛けるため、
        `unit="deg"` を指定しても直動関節のメートル値が誤って角度換算されることはない。
        なお `effective_unit == "rad"` のときは無駄な配列乗算自体をスキップできるよう `None` を返す。
    """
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
    """読み取り系 API (`get_dof_positions` 等) で指定された `dof_indices` または `dof_names` を DOF 番号配列へ変換する。"""
    # 最頻パス: `dof_names` 未指定時は辞書アクセスを行わずインデックス検証のみで返す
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
    """`set_dof_positions()` への 3 種類の入力形式を `(対象 DOF 番号配列 idx, 入力値配列 values)` へ正規化する。

    受け付ける 3 種類の形式:
        パターン A (最速ホットパス): `positions` が数値配列で `dof_names=None` (`dof_indices` は `None` または整数配列)。
        パターン B (辞書指定)      : `positions` が `{"shoulder_pan_joint": 0.5, ...}` の `Mapping`。
        パターン C (名前リスト指定): `positions` が数値配列で `dof_names=["joint1", "joint3"]`。

    Returns:
        `(idx, values)` のタプル。空辞書や `ignore_unknown=True` で一致軸が 0 個だった場合は更新不要を示す `None`。
    """
    # --- パターン A: 数値配列 + インデックス指定 (毎フレーム制御ループの標準ホットパス) ---
    if dof_names is None and not isinstance(positions, Mapping):
        idx = as_indices(dof_indices, num_dofs)
        values = np.asarray(positions, dtype=float).reshape(-1)
        if values.shape[0] != idx.shape[0]:
            if not clip_length:
                raise ValueError(f"positions の個数 {values.shape[0]} が DOF の個数 {idx.shape[0]} と合わない")
            # `clip_length=True` は Variant 切替で一時的に軸数が減ったロボットへ固定長配列を流し込む用途向け
            n = min(values.shape[0], idx.shape[0])
            if n == 0:
                return None
            return idx[:n], values[:n]
        return idx, values

    # --- パターン B: `{DOF名: 関節値}` の辞書入力 ---
    if isinstance(positions, Mapping):
        if dof_indices is not None or dof_names is not None:
            raise ValueError("positions に辞書を渡すときは dof_indices / dof_names を併用できない")
        if not positions:
            return None
        if ignore_unknown:
            # 現在の Variant に存在しない軸名は無視し、存在する軸だけを抽出する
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

    # --- パターン C: 数値配列 + `dof_names` による対象軸名指定 ---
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
    """指定された `LimitPolicy` に従って可動範囲を検査・適用し、実際に採用する関節値配列 (`rad`/`m`) を返す。

    なぜ `last_requested_q` を切り詰め前に記録するのか:
        `policy="clip"` で上限に張り付いた後でも、「ユーザーが上限ぴったりの値を要求したのか (`exceeded=False`)」
        「上限を超える値を要求して切り詰められたのか (`exceeded=True`)」を `get_limit_violations()` で区別できるようにするため。
    """
    last_requested_q[idx] = values_rad
    if policy == "ignore":
        return values_rad
    lo, hi = lower[idx], upper[idx]
    # 浮動小数点の丸め誤差 (`1e-12`) で上限ちょうどが誤って超過扱いにならないよう微小マージンを設ける
    outside = (values_rad < lo - 1e-12) | (values_rad > hi + 1e-12)
    if outside.any():
        if policy == "reject":
            # 1 軸でも範囲外があれば更新対象軸すべてを元の値のまま据え置く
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
    """関節リミットに到達または超過している 1 軸の詳細情報 (GUI でのリンク警告色表示やデバッグ用)。"""

    dof_index: int  # ロボット全体の `dof_names` 内での 0 始まり番号
    dof_name: str  # 可動関節名
    joint_name: str  # `GeometricJointSpec.name`
    child_link: str  # この関節が駆動する子リンク名 (警告ハイライト対象リンク)
    child_link_path: str | None  # 子リンクの USD prim パス (prim を持たない仮想リンクなら `None`)
    parent_link: str  # 親リンク名
    side: Literal["lower", "upper"]  # 下限側 (`"lower"`) か上限側 (`"upper"`) か
    requested_value: float  # ユーザーが直近に要求した値 (呼び出し時の `unit` 換算後)
    actual_value: float  # 切り詰め等の後に現在設定されている実値 (呼び出し時の `unit` 換算後)
    lower_limit: float  # 下限値 (呼び出し時の `unit` 換算後)
    upper_limit: float  # 上限値 (呼び出し時の `unit` 換算後)
    exceeded: bool  # 要求値または実値がリミットを外側に超えていたか (`True`=超過)
    at_limit: bool  # 現在値がリミット端 (`atol` 以内) に張り付いているか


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
    """全 DOF を走査し、可動範囲の上下限に到達または超過している軸の `GeometricLimitViolation` 一覧を返す。"""
    n = len(dof_joints)
    if n == 0:
        return []
    out: list[GeometricLimitViolation] = []
    for d, js in enumerate(dof_joints):
        lo = float(lower[d])
        hi = float(upper[d])
        req = float(last_requested_q[d])
        act = float(current_q[d])
        # 無限回転関節 (`-inf` / `+inf`) はリミット無しのため判定対象から外す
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
        # 内部単位 (`rad`) から呼び出し側が指定した表示単位 (`deg` 等) へ戻す逆数係数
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
    """VariantSet 切替で DOF 数や並び順が変わっても、安全かつ辞書引きゼロで配列駆動するための名前バインダー。

    使い方と仕組み:
        1. 初期化時に `binder = robot.bind_dofs(["joint1", "finger_joint"], ignore_unknown=True)` のように、
           制御側が送りたい固定の軸名リストを登録する。
        2. `_rebind()` が現在のロボット構成と照合し、入力配列側の添字 `_src_idx` とロボット `_q` 側の添字 `_dst_idx`
           の対応表 (NumPy 整数配列) を計算して `self._version = robot.structure_version` と共にキャッシュする。
        3. 毎フレームの `binder.set_positions(values)` では、`robot.structure_version == self._version` の整数比較 1 回だけで
           キャッシュ済み `_src_idx` -> `_dst_idx` 転送を実行する。Variant 切替で `structure_version` が進んだフレームだけ
           自動的に対応表を作り直す。
    """

    def __init__(self, robot: "GeometricRobot", dof_names: Sequence[str], *, ignore_unknown: bool = True) -> None:
        self._robot = robot
        self._requested_names: tuple[str, ...] = tuple(dof_names)
        self._ignore_unknown = bool(ignore_unknown)
        # 直近にバインド表を構築したときの `robot.structure_version` (未構築は `-1`)
        self._version: int = -1
        # 呼び出し側 `values` 配列から取り出す位置のインデックス配列
        self._src_idx: np.ndarray = np.zeros(0, dtype=int)
        # `robot._q` 側へ書き込む位置のインデックス配列
        self._dst_idx: np.ndarray = np.zeros(0, dtype=int)
        self._active_names: tuple[str, ...] = ()
        self._missing_names: tuple[str, ...] = ()
        self._rebind()

    def _rebind(self) -> None:
        """ロボットの構造バージョンが進んでいた場合のみ、`requested_names` と現在の DOF 名の対応配列を再計算する。"""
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
        """`bind_dofs()` 作成時に指定された全軸名タプル。"""
        return self._requested_names

    @property
    def active_names(self) -> tuple[str, ...]:
        """現在の Variant 構成で実際にロボット上に存在し、読み書き対象になっている軸名タプル。"""
        self._rebind()
        return self._active_names

    @property
    def missing_names(self) -> tuple[str, ...]:
        """現在の Variant 構成では存在せずスキップされている軸名タプル。"""
        self._rebind()
        return self._missing_names

    def set_positions(self, values, *, unit: AngleUnit | None = None) -> None:
        """`requested_names` と同じ長さの配列 `values` を受け取り、現在存在する軸だけをロボットへ一括書き込みする。"""
        self._rebind()
        arr = np.asarray(values, dtype=float).reshape(-1)
        if arr.shape[0] != len(self._requested_names):
            raise ValueError(f"values の個数 {arr.shape[0]} がバインド軸数 {len(self._requested_names)} と合わない")
        if len(self._dst_idx) == 0:
            return
        self._robot.set_dof_positions(arr[self._src_idx], dof_indices=self._dst_idx, unit=unit)

    def get_positions(self, *, fill_value: float = float("nan"), unit: AngleUnit | None = None) -> np.ndarray:
        """`requested_names` の並びで現在の関節値配列を返す (現在の構成に無い軸の位置には `fill_value` を埋める)。"""
        self._rebind()
        out = np.full(len(self._requested_names), float(fill_value), dtype=float)
        if len(self._dst_idx) > 0:
            out[self._src_idx] = self._robot.get_dof_positions(dof_indices=self._dst_idx, unit=unit)
        return out


def validate_limit_policy(value: str) -> LimitPolicy:
    """`limit_policy` 文字列が有効な `LimitPolicy` リテラルかを実行時に検査する。"""
    if value not in get_args(LimitPolicy):
        raise ValueError(f"limit_policy は {get_args(LimitPolicy)} のどれか: {value!r}")
    return value  # type: ignore[return-value]


def validate_angle_unit(value: str) -> AngleUnit:
    """`angle_unit` 文字列が `"rad"` または `"deg"` かを実行時に検査する。"""
    return check_angle_unit(value)
