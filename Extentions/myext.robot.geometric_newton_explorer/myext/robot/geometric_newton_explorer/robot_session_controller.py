"""`GeometricRobot` の全主要公開 API を呼び出し、実行された Python コードを記録するセッション管理モジュール。

このファイル自体が `myext.robot.geometric_newton` の実践コードサンプルになるよう、
非公開属性 (`_` 始まり) を一切使わず、公開 API のみで以下の 5 領域を実装している:
  1. 接続・幾何モード管理 (`from_articulation`, `from_mdh`, `layer.apply` / `remove`, `flush_to_usd`, `close`)
  2. 関節・部位 (Component)・リミット管理 (`set_dof_positions`, `clip_length`, `batch_update`, `get_limit_violations`)
  3. VariantSet 構成切替 (`get_variant_choices`, `get_variants`, `set_variant`, `structure_version`)
  4. 干渉・クリアランス判定と自己干渉フィルタ (`check_collisions`, `compute_clearances`, `scene.check_between`,
     `touching_pairs`, `ignore_touching_pairs`, `collision_filter.add_pair` / `remove_pair` / `remove_by_reason`,
     `draw_colliders`, `clear_collider_debug_draw`)
  5. 逆運動学 (IK) と構造 JSON 出力 (`create_ik_solver`, `solve_ik`, `describe`, `collision_filter.to_json`)
"""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass
import math
import time
from typing import Any, Iterator, Literal, Sequence

import numpy as np
from pxr import Usd

try:
    import carb.profiler as _carb_profiler
except Exception:  # pragma: no cover - 純 Python 環境フォールバック
    _carb_profiler = None

try:
    import warp as wp
except Exception:  # pragma: no cover
    wp = None  # type: ignore[assignment]


@contextmanager
def _profile_zone(name: str) -> Iterator[None]:
    """Tracy (`profilerBackend=tracy`) と Nsight Systems (`profilerBackend=nvtx`) の両方へ区間名を出力する。"""
    if _carb_profiler is not None:
        _carb_profiler.begin(1, name)
        try:
            yield
        finally:
            _carb_profiler.end(1)
    else:
        yield

from myext.robot.geometric_newton import (
    CollisionMode,
    ExecutionMode,
    GeometricCollisionPair,
    GeometricLayerOptions,
    GeometricRobot,
    GeometricRobotView,
    GeometricVisualStyle,
    IKSolverConfig,
    LimitPolicy,
    OrientationMode,
    WriteTarget,
    available_ik_solvers,
    model_to_urdf,
    transforms as tf,
)

from .stage_sample_builder import ensure_ik_target_frame, make_six_axis_mdh_parameters

GUI_CURRENT_POSE_REASON = "gui_current_pose"
GUI_MANUAL_PAIR_REASON = "gui_manual_pair"
GUI_SAMPLED_REASON = "always_touching"
AUTO_REASONS: frozenset[str] = frozenset({"adjacent", "mount", "usd_filtered_pairs"})

CollisionTargetMode = Literal["robot", "component", "between_components"]
CollisionQueryMode = Literal["check_collisions", "compute_clearances", "touching_pairs"]


@dataclass
class ConnectConfig:
    """`GeometricRobot.from_articulation` に渡す主要設定。"""

    collision_mode: CollisionMode = "none"
    write_target: WriteTarget = "fabric"
    execution_mode: ExecutionMode = "safe"
    angle_unit: Literal["deg", "rad"] = "deg"
    limit_policy: LimitPolicy = "clip"
    convex_meshes: bool = True
    auto_components: bool = True
    merge_variant_components: bool = False


@dataclass
class DofRowInfo:
    """GUI の 1 関節スライダー行を描画するための公開情報スナップショット。"""

    dof_index: int
    dof_name: str
    joint_type: str
    value: float
    lower: float
    upper: float
    unit_label: str
    is_independent: bool
    mimic_summary: str
    child_link: str
    violation_side: str | None


class RobotSessionController:
    """1 台の `GeometricRobot` インスタンスを保持し、GUI 操作と生成 Python コードを仲介するコントローラ。"""

    def __init__(self) -> None:
        self._robot: GeometricRobot | None = None
        self._prim_path: str = ""
        self._config = ConnectConfig()
        self._last_pairs: list[GeometricCollisionPair] = []
        self._last_query_summary: str = "未判定"
        self._code_history: list[str] = []
        self._latest_code: str = "# ロボットを接続すると、GUI 操作に対応する Python API コードがここに表示されます。"
        self._rng = np.random.default_rng(42)
        self._cached_ik_key: tuple[int, int, str, str, str] | None = None
        self._cached_ik_solver: Any = None
        self._view: GeometricRobotView | None = None
        self._view_paths: list[str] = []
        self._view_asset_kind: str = ""
        self._last_view_load_ms: float = 0.0
        self._last_view_hits: list[list[GeometricCollisionPair]] = []
        self._last_view_summary: str = "未判定 (「新規構築 / 差分反映」または「+N 台」を押してください)"

    # ==========================================================================
    # 状態プロパティ・実行コード履歴
    # ==========================================================================

    @property
    def robot(self) -> GeometricRobot | None:
        return self._robot

    @property
    def view(self) -> GeometricRobotView | None:
        return self._view

    @property
    def view_paths(self) -> list[str]:
        return list(self._view_paths)

    @property
    def view_asset_kind(self) -> str:
        return self._view_asset_kind

    @property
    def last_view_load_ms(self) -> float:
        return self._last_view_load_ms

    @property
    def last_view_hits(self) -> list[list[GeometricCollisionPair]]:
        return list(self._last_view_hits)

    @property
    def last_view_summary(self) -> str:
        return self._last_view_summary

    @property
    def prim_path(self) -> str:
        return self._prim_path

    @property
    def config(self) -> ConnectConfig:
        return self._config

    @property
    def last_pairs(self) -> list[GeometricCollisionPair]:
        return list(self._last_pairs)

    @property
    def last_query_summary(self) -> str:
        return self._last_query_summary

    @property
    def latest_code(self) -> str:
        return self._latest_code

    @property
    def code_history_text(self) -> str:
        return "\n\n".join(self._code_history[-12:]) if self._code_history else self._latest_code

    def _record_code(self, code: str, result_comment: str = "") -> None:
        block = f"{code}\n# -> {result_comment}" if result_comment else code
        self._latest_code = block
        if self._code_history and self._code_history[-1].splitlines()[0] == code.splitlines()[0]:
            # スライダー連続ドラッグ時に履歴が同じ関数呼び出しで埋まらないよう直近エントリを上書きする
            self._code_history[-1] = block
        else:
            self._code_history.append(block)
            if len(self._code_history) > 30:
                self._code_history = self._code_history[-30:]

    # ==========================================================================
    # ① 接続・生成・GeometricLayer 操作
    # ==========================================================================

    def close_view(self, *, remove_layer: bool = True, record_code: bool = True) -> None:
        """接続中の `GeometricRobotView` (複数台バッチ View) を閉じて共有 Sublayer と `BatchedNewtonScene` を解放する。"""
        if self._view is not None:
            try:
                self._view.close(remove_layer=remove_layer)
            except Exception:
                pass
            self._view = None
            self._view_paths = []
            self._view_asset_kind = ""
            self._last_view_hits = []
            self._last_view_summary = "View 切断済み"
            if record_code:
                self._record_code(
                    f"view.close(remove_layer={remove_layer!r})",
                    "GeometricRobotView と BatchedNewtonScene を解放し、元の USD 状態へ復元しました",
                )

    def close_robot(self, *, remove_layer: bool = True) -> None:
        """接続中の `GeometricRobot` (および残っている `GeometricRobotView`) を閉じて Sublayer と Newton シーンを解放する。"""
        self.close_view(remove_layer=remove_layer, record_code=False)
        if self._robot is not None:
            try:
                self._robot.clear_collider_debug_draw()
            except Exception:
                pass
            try:
                self._robot.close(remove_layer=remove_layer)
            except Exception:
                pass
            self._robot = None
            self._last_pairs = []
            self._cached_ik_key = None
            self._cached_ik_solver = None
            self._record_code(
                f"robot.close(remove_layer={remove_layer!r})",
                "GeometricLayer と GeometricScene を解放し、元の USD 状態へ復元しました",
            )

    def connect_articulation(self, stage: Usd.Stage, prim_path: str, cfg: ConnectConfig) -> GeometricRobot:
        """既存 USD ロボットへ `GeometricRobot.from_articulation` で接続する。"""
        self.close_robot(remove_layer=True)
        self._config = cfg
        self._prim_path = prim_path

        layer_opts = GeometricLayerOptions(layer_target="session", collision_mode=cfg.collision_mode)
        with _profile_zone("[GeometricExplorer] from_articulation"):
            robot = GeometricRobot.from_articulation(
                stage,
                prim_path,
                layer_options=layer_opts,
                write_target=cfg.write_target,
                execution_mode=cfg.execution_mode,
                angle_unit=cfg.angle_unit,
                limit_policy=cfg.limit_policy,
                convex_meshes=cfg.convex_meshes,
                auto_components=cfg.auto_components,
                merge_variant_components=cfg.merge_variant_components,
            )
        self._robot = robot
        self._record_code(
            "from myext.robot.geometric_newton import GeometricLayerOptions, GeometricRobot\n"
            f"robot = GeometricRobot.from_articulation(\n"
            f"    stage, {prim_path!r},\n"
            f"    layer_options=GeometricLayerOptions(collision_mode={cfg.collision_mode!r}),\n"
            f"    write_target={cfg.write_target!r}, execution_mode={cfg.execution_mode!r},\n"
            f"    angle_unit={cfg.angle_unit!r}, limit_policy={cfg.limit_policy!r},\n"
            f"    convex_meshes={cfg.convex_meshes!r}, auto_components={cfg.auto_components!r},\n"
            f"    merge_variant_components={cfg.merge_variant_components!r},\n"
            ")",
            f"DOFs={robot.num_dofs} (独立 {len(robot.independent_dof_indices)}), "
            f"Links={robot.num_links}, Components={robot.component_names}",
        )
        return robot

    def connect_mdh_sample(self, stage: Usd.Stage, prim_path: str, cfg: ConnectConfig) -> GeometricRobot:
        """USD アセット無しで `MDHParameters` から 6 軸ロボットを生成して接続する。"""
        self.close_robot(remove_layer=True)
        self._config = cfg
        self._prim_path = prim_path

        params = make_six_axis_mdh_parameters()
        style = GeometricVisualStyle(link_radius=0.032, joint_radius=0.042, collisions=True)
        layer_opts = GeometricLayerOptions(layer_target="session", collision_mode=cfg.collision_mode)
        robot = GeometricRobot.from_mdh(
            stage,
            params,
            prim_path,
            style=style,
            layer_options=layer_opts,
            write_target=cfg.write_target,
            execution_mode=cfg.execution_mode,
            angle_unit=cfg.angle_unit,
            limit_policy=cfg.limit_policy,
            convex_meshes=cfg.convex_meshes,
        )
        self._robot = robot
        self._record_code(
            "from myext.robot.geometric_newton import GeometricRobot, GeometricVisualStyle\n"
            f"robot = GeometricRobot.from_mdh(\n"
            f"    stage, mdh_params, {prim_path!r},\n"
            f"    style=GeometricVisualStyle(collisions=True),\n"
            f"    write_target={cfg.write_target!r}, angle_unit={cfg.angle_unit!r},\n"
            ")",
            f"MDH パラメータから {robot.num_dofs} 軸・{robot.num_links} リンクを新規生成しました (UsdPhysics.Scene 不要)",
        )
        return robot

    def set_geometric_layer_applied(self, apply: bool) -> bool:
        """`robot.layer.apply()` / `robot.layer.remove()` で幾何モードと元の物理 Articulation を可逆切替する。"""
        robot = self._require_robot()
        if apply:
            robot.layer.apply()
            self._record_code(
                "robot.layer.apply()",
                "Session Sublayer を適用し、PhysX 関節・コライダーを幾何モード設定へ切り替えました",
            )
        else:
            robot.layer.remove()
            self._record_code(
                "robot.layer.remove()",
                "Session Sublayer を取り外し、元の USD / PhysX Articulation 構成を 100% 復元しました",
            )
        return robot.layer.is_applied()

    def flush_to_usd(self) -> None:
        """Fabric のみに書いていた最新リンク姿勢を幾何 Sublayer (USD) へ 1 回書き戻す。"""
        robot = self._require_robot()
        robot.flush_to_usd()
        self._record_code(
            "robot.flush_to_usd()",
            "現在のリンク姿勢を Session Sublayer (USD) へ書き出しました (通常フレームでは不要)",
        )

    def reset_to_default_state(self) -> None:
        """接続時の初期関節値・ベース姿勢へ一括リセットする。"""
        robot = self._require_robot()
        robot.reset_to_default_state()
        self._record_code("robot.reset_to_default_state()", "初期関節姿勢へ戻しました")

    # ==========================================================================
    # ② 部位 (Component)・関節値・可動範囲リミット操作
    # ==========================================================================

    def get_dof_rows(self, component_name: str | None = None) -> list[DofRowInfo]:
        """全体または指定 `GeometricRobotComponent` に属する DOF 一覧と現在値・Mimic・リミット超過状態を返す。"""
        robot = self._robot
        if robot is None:
            return []
        unit = robot.angle_unit
        positions = robot.get_dof_positions(unit=unit)
        lowers, uppers = robot.get_dof_limits(unit=unit)
        indep_set = set(int(i) for i in robot.independent_dof_indices.tolist())
        violations = {v.dof_index: v.side for v in robot.get_limit_violations(include_at_limit=True, unit=unit)}

        if component_name and component_name in robot.components:
            target_indices = [int(i) for i in robot.get_component(component_name).dof_indices.tolist()]
        else:
            target_indices = list(range(robot.num_dofs))

        dof_joints = robot.model.dof_joints
        rows: list[DofRowInfo] = []
        for idx in target_indices:
            jspec = dof_joints[idx]
            unit_lbl = unit if jspec.joint_type == "revolute" else "m"
            lo = float(lowers[idx])
            hi = float(uppers[idx])
            if not np.isfinite(lo):
                lo = -180.0 if (jspec.joint_type == "revolute" and unit == "deg") else (-3.1416 if jspec.joint_type == "revolute" else -0.5)
            if not np.isfinite(hi):
                hi = 180.0 if (jspec.joint_type == "revolute" and unit == "deg") else (3.1416 if jspec.joint_type == "revolute" else 0.5)
            mimic_str = ""
            if jspec.mimic is not None:
                m = jspec.mimic
                mimic_str = f"Mimic: {m.reference_joint} * {m.multiplier:g} + {m.offset:g}"
            rows.append(
                DofRowInfo(
                    dof_index=idx,
                    dof_name=jspec.name,
                    joint_type=jspec.joint_type,
                    value=float(positions[idx]),
                    lower=lo,
                    upper=hi,
                    unit_label=unit_lbl,
                    is_independent=(idx in indep_set),
                    mimic_summary=mimic_str,
                    child_link=jspec.child_link,
                    violation_side=violations.get(idx),
                )
            )
        return rows

    def set_single_dof(self, dof_index: int, value: float, *, component_name: str | None = None) -> None:
        """1 軸の関節値を更新する (Component 選択中は Component ローカル番号での呼び出しコードも併記)。"""
        robot = self._require_robot()
        with _profile_zone("[GeometricExplorer] set_dof_positions"):
            if component_name and component_name in robot.components:
                comp = robot.get_component(component_name)
                comp_global = [int(i) for i in comp.dof_indices.tolist()]
                if dof_index in comp_global:
                    local_i = comp_global.index(dof_index)
                    comp.set_dof_positions([float(value)], dof_indices=[local_i])
                    self._record_code(
                        f'comp = robot.get_component({component_name!r})\n'
                        f"comp.set_dof_positions([{value:.4f}], dof_indices=[{local_i}])",
                        f"{comp.dof_names[local_i]} -> {comp.get_dof_positions(dof_indices=[local_i])[0]:.4f} ({robot.angle_unit}/m)",
                    )
                    return
            robot.set_dof_positions([float(value)], dof_indices=[int(dof_index)])
        dof_name = robot.dof_names[dof_index]
        actual = float(robot.get_dof_positions(dof_indices=[dof_index])[0])
        self._record_code(
            f"robot.set_dof_positions([{value:.4f}], dof_indices=[{dof_index}])  # {dof_name}",
            f"適用後の値 = {actual:.4f} (limit_policy={robot.limit_policy!r})",
        )

    def set_all_zero(self, component_name: str | None = None) -> None:
        """全体または選択 Component の全軸を 0 (可動範囲外なら最近接リミット) に戻す。"""
        robot = self._require_robot()
        if component_name and component_name in robot.components:
            comp = robot.get_component(component_name)
            zeros = np.zeros(comp.num_dofs, dtype=float)
            comp.set_dof_positions(zeros)
            self._record_code(
                f"comp = robot.get_component({component_name!r})\n"
                f"comp.set_dof_positions(np.zeros({comp.num_dofs}))",
                f"{component_name} の {comp.num_dofs} 軸を 0 に設定しました",
            )
        else:
            zeros = np.zeros(robot.num_dofs, dtype=float)
            robot.set_dof_positions(zeros)
            self._record_code(
                f"robot.set_dof_positions(np.zeros({robot.num_dofs}))",
                f"ロボット全体の {robot.num_dofs} 軸を 0 に設定しました",
            )

    def set_random_pose(self, component_name: str | None = None) -> None:
        """可動範囲内でランダムな関節姿勢を設定する。"""
        robot = self._require_robot()
        if component_name and component_name in robot.components:
            comp = robot.get_component(component_name)
            lo, hi = comp.get_dof_limits()
            q = self._sample_within_bounds(lo, hi, robot.angle_unit, [robot.dof_types[i] for i in comp.dof_indices])
            comp.set_dof_positions(q)
            vec_txt = ", ".join(f"{v:.3f}" for v in q.tolist())
            self._record_code(
                f"comp = robot.get_component({component_name!r})\n"
                f"comp.set_dof_positions([{vec_txt}])",
                f"{component_name} にランダム姿勢を適用しました",
            )
        else:
            lo, hi = robot.get_dof_limits()
            q = self._sample_within_bounds(lo, hi, robot.angle_unit, robot.dof_types)
            robot.set_dof_positions(q)
            vec_txt = ", ".join(f"{v:.3f}" for v in q[:8].tolist()) + (", ..." if len(q) > 8 else "")
            self._record_code(
                f"robot.set_dof_positions(q_random)  # [{vec_txt}]",
                f"全 {robot.num_dofs} 軸にランダム姿勢を適用しました",
            )

    def demo_clip_length_array(self, component_name: str, fixed_values: list[float]) -> None:
        """`clip_length=True` で固定長配列を構成要素へ渡す動作を体験する。"""
        robot = self._require_robot()
        comp = robot.get_component(component_name)
        comp.set_dof_positions(fixed_values, clip_length=True)
        vals_str = ", ".join(f"{v:g}" for v in fixed_values)
        got_str = ", ".join(f"{v:.3f}" for v in comp.get_dof_positions().tolist())
        self._record_code(
            f"comp = robot.get_component({component_name!r})  # 現在 {comp.num_dofs} 軸\n"
            f"comp.set_dof_positions([{vals_str}], clip_length=True)",
            f"入力 {len(fixed_values)} 要素 -> 対象 {comp.num_dofs} 軸へ自動調整して適用: [{got_str}]",
        )

    def find_and_apply_self_colliding_pose(self, max_trials: int = 80) -> int:
        """自己干渉フィルタの動作をすぐ体験できるよう、自己干渉 (`scope="within"`) が発生する姿勢を探して適用する。"""
        robot = self._require_robot()
        lo, hi = robot.get_dof_limits()
        saved_q = robot.get_dof_positions()
        for _ in range(max_trials):
            q = self._sample_within_bounds(lo, hi, robot.angle_unit, robot.dof_types)
            robot.set_dof_positions(q)
            hits = robot.check_collisions("within")
            if hits:
                self._last_pairs = hits
                self._last_query_summary = f"自己干渉ポーズを発見: within = {len(hits)} 件"
                self._record_code(
                    "robot.set_dof_positions(q_candidate)\n"
                    'pairs = robot.check_collisions("within")',
                    f"自己干渉が {len(hits)} 組発生している姿勢を見つけました: {[p.names for p in hits[:4]]}",
                )
                return len(hits)
        robot.set_dof_positions(saved_q)
        self._record_code(
            'pairs = robot.check_collisions("within")',
            f"{max_trials} 姿勢探索しましたが未除外の自己干渉は見つかりませんでした (スライダーで直接ぶつけて試せます)",
        )
        return 0

    def set_angle_unit(self, unit: Literal["deg", "rad"]) -> None:
        robot = self._require_robot()
        robot.angle_unit = unit
        self._config.angle_unit = unit
        self._record_code(f"robot.angle_unit = {unit!r}", f"回転関節の入出力単位を {unit} に変更しました")

    def set_limit_policy(self, policy: LimitPolicy) -> None:
        robot = self._require_robot()
        robot.limit_policy = policy
        self._config.limit_policy = policy
        self._record_code(f"robot.limit_policy = {policy!r}", f"可動範囲超過時のポリシーを {policy} に変更しました")

    def set_convex_meshes(self, convex: bool) -> None:
        robot = self._require_robot()
        robot.convex_meshes = bool(convex)
        self._config.convex_meshes = bool(convex)
        self._record_code(
            f"robot.convex_meshes = {bool(convex)!r}",
            "単一凸包 (高速)" if convex else "元の三角形メッシュそのまま (凹形状対応)",
        )

    # ==========================================================================
    # ③ VariantSet 構成変更
    # ==========================================================================

    def get_variant_entries(self) -> list[tuple[str, str, str, list[str]]]:
        """`(prim_path, variant_set_name, current_selection, choices)` の一覧を返す。"""
        robot = self._robot
        if robot is None or robot.info is None:
            return []
        try:
            choices_map = robot.get_variant_choices()
            current_map = robot.get_variants()
        except Exception:
            return []
        entries: list[tuple[str, str, str, list[str]]] = []
        for prim_path, vsets in choices_map.items():
            for vset_name, choices in vsets.items():
                # URDF Importer の内部 Physics VariantSet よりもユーザーが切り替える VariantSet を先に出す
                cur = current_map.get(prim_path, {}).get(vset_name, choices[0] if choices else "")
                entries.append((prim_path, vset_name, cur, list(choices)))
        entries.sort(key=lambda item: (item[1] == "Physics", item[0], item[1]))
        return entries

    def switch_variant(self, prim_path: str, variant_set: str, variant: str) -> None:
        """指定 Prim の `VariantSet` を切り替え、ロボット構造・Component・Newton シーンを自動再構築する。"""
        robot = self._require_robot()
        with _profile_zone("[GeometricExplorer] set_variant"):
            robot.set_variant(variant_set, variant, prim=prim_path)
        self._cached_ik_key = None
        self._cached_ik_solver = None
        timings = robot.last_rebuild_timings or {}
        total_ms = timings.get("total_ms", "-")
        self._record_code(
            f"robot.set_variant({variant_set!r}, {variant!r}, prim={prim_path!r})",
            f"structure_version={robot.structure_version}, DOFs={robot.num_dofs}, "
            f"Components={robot.component_names} (再構築 {total_ms} ms)",
        )

    # ==========================================================================
    # ④ 干渉・クリアランス判定 ＆ 自己干渉フィルタ管理 (必須機能)
    # ==========================================================================

    def evaluate_collisions(
        self,
        *,
        target_mode: CollisionTargetMode = "robot",
        comp_a: str | None = None,
        comp_b: str | None = None,
        scope: Literal["within", "environment", "all"] | None = "all",
        query_mode: CollisionQueryMode = "check_collisions",
        threshold_m: float = 0.0,
        draw_colliders: bool = False,
        record_code: bool = True,
    ) -> list[GeometricCollisionPair]:
        """指定した主体・`scope`・判定方式で干渉またはクリアランスを 0 フレーム遅延評価する。"""
        robot = self._require_robot()

        with _profile_zone(f"[GeometricExplorer] {query_mode}"):
            if query_mode == "touching_pairs":
                pairs = robot.touching_pairs(clearance=max(0.0, float(threshold_m)))
                code = f"pairs = robot.touching_pairs(clearance={max(0.0, float(threshold_m)):.4f})"
                summary = f"Filter 無視の全重なり診断 (touching_pairs): {len(pairs)} 組"
            elif target_mode == "between_components" and comp_a in robot.components and comp_b in robot.components:
                ca = robot.get_component(comp_a)
                cb = robot.get_component(comp_b)
                pairs = robot.scene.check_between(ca.link_set, cb.link_set, clearance=max(0.0, float(threshold_m)))
                code = (
                    f"ca = robot.get_component({comp_a!r})\n"
                    f"cb = robot.get_component({comp_b!r})\n"
                    f"pairs = robot.scene.check_between(ca.link_set, cb.link_set, clearance={max(0.0, float(threshold_m)):.4f})"
                )
                summary = f"部位間 ({comp_a} ↔ {comp_b}) 干渉: {len(pairs)} 組"
            elif target_mode == "component" and comp_a in robot.components:
                ca = robot.get_component(comp_a)
                if query_mode == "compute_clearances":
                    dist = max(0.001, float(threshold_m) if threshold_m > 0.0 else 0.05)
                    pairs = ca.compute_clearances(scope, max_distance=dist)
                    code = (
                        f"comp = robot.get_component({comp_a!r})\n"
                        f"pairs = comp.compute_clearances({scope!r}, max_distance={dist:.4f})"
                    )
                    n_pen = sum(1 for p in pairs if (p.separation or 0.0) <= 0.0)
                    summary = f"部位 {comp_a} ({scope}): {dist*1000:.1f} mm 以内 {len(pairs)} 組 (うち接触・貫通 {n_pen} 組)"
                else:
                    pairs = ca.check_collisions(scope, clearance=max(0.0, float(threshold_m)))
                    code = (
                        f"comp = robot.get_component({comp_a!r})\n"
                        f"pairs = comp.check_collisions({scope!r}, clearance={max(0.0, float(threshold_m)):.4f})"
                    )
                    summary = f"部位 {comp_a} ({scope}) 干渉: {len(pairs)} 組"
            else:
                if query_mode == "compute_clearances":
                    dist = max(0.001, float(threshold_m) if threshold_m > 0.0 else 0.05)
                    pairs = robot.compute_clearances(scope, max_distance=dist)
                    code = f"pairs = robot.compute_clearances({scope!r}, max_distance={dist:.4f})"
                    n_pen = sum(1 for p in pairs if (p.separation or 0.0) <= 0.0)
                    summary = f"robot 全体 ({scope}): {dist*1000:.1f} mm 以内 {len(pairs)} 組 (うち接触・貫通 {n_pen} 組)"
                else:
                    pairs = robot.check_collisions(scope, clearance=max(0.0, float(threshold_m)))
                    code = f"pairs = robot.check_collisions({scope!r}, clearance={max(0.0, float(threshold_m)):.4f})"
                    summary = f"robot 全体 ({scope}) 干渉: {len(pairs)} 組"

        self._last_pairs = list(pairs)
        self._last_query_summary = summary
        if draw_colliders:
            robot.draw_colliders(self._last_pairs, sync_robots=False)
            code += "\nrobot.draw_colliders(pairs, sync_robots=False)"
        if record_code:
            self._record_code(code, summary)
        return self._last_pairs

    def filter_current_self_collisions(self, *, reason: str = GUI_CURRENT_POSE_REASON) -> list[tuple[str, str]]:
        """現在の関節角度でロボット自身の内部 (`within`) で干渉している全リンクペアを `collision_filter` へ登録する。

        `robot.ignore_touching_pairs(reason=...)` は現在の関節姿勢で `check_within` を実行し、
        重なっているすべての自己干渉ペアを `robot.collision_filter` へ追加して Newton Broad Phase の
        除外ペアリストも次世代 (`collision_filter.version`) で自動更新する。
        """
        robot = self._require_robot()
        with _profile_zone("[GeometricExplorer] ignore_touching_pairs"):
            added = robot.ignore_touching_pairs(reason=reason)
        self._record_code(
            f"added_pairs = robot.ignore_touching_pairs(reason={reason!r})",
            f"現在姿勢の自己干渉ペアを {len(added)} 組 Filter 登録しました: {added} "
            f"(filter.version={robot.collision_filter.version})",
        )
        return added

    def filter_always_touching_by_sampling(
        self,
        *,
        samples: int = 32,
        always_ratio: float = 1.0,
        reason: str = GUI_SAMPLED_REASON,
    ) -> list[tuple[str, str]]:
        """ランダム姿勢を `samples` 回サンプリングし、常に重なり続ける構造接触ペアだけを自動除外登録する。"""
        robot = self._require_robot()
        added = robot.ignore_touching_pairs(reason=reason, samples=samples, always_ratio=always_ratio)
        self._record_code(
            f"added_pairs = robot.ignore_touching_pairs(reason={reason!r}, samples={samples}, always_ratio={always_ratio})",
            f"{samples} 姿勢すべてで重なった常時接触ペアを {len(added)} 組 Filter 登録しました: {added}",
        )
        return added

    def add_filter_pair(self, link_a: str, link_b: str, *, reason: str = GUI_MANUAL_PAIR_REASON) -> None:
        """指定した 1 組のリンクペア `(link_a, link_b)` を `robot.collision_filter` に個別追加する。"""
        robot = self._require_robot()
        robot.collision_filter.add_pair(link_a, link_b, reason=reason)
        self._record_code(
            f"robot.collision_filter.add_pair({link_a!r}, {link_b!r}, reason={reason!r})",
            f"({link_a}, {link_b}) を無視ルールへ追加しました (filter.version={robot.collision_filter.version})",
        )

    def remove_filter_pair(self, link_a: str, link_b: str) -> bool:
        """指定した 1 組のリンクペアを `robot.collision_filter` から解除する。"""
        robot = self._require_robot()
        removed = robot.collision_filter.remove_pair(link_a, link_b)
        self._record_code(
            f"robot.collision_filter.remove_pair({link_a!r}, {link_b!r})",
            f"解除={'成功' if removed else '該当なし'} (filter.version={robot.collision_filter.version})",
        )
        return removed

    def remove_filters_by_reason(self, reason: str) -> int:
        """指定した `reason` タグを持つ除外ルールを一括解除する。"""
        robot = self._require_robot()
        count = robot.collision_filter.remove_by_reason(reason)
        self._record_code(
            f"removed_count = robot.collision_filter.remove_by_reason({reason!r})",
            f"reason={reason!r} の除外ルールを {count} 件解除しました (filter.version={robot.collision_filter.version})",
        )
        return count

    def clear_all_user_filters(self) -> int:
        """自動生成ルール (`adjacent`, `mount`, `usd_filtered_pairs`) を残し、追加した全 Filter ルールを解除する。"""
        robot = self._require_robot()
        reasons = {r for r in robot.collision_filter.pairs.values() if r not in AUTO_REASONS}
        reasons |= {r for _, _, r in robot.collision_filter.patterns if r not in AUTO_REASONS}
        total = sum(robot.collision_filter.remove_by_reason(r) for r in sorted(reasons))
        self._record_code(
            "for tag in ('gui_current_pose', 'gui_manual_pair', 'always_touching', 'touching_at_setup', 'user'):\n"
            "    robot.collision_filter.remove_by_reason(tag)",
            f"ユーザー追加 Filter を合計 {total} 件解除しました (隣接リンク自動除外は維持)",
        )
        return total

    def get_filter_summary_and_rows(self, *, include_auto: bool = False) -> tuple[dict[str, int], list[tuple[str, str, str]]]:
        """`collision_filter` の理由別件数集計と `(link_a, link_b, reason)` 一覧を返す。"""
        robot = self._robot
        if robot is None:
            return {}, []
        pairs_dict = robot.collision_filter.pairs
        counts: dict[str, int] = {}
        rows: list[tuple[str, str, str]] = []
        for (la, lb), reason in sorted(pairs_dict.items(), key=lambda kv: (kv[1] in AUTO_REASONS, kv[1], kv[0])):
            counts[reason] = counts.get(reason, 0) + 1
            if include_auto or (reason not in AUTO_REASONS):
                rows.append((la, lb, reason))
        return counts, rows

    def draw_colliders_now(self) -> int:
        """Newton 空間の実コライダー形状と直前の干渉ペアを Viewport へ明示描画する。"""
        robot = self._require_robot()
        drawn = robot.draw_colliders(self._last_pairs or None)
        self._record_code(
            "drawn_count = robot.draw_colliders()  # 通常=シアン / 干渉=赤 / 接触点=オレンジ",
            f"{drawn} 個のコライダーワイヤーフレームを描画しました",
        )
        return drawn

    def clear_collider_draw(self) -> None:
        """Viewport 上の Newton コライダー DebugDraw 描画を消去する。"""
        robot = self._require_robot()
        robot.clear_collider_debug_draw()
        self._record_code("robot.clear_collider_debug_draw()", "コライダー DebugDraw を消去しました")

    # ==========================================================================
    # ⑤ 6 自由度 (位置 + 姿勢) リアルタイム逆運動学 (IK)
    # ==========================================================================

    @staticmethod
    def list_ik_solvers() -> list[str]:
        """利用可能な登録済み IK ソルバ名一覧 (`["jacobian", ...]`) を返す。"""
        names = list(available_ik_solvers())
        return names if names else ["jacobian"]

    @staticmethod
    def rpy_deg_to_quat_wxyz(rpy_deg: tuple[float, float, float]) -> tuple[float, float, float, float]:
        """ワールド固定軸 Roll / Pitch / Yaw [deg] (`R = Rz(yaw) @ Ry(pitch) @ Rx(roll)`) を四元数 `(w, x, y, z)` へ変換する。"""
        r_mat = tf.rpy_to_matrix(
            math.radians(float(rpy_deg[0])),
            math.radians(float(rpy_deg[1])),
            math.radians(float(rpy_deg[2])),
        )
        q = tf.matrix_to_quat(r_mat)
        return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))

    @staticmethod
    def quat_wxyz_to_rpy_deg(quat_wxyz: tuple[float, float, float, float]) -> tuple[float, float, float]:
        """四元数 `(w, x, y, z)` をワールド固定軸 Roll / Pitch / Yaw [deg] へ変換する。"""
        r_mat = tf.quat_to_matrix(np.asarray(quat_wxyz, dtype=float))
        r_rad, p_rad, y_rad = tf.matrix_to_rpy(r_mat)
        return (math.degrees(r_rad), math.degrees(p_rad), math.degrees(y_rad))

    def get_link_world_xyz_rpy_deg(
        self,
        link_name: str,
    ) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float, float]]:
        """指定リンクの現在ワールド位置 `(x, y, z)` [m]・固定軸 `(roll, pitch, yaw)` [deg]・四元数 `(w, x, y, z)` を返す。"""
        robot = self._require_robot()
        pos, quat = robot.links[link_name].get_world_pose()
        xyz = (float(pos[0]), float(pos[1]), float(pos[2]))
        q_wxyz = (float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3]))
        rpy_deg = self.quat_wxyz_to_rpy_deg(q_wxyz)
        return xyz, rpy_deg, q_wxyz

    def get_ik_chain_dof_names(self, base_link: str, tip_link: str) -> list[str]:
        """`base_link` から `tip_link` までの直列鎖に含まれる可動 DOF 名一覧を返す (無効鎖なら空リスト)。"""
        robot = self._robot
        if robot is None or not base_link or not tip_link or base_link == tip_link:
            return []
        try:
            chain = robot.get_kinematic_chain(base_link, tip_link)
            return list(chain.variable_names)
        except Exception:
            return []

    def solve_ik(
        self,
        base_link: str,
        tip_link: str,
        target_xyz: tuple[float, float, float],
        *,
        target_rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0),
        target_quat_wxyz: tuple[float, float, float, float] | None = None,
        orientation_mode: OrientationMode = "full",
        orientation_weight: float = 1.0,
        solver_name: str = "jacobian",
        active_dof_mask: Sequence[bool] | None = None,
        num_restarts: int = 0,
        apply: bool = True,
        apply_best_effort: bool = True,
        update_sphere: bool = True,
    ) -> dict[str, Any]:
        """指定した `base_link` 〜 `tip_link` 間で位置 + 姿勢 (6DoF) または位置のみ (3DoF) の IK を即座に解く。"""
        robot = self._require_robot()
        quat_wxyz = (
            target_quat_wxyz
            if target_quat_wxyz is not None
            else self.rpy_deg_to_quat_wxyz(target_rpy_deg)
        )
        if update_sphere:
            ensure_ik_target_frame(
                robot.stage,
                "/World/_GeometricExplorerIkTarget",
                position=target_xyz,
                quat_wxyz=quat_wxyz,
            )

        if base_link == tip_link:
            return {
                "success": False,
                "applied_best_effort": False,
                "iterations": 0,
                "position_error_mm": 0.0,
                "orientation_error_deg": 0.0,
                "quat_wxyz": quat_wxyz,
                "chain_dofs": 0,
                "active_dofs": 0,
                "error": "base_link と tip_link に同じリンクが選択されています。別のリンクを選んでください。",
            }

        cache_key = (id(robot), robot.structure_version, solver_name, base_link, tip_link)
        with _profile_zone("[GeometricExplorer] solve_ik"):
            try:
                if self._cached_ik_key != cache_key or self._cached_ik_solver is None:
                    self._cached_ik_solver = robot.create_ik_solver(
                        solver_name,
                        base_link,
                        tip_link,
                        IKSolverConfig(
                            orientation_mode=orientation_mode,
                            orientation_weight=float(orientation_weight),
                            max_iterations=80,
                            num_restarts=int(num_restarts),
                            position_tolerance=1e-4,
                            orientation_tolerance=1e-3,
                        ),
                    )
                    self._cached_ik_key = cache_key
                solver = self._cached_ik_solver
                chain_len = len(solver.chain.dof_indices)
                if chain_len == 0:
                    return {
                        "success": False,
                        "applied_best_effort": False,
                        "iterations": 0,
                        "position_error_mm": 0.0,
                        "orientation_error_deg": 0.0,
                        "quat_wxyz": quat_wxyz,
                        "chain_dofs": 0,
                        "active_dofs": 0,
                        "error": f"{base_link} から {tip_link} の間に可動関節 (DOF) がありません。",
                    }
                mask_list = (
                    [bool(v) for v in active_dof_mask]
                    if (active_dof_mask is not None and len(active_dof_mask) == chain_len)
                    else [True] * chain_len
                )
                if not any(mask_list):
                    return {
                        "success": False,
                        "applied_best_effort": False,
                        "iterations": 0,
                        "position_error_mm": 0.0,
                        "orientation_error_deg": 0.0,
                        "quat_wxyz": quat_wxyz,
                        "chain_dofs": chain_len,
                        "active_dofs": 0,
                        "error": "可動軸マスク (active_dof_mask) がすべて OFF になっています。1 軸以上 ON にしてください。",
                    }
                if hasattr(solver, "set_config"):
                    solver.set_config(
                        orientation_mode=orientation_mode,
                        orientation_weight=float(orientation_weight),
                        active_dof_mask=mask_list,
                        num_restarts=int(num_restarts),
                    )

                ori_arg = quat_wxyz if orientation_mode == "full" else None
                res = robot.solve_ik(solver, target_xyz, ori_arg, apply=apply)
                applied_approx = False
                if apply and (not res.success) and apply_best_effort and solver.dof_indices is not None:
                    robot.set_dof_positions(res.dof_positions, dof_indices=solver.dof_indices, unit="rad")
                    applied_approx = True
            except Exception as exc:
                self._cached_ik_key = None
                self._cached_ik_solver = None
                return {
                    "success": False,
                    "applied_best_effort": False,
                    "iterations": 0,
                    "position_error_mm": 0.0,
                    "orientation_error_deg": 0.0,
                    "quat_wxyz": quat_wxyz,
                    "chain_dofs": 0,
                    "active_dofs": 0,
                    "error": str(exc),
                }

        pos_str = f"({target_xyz[0]:.3f}, {target_xyz[1]:.3f}, {target_xyz[2]:.3f})"
        quat_str = f"({quat_wxyz[0]:.4f}, {quat_wxyz[1]:.4f}, {quat_wxyz[2]:.4f}, {quat_wxyz[3]:.4f})"
        ori_err_deg = math.degrees(float(res.orientation_error))
        if orientation_mode == "full":
            code_txt = (
                "from myext.robot.geometric_newton import IKSolverConfig\n"
                f"solver = robot.create_ik_solver({solver_name!r}, {base_link!r}, {tip_link!r}, "
                f'IKSolverConfig(orientation_mode="full", orientation_weight={float(orientation_weight):.2f}))\n'
                "# target_orientation は (w, x, y, z) 四元数\n"
                f"result = robot.solve_ik(solver, {pos_str}, {quat_str}, apply={apply!r})"
            )
        else:
            code_txt = (
                "from myext.robot.geometric_newton import IKSolverConfig\n"
                f"solver = robot.create_ik_solver({solver_name!r}, {base_link!r}, {tip_link!r}, "
                'IKSolverConfig(orientation_mode="none"))\n'
                f"result = robot.solve_ik(solver, {pos_str}, apply={apply!r})"
            )
        if applied_approx:
            code_txt += (
                "\nif not result.success:  # 到達範囲外でも最小二乗の最良近似解を適用\n"
                '    robot.set_dof_positions(result.dof_positions, dof_indices=solver.dof_indices, unit="rad")'
            )
        self._record_code(
            code_txt,
            f"success={res.success}, iter={res.iterations}, pos_err={res.position_error*1000:.3f} mm, ori_err={ori_err_deg:.3f} deg",
        )
        return {
            "success": bool(res.success),
            "applied_best_effort": applied_approx,
            "iterations": int(res.iterations),
            "position_error_mm": float(res.position_error * 1000.0),
            "orientation_error_deg": ori_err_deg,
            "quat_wxyz": quat_wxyz,
            "chain_dofs": chain_len,
            "active_dofs": sum(1 for v in mask_list if v),
            "error": "",
        }

    # ==========================================================================
    # ⑥ バッチ駆動 (`GeometricRobotView` / `BatchedNewtonScene` / `robot.batch_update`)
    # ==========================================================================

    def connect_robot_view(
        self,
        stage: Usd.Stage,
        prim_paths: list[str],
        *,
        asset_kind: str = "ur10e",
        execution_mode: ExecutionMode = "gpu_batch",
        write_target: WriteTarget = "fabric",
        convex_meshes: bool = True,
        use_cuda_graph: bool = True,
    ) -> GeometricRobotView:
        """同一構造ロボット複数台を `GeometricRobotView.from_articulations` で一括接続する。

        `UsdPhysics.Scene` が存在しない Newton 専用バッチステージでは `collision_mode="static"` を選ぶことで、
        アセットの USD Scenegraph Instancing (`visuals` / `collisions` の Prototype 共有) を崩さずに
        1,000 台以上を高速構築する。
        """
        self.close_robot(remove_layer=True)
        self._view_paths = list(prim_paths)
        self._view_asset_kind = asset_kind
        has_physx_scene = stage.GetPrimAtPath("/World/physicsScene").IsValid()
        col_mode: CollisionMode = "none" if has_physx_scene else "static"
        layer_opts = GeometricLayerOptions(layer_target="session", collision_mode=col_mode)
        t0 = time.perf_counter()
        with _profile_zone("[GeometricExplorer] GeometricRobotView.from_articulations"):
            view = GeometricRobotView.from_articulations(
                stage,
                prim_paths,
                layer_options=layer_opts,
                write_target=write_target,
                collision_backend="newton",
                execution_mode=execution_mode,
                convex_meshes=convex_meshes,
                use_cuda_graph=use_cuda_graph,
            )
        self._last_view_load_ms = (time.perf_counter() - t0) * 1e3
        view.angle_unit = "deg"
        self._view = view
        paths_preview = repr(prim_paths[:3])[:-1] + (", ...]" if len(prim_paths) > 3 else "]")
        self._record_code(
            "from myext.robot.geometric_newton import GeometricLayerOptions, GeometricRobotView\n"
            f"view = GeometricRobotView.from_articulations(\n"
            f"    stage, {paths_preview},  # 計 {len(view)} 台\n"
            f"    layer_options=GeometricLayerOptions(collision_mode={col_mode!r}),\n"
            f"    write_target={write_target!r}, execution_mode={execution_mode!r},\n"
            f"    convex_meshes={convex_meshes!r}, use_cuda_graph={use_cuda_graph!r},\n"
            ")\n"
            'view.angle_unit = "deg"',
            f"{len(view)} 台 × {view.num_dofs} 軸のバッチ View を構築しました "
            f"({self._last_view_load_ms:.1f} ms, fk_backend={view.fk_backend!r}, gpu_fabric={view.use_gpu_fabric_writer})",
        )
        return view

    def resize_robot_view(
        self,
        prim_paths: list[str],
    ) -> GeometricRobotView:
        """既存ロボットと共有 `GeometricLayer` を維持したまま、`view.with_articulations()` で `+N` / `-N` 台へ高速差分更新する。"""
        old_view = self._require_view()
        old_n = len(old_view)
        t0 = time.perf_counter()
        with _profile_zone("[GeometricExplorer] view.with_articulations"):
            new_view = old_view.with_articulations(prim_paths)
        self._last_view_load_ms = (time.perf_counter() - t0) * 1e3
        new_view.angle_unit = "deg"
        self._view = new_view
        self._view_paths = list(prim_paths)
        new_n = len(new_view)
        delta = new_n - old_n
        delta_label = f"+{delta} 台増設" if delta > 0 else (f"{delta} 台削減" if delta < 0 else "間隔再配置のみ")
        paths_preview = repr(prim_paths[:3])[:-1] + (", ...]" if len(prim_paths) > 3 else "]")
        self._record_code(
            f"# 既存の共有 GeometricLayer と継続台を維持したまま差分更新 ({old_n} -> {new_n} 台, {delta_label})\n"
            f"view = view.with_articulations({paths_preview})  # 計 {new_n} 台",
            f"View 差分更新完了: {old_n} -> {new_n} 台 ({self._last_view_load_ms:.1f} ms)",
        )
        return new_view

    def _resolve_view_subset_indices(self, subset: str) -> np.ndarray | None:
        view = self._require_view()
        n = len(view)
        if subset == "even":
            return np.arange(0, n, 2, dtype=int)
        if subset == "odd":
            return np.arange(1, n, 2, dtype=int)
        return None

    def set_view_all_zero(self, *, subset: str = "all") -> None:
        """`GeometricRobotView` の全台 (または偶数/奇数台) を 1 行ブロードキャストで 0 姿勢に戻す。"""
        view = self._require_view()
        idx = self._resolve_view_subset_indices(subset)
        zeros = np.zeros(view.num_dofs, dtype=float)
        with _profile_zone("[GeometricExplorer] view.set_dof_positions"):
            view.set_dof_positions(zeros, indices=idx, unit="deg")
        idx_code = "None" if idx is None else repr(idx.tolist())
        self._record_code(
            f"view.set_dof_positions(np.zeros({view.num_dofs}), indices={idx_code}, unit='deg')",
            f"{'全 ' + str(len(view)) if idx is None else str(len(idx))} 台を 1 回のバッチ呼び出しで 0 姿勢へ更新しました",
        )

    def set_view_wave_pose(
        self,
        *,
        phase_deg: float = 0.0,
        j0_deg: float = 0.0,
        j1_deg: float = -35.0,
        j2_deg: float = 45.0,
        wave_amp_deg: float = 35.0,
        subset: str = "all",
        record_code: bool = True,
    ) -> None:
        """Python ループを使わず `(M, num_dofs)` の 2 次元配列を 1 回で `view.set_dof_positions` へ書き込む。"""
        view = self._require_view()
        idx = self._resolve_view_subset_indices(subset)
        rows = np.arange(len(view), dtype=float) if idx is None else idx.astype(float)
        m, d = len(rows), view.num_dofs
        q_batch = np.zeros((m, d), dtype=float)
        phase_rad = np.deg2rad(float(phase_deg)) + rows * 0.65
        rev_cols = [c for c, t in enumerate(view.dof_types) if t == "revolute"]
        if len(rev_cols) >= 1:
            q_batch[:, rev_cols[0]] = float(j0_deg) + float(wave_amp_deg) * np.sin(phase_rad)
        if len(rev_cols) >= 2:
            q_batch[:, rev_cols[1]] = float(j1_deg) + 0.6 * float(wave_amp_deg) * np.cos(phase_rad)
        if len(rev_cols) >= 3:
            q_batch[:, rev_cols[2]] = float(j2_deg) + 0.7 * float(wave_amp_deg) * np.sin(phase_rad * 1.3)
        if len(rev_cols) >= 4:
            q_batch[:, rev_cols[3]] = -45.0 + 0.5 * float(wave_amp_deg) * np.cos(phase_rad)

        with _profile_zone("[GeometricExplorer] view.set_dof_positions"):
            view.set_dof_positions(q_batch, indices=idx, unit="deg")
        if record_code:
            idx_code = "" if idx is None else f", indices={idx.tolist()}"
            self._record_code(
                f"# 形状 ({m}, {d}) のバッチ関節配列を Python ループなしで 1 回で書き込み\n"
                f"view.set_dof_positions(q_batch{idx_code}, unit='deg')",
                f"{m} 台 × {d} 軸を一括 FK + {'GPU 直接 Fabric' if view.use_gpu_fabric_writer else 'Fabric'} 書き込みしました",
            )

    def set_view_mixed_collision_pose(self) -> None:
        """偶数番ロボットを安全姿勢、奇数番ロボットを干渉発生姿勢へ 1 枚の `(N, D)` 配列で一括更新する。"""
        view = self._require_view()
        n, d = len(view), view.num_dofs
        lo_wp, hi_wp = view.get_dof_limits(unit="deg")
        lo = lo_wp.numpy()
        hi = hi_wp.numpy()

        q_safe = np.zeros(d, dtype=float)
        rev_cols = [c for c, t in enumerate(view.dof_types) if t == "revolute"]
        if len(rev_cols) >= 4 and d == 6:
            q_safe = np.array([0.0, -90.0, 0.0, -90.0, 0.0, 0.0], dtype=float)
            q_hit = np.array([90.0, -28.0, 168.0, -90.0, -90.0, 0.0], dtype=float)
        else:
            q_hit = self._sample_within_bounds(lo[0], hi[0], "deg", view.dof_types)
            for _ in range(40):
                cand = self._sample_within_bounds(lo[0], hi[0], "deg", view.dof_types)
                q_try = np.tile(cand, (n, 1))
                view.set_dof_positions(q_try, unit="deg")
                if any(len(h) > 0 for h in view.check_collisions_batch("all")):
                    q_hit = cand
                    break

        q_batch = np.tile(q_safe, (n, 1))
        q_batch[1::2] = q_hit
        with _profile_zone("[GeometricExplorer] view.set_dof_positions"):
            view.set_dof_positions(q_batch, unit="deg")
        self._record_code(
            f"q_batch = np.tile(q_safe, ({n}, 1))\n"
            "q_batch[1::2] = q_colliding  # 奇数番ロボットのみ干渉姿勢\n"
            "view.set_dof_positions(q_batch, unit='deg')",
            f"全 {n} 台へ (偶数=安全姿勢 / 奇数=干渉姿勢) を一括投入しました",
        )

    def evaluate_view_collisions(
        self,
        *,
        scope: Literal["within", "environment", "all"] = "all",
        query_mode: Literal["check_collisions_batch", "compute_clearances_batch"] = "check_collisions_batch",
        threshold_m: float = 0.0,
        record_code: bool = True,
    ) -> list[list[GeometricCollisionPair]]:
        """`BatchedNewtonScene` (multi-world GPU) で全 N 台分の干渉またはクリアランスを 1 回で一括判定する。"""
        view = self._require_view()
        with _profile_zone(f"[GeometricExplorer] view.{query_mode}"):
            if query_mode == "compute_clearances_batch":
                dist = max(0.001, float(threshold_m) if threshold_m > 0.0 else 0.05)
                hits = view.compute_clearances_batch(scope, max_distance=dist)
                code = f"batch_pairs = view.compute_clearances_batch({scope!r}, max_distance={dist:.4f})"
            else:
                clr = max(0.0, float(threshold_m))
                hits = view.check_collisions_batch(scope, clearance=clr)
                code = f"batch_pairs = view.check_collisions_batch({scope!r}, clearance={clr:.4f})"

        colliding_robots = sum(1 for h in hits if len(h) > 0)
        total_pairs = sum(len(h) for h in hits)
        summary = f"全 {len(view)} 台中 {colliding_robots} 台で検出 (合計 {total_pairs} ペア, scope={scope!r})"
        self._last_view_hits = hits
        self._last_view_summary = summary
        if record_code:
            self._record_code(code, summary)
        return hits

    def benchmark_view_batch(
        self,
        *,
        iterations: int = 40,
        scope: Literal["within", "environment", "all"] = "all",
    ) -> dict[str, Any]:
        """ウォームアップ後に `wp.synchronize_device()` で GPU 非同期境界を閉じて一括 FK+書込とバッチ干渉判定の中央値を計測する。"""
        view = self._require_view()
        n = len(view)
        dev = view.newton_scene.device

        for step in range(10):
            self.set_view_wave_pose(phase_deg=step * 8.0, record_code=False)
            view.check_collisions_batch(scope)
        if wp is not None:
            wp.synchronize_device(dev)

        fk_times_ms: list[float] = []
        col_times_ms: list[float] = []
        for step in range(iterations):
            if wp is not None:
                wp.synchronize_device(dev)
            t0 = time.perf_counter()
            self.set_view_wave_pose(phase_deg=step * 6.0, record_code=False)
            if wp is not None:
                wp.synchronize_device(dev)
            t1 = time.perf_counter()
            hits = view.check_collisions_batch(scope)
            if wp is not None:
                wp.synchronize_device(dev)
            t2 = time.perf_counter()
            fk_times_ms.append((t1 - t0) * 1e3)
            col_times_ms.append((t2 - t1) * 1e3)
            self._last_view_hits = hits

        med_fk = float(np.median(fk_times_ms))
        med_col = float(np.median(col_times_ms))
        p95_total = float(np.percentile(np.array(fk_times_ms) + np.array(col_times_ms), 95))
        self._record_code(
            f"# {n} 台一括ベンチマーク ({iterations} 反復, wp.synchronize_device で GPU 完了同期済み)\n"
            "view.set_dof_positions(q_batch, unit='deg')\n"
            f"batch_pairs = view.check_collisions_batch({scope!r})",
            f"execution_mode={view.execution_mode!r} ({n} 台): "
            f"一括FK+書込 中央値={med_fk:.3f} ms / 一括干渉判定 中央値={med_col:.3f} ms (合計 p95={p95_total:.3f} ms)",
        )
        return {
            "num_robots": n,
            "num_dofs": view.num_dofs,
            "execution_mode": view.execution_mode,
            "fk_backend": view.fk_backend,
            "use_gpu_fabric_writer": view.use_gpu_fabric_writer,
            "median_fk_write_ms": med_fk,
            "median_collide_ms": med_col,
            "p95_total_ms": p95_total,
        }

    def demo_single_robot_batch_update(self) -> str:
        """単体ロボットで `with robot.batch_update():` を使い、複数部位の更新を 1 回の FK・Fabric 書込へ集約する。"""
        robot = self._require_robot()
        comps = robot.component_names
        with _profile_zone("[GeometricExplorer] robot.batch_update"):
            if len(comps) >= 2:
                c0, c1 = comps[0], comps[1]
                comp0 = robot.get_component(c0)
                comp1 = robot.get_component(c1)
                lo0, hi0 = comp0.get_dof_limits()
                lo1, hi1 = comp1.get_dof_limits()
                q0 = self._sample_within_bounds(lo0, hi0, robot.angle_unit, [robot.dof_types[i] for i in comp0.dof_indices])
                q1 = self._sample_within_bounds(lo1, hi1, robot.angle_unit, [robot.dof_types[i] for i in comp1.dof_indices])
                with robot.batch_update():
                    comp0.set_dof_positions(q0)
                    comp1.set_dof_positions(q1)
                code = (
                    "with robot.batch_update():  # ブロック終了時に 1 回だけ FK + Fabric 書込を実行\n"
                    f"    robot.get_component({c0!r}).set_dof_positions(q_{c0})\n"
                    f"    robot.get_component({c1!r}).set_dof_positions(q_{c1})"
                )
                msg = f"部位 {c0!r} と {c1!r} を batch_update() でまとめ、1 回の FK・Fabric 書き込みで更新しました"
            else:
                lo, hi = robot.get_dof_limits()
                q = self._sample_within_bounds(lo, hi, robot.angle_unit, robot.dof_types)
                mid = max(1, robot.num_dofs // 2)
                with robot.batch_update():
                    robot.set_dof_positions(q[:mid], dof_indices=list(range(mid)))
                    robot.set_dof_positions(q[mid:], dof_indices=list(range(mid, robot.num_dofs)))
                code = (
                    "with robot.batch_update():  # 複数回の set_dof_positions を 1 回の FK + 書込へ集約\n"
                    f"    robot.set_dof_positions(q[:{mid}], dof_indices=list(range({mid})))\n"
                    f"    robot.set_dof_positions(q[{mid}:], dof_indices=list(range({mid}, {robot.num_dofs})))"
                )
                msg = f"前半 {mid} 軸と後半 {robot.num_dofs - mid} 軸の分割更新を batch_update() で 1 回に集約しました"
        self._record_code(code, msg)
        return msg

    def get_urdf_xml(self) -> str:
        """接続中ロボットの `GeometricRobotModel` を `model_to_urdf()` で URDF XML 文字列へ変換して返す。"""
        robot = self._require_robot()
        xml_str = model_to_urdf(robot.model)
        self._record_code(
            "from myext.robot.geometric_newton import model_to_urdf\n"
            "urdf_xml = model_to_urdf(robot.model)",
            f"URDF XML ({len(xml_str)} 文字) を生成しました",
        )
        return xml_str

    def get_describe_json(self) -> str:
        """`robot.describe(indent=2)` の RFC 8259 準拠 JSON を返す。"""
        robot = self._require_robot()
        text = robot.describe(indent=2)
        self._record_code("json_str = robot.describe(indent=2)", f"構造サマリー JSON ({len(text)} 文字) を取得しました")
        return text

    def get_filter_json(self) -> str:
        """`robot.collision_filter.to_json()` の JSON 文字列を返す。"""
        robot = self._require_robot()
        text = robot.collision_filter.to_json()
        self._record_code("filter_json = robot.collision_filter.to_json()", f"collision_filter JSON ({len(text)} 文字) を取得しました")
        return text

    # ==========================================================================
    # 内部ユーティリティ
    # ==========================================================================

    def _require_robot(self) -> GeometricRobot:
        if self._robot is None:
            raise RuntimeError("まだ単体ロボットが接続されていません。「① ステージ & 接続」タブで接続してください。")
        return self._robot

    def _require_view(self) -> GeometricRobotView:
        if self._view is None:
            raise RuntimeError("まだバッチ View が構築されていません。「⑤ バッチ駆動 (View)」タブで構築してください。")
        return self._view

    def _sample_within_bounds(
        self,
        lower: np.ndarray,
        upper: np.ndarray,
        unit: Literal["deg", "rad"],
        dof_types: list[str],
    ) -> np.ndarray:
        lo = np.asarray(lower, dtype=float).copy()
        hi = np.asarray(upper, dtype=float).copy()
        for i, dt in enumerate(dof_types):
            default_span = (150.0 if unit == "deg" else 2.6) if dt == "revolute" else 0.25
            if not np.isfinite(lo[i]):
                lo[i] = -default_span
            if not np.isfinite(hi[i]):
                hi[i] = default_span
            if hi[i] < lo[i]:
                lo[i], hi[i] = hi[i], lo[i]
        # リミット端ぴったりで常時超過にならないよう内側 85% の範囲からサンプルする
        mid = 0.5 * (lo + hi)
        half = 0.425 * (hi - lo)
        return self._rng.uniform(mid - half, mid + half)
