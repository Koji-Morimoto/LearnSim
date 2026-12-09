"""読解用・最小リファレンス実装 ①: 単体ロボット（CPU NumPy 順運動学 ＋ CPU Fabric 書込 ＋ Newton 0フレーム干渉判定）。

目的:
    本番の `runtime/robot.py`（約 2,300 行）には、VariantSet 自動再構築・辞書や軸名での部分指定・
    複数台 View への委譲・PhysX バックエンド互換など多数の周辺分岐が同居している。
    このファイルではそれらをすべて削ぎ落とし、「1 台のロボットの関節角度からリンク姿勢を計算して
    Fabric へ書き込み、0 フレーム遅延で Newton 干渉判定を行う本筋」だけを `if` 分岐なしの一直線で示す。

単独実行（ヘッドレス動作確認）:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\docs\\minimal_reference\\minimal_single_cpu_newton.py --headless
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

# スタンドアロン実行時は、pxr / numpy / 拡張モジュールの import より先に SimulationApp を起動する
_SIM_APP = None
if __name__ == "__main__":
    _parser = argparse.ArgumentParser()
    _parser.add_argument("--headless", action="store_true")
    _ARGS, _ = _parser.parse_known_args()
    _ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
    sys.path.insert(0, str(_ISAAC_ROOT / "tools" / "myext"))
    from sim_app_launcher import create_simulation_app

    _SIM_APP = create_simulation_app(
        {"headless": _ARGS.headless, "width": 1280, "height": 720},
        extra_extensions=("myext.robot.geometric_newton",),
    )

import numpy as np
from pxr import Usd, UsdGeom

from myext.robot.geometric_newton.collision.newton_scene import GeometricScene
from myext.robot.geometric_newton.collision.types import GeometricCollisionPair, GeometricLinkSet, find_colliders
from myext.robot.geometric_newton.model import GeometricCollisionFilter, GeometricRobotModel
from myext.robot.geometric_newton.usd.layer import GeometricLayer, GeometricLayerOptions
from myext.robot.geometric_newton.usd.reader import UsdArticulationSource, _np, read_articulation, split_scale
from myext.robot.geometric_newton.usd.writer import GeometricFabricWriter, GeometricUsdWriter, LocalPoseSolver


class MinimalCpuNewtonRobot:
    """単体ロボットを幾何駆動する最小構成クラス（本番 `runtime/robot.py` の中核パイプラインのみを抽出）。"""

    def __init__(self, stage: Usd.Stage, prim_path: str) -> None:
        # ----------------------------------------------------------------------
        # ステップ 1 [本番: robot.py from_articulation() / _setup_structure()]
        # 既存の USD Articulation からリンク・関節・可動範囲を読み取り、純 NumPy の運動学モデルを作る。
        # ----------------------------------------------------------------------
        model, info = read_articulation(stage, UsdArticulationSource(prim_path, auto_components=False))
        self.stage: Usd.Stage = stage
        self.model: GeometricRobotModel = model
        self.name: str = model.name
        self.root_prim_paths: list[str] = list(info.root_prim_paths)
        self.link_path_map: dict[str, str] = {n: p for n, p in info.link_prim_paths.items() if p}
        self._prim_link_indices = np.array(
            [i for i, n in enumerate(model.link_names) if n in self.link_path_map], dtype=int
        )
        self._prim_paths: list[str] = [self.link_path_map[model.link_names[i]] for i in self._prim_link_indices]

        # 根リンクの初期ワールド姿勢 (4, 4) と初期関節角度ベクトル (num_dofs,) を準備する。
        root_prim = stage.GetPrimAtPath(self.link_path_map[model.root_link])
        xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        self._base: np.ndarray = split_scale(_np(xform_cache.GetLocalToWorldTransform(root_prim)))[0]
        self._lower: np.ndarray = model.dof_lower_limits
        self._upper: np.ndarray = model.dof_upper_limits
        self._q: np.ndarray = model.resolve_mimic(np.clip(np.zeros(model.num_dofs), self._lower, self._upper))
        self._world: np.ndarray = self._base @ model.forward_kinematics(self._q, resolve_mimic=False)

        # ----------------------------------------------------------------------
        # ステップ 2 [本番: usd/layer.py GeometricLayer + usd/writer.py]
        # Session Layer 配下に無名 Sublayer を差し込み、元の USD を汚さずに PhysX 関節とコライダーを無効化する。
        # 初回のみ USD Sublayer へ初期姿勢を確定させ、毎フレームの更新用には Fabric ライターを用意する。
        # ----------------------------------------------------------------------
        self.layer = GeometricLayer(stage, GeometricLayerOptions(collision_mode="none"))
        adjacent_paths = [
            (self.link_path_map[a], self.link_path_map[b])
            for a, b, _ in model.adjacent_link_pairs()
            if a in self.link_path_map and b in self.link_path_map
        ]
        self.layer.register(
            link_prim_paths=self._prim_paths,
            articulation_root_paths=list(info.articulation_root_paths),
            joint_prim_paths=list(info.joint_prim_paths),
            adjacent_link_paths=adjacent_paths,
        )
        self.layer.apply()

        self._solver = LocalPoseSolver(stage, self._prim_paths)
        self._usd_writer = GeometricUsdWriter(self.layer, self._prim_paths)
        self._fabric_writer = GeometricFabricWriter(stage, self._prim_paths)
        self._usd_writer.write(self._solver, self._world[self._prim_link_indices])
        self._fabric_writer.write(self._solver, self._world[self._prim_link_indices])

        # ----------------------------------------------------------------------
        # ステップ 3 [本番: robot.py collider_paths / collision_filter / scene]
        # 隣接リンクと USD の除外ペアをフィルタに登録し、Newton 自前コリジョン空間 (GeometricScene) を構築する。
        # (GeometricScene が参照する世代番号 structure_version / collider_version は固定値 0 とする)
        # ----------------------------------------------------------------------
        self.structure_version: int = 0
        self.collider_version: int = 0
        self.collider_paths: dict[str, list[str]] = {
            name: find_colliders(stage, path, self._prim_paths) for name, path in self.link_path_map.items()
        }
        self.collision_filter = GeometricCollisionFilter.from_model(model)
        for link_a, link_b in info.filtered_pairs:
            self.collision_filter.add_pair(link_a, link_b, reason="usd_filtered_pairs")

        self.scene = GeometricScene(stage, device="auto", convex_meshes=True)
        self.scene.add_robot(self)  # type: ignore[arg-type]

    def _default_scope(self) -> str:
        """`GeometricScene.check_collisions` が `scope=None` 時に参照する既定スコープ。"""
        return "all"

    def set_dof_positions(self, positions: np.ndarray | list[float]) -> None:
        """関節角度 [rad] (直動軸は [m]) を更新し、CPU 順運動学から Fabric へ直接書き込む。

        本番対応箇所: `runtime/robot.py` の `set_dof_positions()` -> `_set_positions_rad()` -> `_push()`
        """
        # 1. 可動範囲でクランプし、mimic 従動軸を解決する
        values = np.asarray(positions, dtype=float).reshape(self.model.num_dofs)
        self._q = self.model.resolve_mimic(np.clip(values, self._lower, self._upper))

        # 2. CPU NumPy で全リンクのワールド姿勢行列 (num_links, 4, 4) を一括計算する
        self._world = self._base @ self.model.forward_kinematics(self._q, resolve_mimic=False)

        # 3. USD へは書き込まず、描画キャッシュ Fabric のローカル行列だけを更新する
        self._fabric_writer.write(self._solver, self._world[self._prim_link_indices])

    def check_collisions(self, clearance: float = 0.0) -> list[GeometricCollisionPair]:
        """現在の `self._q` に対して、USD フラッシュ不要・0 フレーム遅延で Newton 干渉判定を実行する。

        本番対応箇所: `runtime/robot.py` の `check_collisions()` -> `collision/newton_scene.py`
        """
        link_set = GeometricLinkSet(self, self.model.link_names, self.name)  # type: ignore[arg-type]
        return self.scene.check_collisions(self, link_set=link_set, scope="all", clearance=clearance)  # type: ignore[arg-type]

    def close(self) -> None:
        """ライターと Newton コリジョン空間を解放し、Sublayer を外して元の Articulation 構成へ戻す。

        本番対応箇所: `runtime/robot.py` の `close()`
        """
        self._fabric_writer.close()
        self._usd_writer.close()
        self.scene.close()
        self.layer.remove()


# ==============================================================================
# 単独実行用の最小検証エントリポイント
# ==============================================================================


def _run_verification() -> None:
    assert _SIM_APP is not None
    sim_app = _SIM_APP
    isaac_root = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")

    import omni.timeline
    import omni.usd
    from pxr import Gf, UsdPhysics

    ctx = omni.usd.get_context()
    ctx.new_stage()
    sim_app.update()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")

    # UR10e ロボットと、手先付近の静的障害物ボックスを配置する
    ur10e_usd = isaac_root / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
    robot_prim = stage.DefinePrim("/World/UR10e", "Xform")
    robot_prim.GetReferences().AddReference(ur10e_usd.as_posix())

    obstacle = UsdGeom.Cube.Define(stage, "/World/Obstacle")
    obstacle.CreateSizeAttr(0.30)
    obstacle.AddTranslateOp().Set(Gf.Vec3d(0.65, 0.15, 0.35))
    UsdPhysics.CollisionAPI.Apply(obstacle.GetPrim())

    for _ in range(3):
        sim_app.update()

    robot = MinimalCpuNewtonRobot(stage, "/World/UR10e")
    # 初期姿勢で接触している隣接外ペアがあれば除外登録しておく
    for pair in robot.scene.check_within(GeometricLinkSet(robot, robot.model.link_names, robot.name)):  # type: ignore[arg-type]
        robot.collision_filter.add_pair(pair.link_a, pair.link_b, reason="touching_at_setup")

    omni.timeline.get_timeline_interface().play()
    sim_app.update()

    # 1. 退避姿勢: 干渉 0 件であることを確認する
    q_safe = np.array([0.0, -1.57, -1.20, -1.57, 1.57, 0.0])
    robot.set_dof_positions(q_safe)
    hits_safe = robot.check_collisions()

    # 2. 障害物へ手先を伸ばした姿勢: app.update() を挟まず同一フレーム (0フレーム遅延) で干渉を検出する
    q_hit = np.array([0.15, -0.55, 0.95, -0.40, 1.57, 0.0])
    robot.set_dof_positions(q_hit)
    hits_collide = robot.check_collisions(clearance=0.05)

    print(f"[MinimalCpuNewtonRobot] num_dofs={robot.model.num_dofs}, safe_hits={len(hits_safe)}, near_or_hit={len(hits_collide)}")
    assert len(hits_safe) == 0, f"退避姿勢で想定外の干渉が検出された: {hits_safe}"
    assert len(hits_collide) > 0, "接近姿勢で干渉またはクリアランスペアが検出されなかった"

    omni.timeline.get_timeline_interface().stop()
    robot.close()
    assert not robot.layer.is_applied(), "close() 後に GeometricLayer が残っている"
    print("[MinimalCpuNewtonRobot] PASS: 0フレーム干渉判定および Sublayer 非破壊復元を確認完了")
    sim_app.close()


if __name__ == "__main__":
    _run_verification()
