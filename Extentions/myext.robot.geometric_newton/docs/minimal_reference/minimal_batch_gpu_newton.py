"""読解用・最小リファレンス実装 ②: 複数台ロボット GPU バッチ（Newton GPU 順運動学 ＋ GPU Fabric 直接書込 ＋ CUDA Graph 一括干渉判定）。

目的:
    本番の `runtime/robot_view.py`（約 1,280 行）には、単体 `GeometricRobot` との双方向キャッシュ共有・
    動的な台数増減 (`with_articulations`)・USD 変更通知の集約・フォールバック経路が含まれている。
    このファイルでは「同一構造の N 台のロボットを GPU 上の Newton 順運動学で一括更新し、CPU へ行列を
    一切読み戻さずに Fabric の `omni:fabric:localMatrix` へ GPU 直接書き込みし、`CUDA Graph` で
    全 N 台の干渉を一括判定する本筋」だけを `if` 分岐なしの一直線で示す。

単独実行（ヘッドレス動作確認）:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\docs\\minimal_reference\\minimal_batch_gpu_newton.py --headless
"""

from __future__ import annotations

import argparse
import os
import sys
from dataclasses import dataclass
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

from myext.robot.geometric_newton.collision.newton_batched import BatchedNewtonScene
from myext.robot.geometric_newton.collision.types import GeometricCollisionPair, find_colliders
from myext.robot.geometric_newton.model import GeometricCollisionFilter, GeometricRobotModel
from myext.robot.geometric_newton.usd.layer import GeometricLayer, GeometricLayerOptions
from myext.robot.geometric_newton.usd.reader import UsdArticulationSource, _np, read_articulation, split_scale
from myext.robot.geometric_newton.usd.writer import GeometricGpuFabricWriter, GeometricUsdWriter, LocalPoseSolver


@dataclass
class _MinimalSlot:
    """`BatchedNewtonScene` が参照する 1 台分の最小メタデータ（単体 `GeometricRobot` を丸ごと作らずに済ませる）。"""

    stage: Usd.Stage
    model: GeometricRobotModel
    name: str
    root_prim_paths: list[str]
    link_path_map: dict[str, str]
    collider_paths: dict[str, list[str]]
    collision_filter: GeometricCollisionFilter
    _prim_link_indices: np.ndarray


class MinimalGpuBatchRobots:
    """同一構造ロボット N 台を GPU 完結で一括駆動・一括干渉判定する最小構成クラス。"""

    def __init__(self, stage: Usd.Stage, root_prim_paths: list[str], *, device: str = "cuda:0") -> None:
        # ----------------------------------------------------------------------
        # ステップ 1 [本番: robot_view.py _create_view_robots()]
        # 1 台目だけ USD から運動学構造とコライダー定義を読み取り、2 台目以降はパス接頭辞の置換で複製する。
        # ----------------------------------------------------------------------
        first_root = root_prim_paths[0].rstrip("/")
        tmpl_model, tmpl_info = read_articulation(stage, UsdArticulationSource(first_root, auto_components=False))
        self.stage: Usd.Stage = stage
        self.model: GeometricRobotModel = tmpl_model
        self.num_robots: int = len(root_prim_paths)

        xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        tmpl_link_map = {n: p for n, p in tmpl_info.link_prim_paths.items() if p}
        tmpl_prim_paths = list(tmpl_link_map.values())
        tmpl_colliders = {n: find_colliders(stage, p, tmpl_prim_paths) for n, p in tmpl_link_map.items()}

        shared_filter = GeometricCollisionFilter.from_model(tmpl_model)
        for link_a, link_b in tmpl_info.filtered_pairs:
            shared_filter.add_pair(link_a, link_b, reason="usd_filtered_pairs")

        self.robots: list[_MinimalSlot] = []
        layer_entries: list[dict] = []
        bases: list[np.ndarray] = []
        all_prim_paths: list[str] = []
        prim_link_indices = np.array(
            [i for i, n in enumerate(tmpl_model.link_names) if n in tmpl_link_map], dtype=int
        )

        for raw_root in root_prim_paths:
            root_i = raw_root.rstrip("/")
            remap = lambda p, r=root_i: (r + p[len(first_root) :]) if (p == first_root or p.startswith(first_root + "/")) else p  # noqa: E731
            link_map_i = {n: remap(p) for n, p in tmpl_link_map.items()}
            colliders_i = {n: [remap(cp) for cp in cps] for n, cps in tmpl_colliders.items()}
            prim_paths_i = [link_map_i[tmpl_model.link_names[idx]] for idx in prim_link_indices]
            all_prim_paths.extend(prim_paths_i)

            root_link_prim = stage.GetPrimAtPath(link_map_i[tmpl_model.root_link])
            bases.append(split_scale(_np(xform_cache.GetLocalToWorldTransform(root_link_prim)))[0])

            adjacent_i = [
                (link_map_i[a], link_map_i[b])
                for a, b, _ in tmpl_model.adjacent_link_pairs()
                if a in link_map_i and b in link_map_i
            ]
            layer_entries.append(
                {
                    "link_prim_paths": prim_paths_i,
                    "articulation_root_paths": [remap(p) for p in tmpl_info.articulation_root_paths],
                    "joint_prim_paths": [remap(p) for p in tmpl_info.joint_prim_paths],
                    "adjacent_link_paths": adjacent_i,
                }
            )
            self.robots.append(
                _MinimalSlot(
                    stage=stage,
                    model=tmpl_model,
                    name=root_i.rsplit("/", 1)[-1],
                    root_prim_paths=[root_i],
                    link_path_map=link_map_i,
                    collider_paths=colliders_i,
                    collision_filter=shared_filter,
                    _prim_link_indices=prim_link_indices,
                )
            )

        # ----------------------------------------------------------------------
        # ステップ 2 [本番: usd/layer.py register_many() + apply()]
        # 共有の無名 Sublayer 1 枚に全 N 台分の上書きを 1 回の Sdf.ChangeBlock で一括登録・適用する。
        # ----------------------------------------------------------------------
        self.layer = GeometricLayer(stage, GeometricLayerOptions(collision_mode="none"))
        self.layer.register_many(layer_entries)
        self.layer.apply()

        self._base: np.ndarray = np.stack(bases, axis=0)  # (N, 4, 4)
        self._lower: np.ndarray = tmpl_model.dof_lower_limits
        self._upper: np.ndarray = tmpl_model.dof_upper_limits
        q0 = tmpl_model.resolve_mimic(np.clip(np.zeros(tmpl_model.num_dofs), self._lower, self._upper))
        self._q: np.ndarray = np.tile(q0, (self.num_robots, 1))  # (N, num_dofs)

        # 初回のみ USD Sublayer へ初期姿勢を確定させておく
        self._solver = LocalPoseSolver(stage, all_prim_paths)
        self._usd_writer = GeometricUsdWriter(self.layer, all_prim_paths)
        init_world = (self._base[:, None] @ tmpl_model.forward_kinematics(self._q, resolve_mimic=False))[
            :, prim_link_indices
        ].reshape(-1, 4, 4)
        self._usd_writer.write(self._solver, init_world)

        # ----------------------------------------------------------------------
        # ステップ 3 [本番: collision/newton_batched.py + usd/writer.py GeometricGpuFabricWriter]
        # N ワールド複製の BatchedNewtonScene (CUDA Graph 録画済み) と、Newton の GPU 配列 `state.body_q` を
        # CPU を経由せず直接 Fabric の `omni:fabric:localMatrix` へ書き込む GPU ライターを構築する。
        # ----------------------------------------------------------------------
        self.newton_scene = BatchedNewtonScene(
            self,  # type: ignore[arg-type]
            device=device,
            convex_meshes=True,
            use_cuda_graph=True,
        )
        self._gpu_fabric_writer = GeometricGpuFabricWriter(
            stage,
            all_prim_paths,
            self.newton_scene.prim_body_indices,
            solver=self._solver,
            device=self.newton_scene.device,
        )
        self.set_dof_positions_batch(self._q)

    def set_dof_positions_batch(self, positions: np.ndarray) -> None:
        """全 N 台の関節角度 `(N, num_dofs)` を GPU 順運動学で評価し、GPU 上のまま Fabric へ直接書き込む。

        本番対応箇所: `runtime/robot_view.py` の `set_dof_positions()` -> `_push()` (GPU 高速経路)
        """
        # 1. 可動範囲クランプと mimic 従動軸の解決 (N, num_dofs)
        values = np.broadcast_to(np.asarray(positions, dtype=float), (self.num_robots, self.model.num_dofs))
        self._q = self.model.resolve_mimic(np.clip(values, self._lower, self._upper))

        # 2. Newton GPU カーネル (CUDA Graph) で `newton_state.body_q` のみを更新する (CPU への行列読み戻し 0 バイト)
        self.newton_scene.eval_fk_batch(self._q, self._base, resolve_mimic=False, return_matrices=False)

        # 3. Warp カーネルで `omni:fabric:localMatrix` へ直接書き込み、IFabricHierarchy で子孫 prim へ伝播する
        self._gpu_fabric_writer.write_body_q(
            self.newton_scene.newton_state.body_q,
            int(self.newton_scene.newton_model.body_count),
        )

    def check_collisions_batch(self, clearance: float = 0.0) -> list[list[GeometricCollisionPair]]:
        """全 N 台分の自己干渉＋共有環境干渉を `CUDA Graph` 1 回起動で一括判定する。

        本番対応箇所: `runtime/robot_view.py` の `check_collisions_batch()`
        """
        return self.newton_scene.check_collisions_batch(
            self._q,
            self._base,
            scope="all",
            clearance=clearance,
            resolve_mimic=False,
        )

    def close(self) -> None:
        """GPU Fabric タグ属性・Newton バッチ空間を解放し、共有 Sublayer を外して元の構成へ戻す。"""
        self._gpu_fabric_writer.close()
        self._usd_writer.close()
        self.newton_scene.close()
        self.layer.remove()


# ==============================================================================
# 単独実行用の最小検証エントリポイント
# ==============================================================================


def _run_verification() -> None:
    assert _SIM_APP is not None
    sim_app = _SIM_APP
    isaac_root = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")

    import omni.usd
    from pxr import Gf, UsdPhysics

    ctx = omni.usd.get_context()
    ctx.new_stage()
    sim_app.update()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")

    ur10e_usd = isaac_root / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"
    num_robots = 8
    root_paths: list[str] = []
    for i in range(num_robots):
        path = f"/World/UR_{i}"
        prim = stage.DefinePrim(path, "Xform")
        prim.GetReferences().AddReference(ur10e_usd.as_posix())
        row, col = divmod(i, 4)
        UsdGeom.Xformable(prim).ClearXformOpOrder()
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(col * 1.6, row * 1.8, 0.0))
        root_paths.append(path)

    # UR_1 (col=1, row=0 -> x=1.6, y=0.0) の手先が実際に貫通する位置に共有環境障害物を置く
    obs = UsdGeom.Cube.Define(stage, "/World/SharedObstacle")
    obs.CreateSizeAttr(0.45)
    obs.AddTranslateOp().Set(Gf.Vec3d(1.6 + 0.55, 0.12, 0.42))
    UsdPhysics.CollisionAPI.Apply(obs.GetPrim())

    for _ in range(3):
        sim_app.update()

    batch = MinimalGpuBatchRobots(stage, root_paths, device="auto")

    # UR_1 以外の 7 台は退避姿勢、UR_1 だけ共有障害物へ貫通する姿勢を 1 枚のバッチ配列で同時に与える
    q_batch = np.tile(np.array([0.0, -1.57, -1.20, -1.57, 1.57, 0.0]), (num_robots, 1))
    q_batch[1] = np.array([0.15, -0.55, 0.95, -0.40, 1.57, 0.0])
    batch.set_dof_positions_batch(q_batch)
    results = batch.check_collisions_batch(clearance=0.0)

    hit_counts = [len(r) for r in results]
    print(f"[MinimalGpuBatchRobots] N={num_robots}, device={batch.newton_scene.device}, hit_counts={hit_counts}")
    assert hit_counts[0] == 0, f"退避姿勢の UR_0 で想定外の干渉: {results[0]}"
    assert hit_counts[1] > 0, "障害物へ向かった UR_1 で干渉ペアが検出されなかった"

    batch.close()
    assert not batch.layer.is_applied(), "close() 後に GeometricLayer が残っている"
    print("[MinimalGpuBatchRobots] PASS: GPUバッチ順運動学・Fabric直接書込・CUDA Graph一括干渉判定を確認完了")
    sim_app.close()


if __name__ == "__main__":
    _run_verification()
