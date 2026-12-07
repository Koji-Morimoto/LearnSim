"""リンクの姿勢をステージ (USD / Fabric / GPU Fabric) へ書き込むライター群。

構成クラスと役割:
    - `LocalPoseSolver`:
      スケール抜きのワールド姿勢 `(K, 4, 4)` から、各リンク prim の親 prim に対するローカル姿勢を求める。
      USD 階層上の prim の親子関係が、ロボットの運動学上のリンク親子関係と一致していなくても正しく動作する。
    - `GeometricUsdWriter`:
      `GeometricLayer` の無名 Sublayer 上の `xformOp:transform` 属性へ `Sdf.ChangeBlock` で一括書き込みする。
      PhysX バックエンド (`collision_backend="physx"`) が参照する USD 姿勢を最新化するために必要。
    - `GeometricFabricWriter`:
      Fabric (`IFabricHierarchy` / `XformPrim`) のローカル行列へ書き込む。描画へ高速反映されるが USD には残らない。
      Newton バックエンド (`collision_backend="newton"`) と組めば USD への flush なしで 0 フレーム遅延の干渉チェックが可能。
    - `GeometricGpuFabricWriter`:
      Newton の `state.body_q` (Warp GPU 配列) を CPU へ戻さず、Warp カーネル 1 回で直接 Fabric の
      `omni:fabric:worldMatrix` へ書き込む GPU 高速パス。

座標・行列・四元数の規約 (本モジュール全体で統一):
    - `GeometricRobot` / `LocalPoseSolver` 内部の 4x4 行列:
      **列ベクトル形式** (`v' = M @ v`)。並進は第 3 列 `M[:3, 3]`、回転は左上 `M[:3, :3]`。
    - USD `Gf.Matrix4d` / `usdrt.Gf.Matrix4d` / Fabric `omni:fabric:worldMatrix` / `omni:fabric:localMatrix`:
      **行ベクトル形式** (`v' = v @ M`)。並進は第 3 行 `M[3, :3]`、回転は左上 `M[:3, :3]` の転置。
      そのため USD / Fabric との入出力境界では必ず転置 (`swapaxes(-1, -2)` / `.T` / `wp.transpose`) を行う。
    - 四元数:
      `GeometricRobot` (`model.transforms`) は `(w, x, y, z)`、Warp / Newton (`wp.transform`) は `(x, y, z, w)`。

書き込み時間の目安: USD は 1 リンク約 12 µs、Fabric 一括は約 0.13 ms、GPU Fabric 直接書き込みは約 0.09 ms。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Literal, Sequence

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom

from .layer import GeometricLayer, profile_zone
from ..model import transforms as tf
from .reader import _np, split_scale_batch

__all__ = [
    "WriteTarget",
    "LocalPoseSolver",
    "GeometricTransformWriter",
    "GeometricUsdWriter",
    "GeometricFabricWriter",
    "GeometricGpuFabricWriter",
]

# ==============================================================================
# 定数とローカル姿勢ソルバー (LocalPoseSolver)
# ==============================================================================

WriteTarget = Literal["fabric", "usd", "both"]

# `GeometricFabricWriter` が 1 prim ずつの `set_local_xform` を使うか、
# `XformPrim.set_local_poses` (Warp 配列の一括書き込み) を使うかの境界値。
# 24 prim 未満では `XformPrim` 経由のオーバーヘッドのほうが大きく、個別書き込みのほうが速い。
FABRIC_BATCH_MIN_PRIMS = 24


class LocalPoseSolver:
    """K 個のリンク prim について、スケール抜きのワールド姿勢から親 prim に対するローカル姿勢を求める。

    なぜ単純な「親リンクの逆行列 @ 自リンク」では足りないか:
        USD アセットでは、リンク prim の USD 上の親が運動学上の親リンクとは限らない
        (例: 全リンクが `/World/Robot` 直下にフラット配置されている、途中に中間 `Xform` が挟まる、
        あるいは別リンク prim の配下に入れ子になっている)。
        そこで初期化 (`refresh`) 時に USD 階層を調べ、
        - 祖先に別の管理対象リンク prim がある場合は、その祖先リンクの「新しいワールド姿勢」に
          固定相対変換 `self._rel` を合成して親 prim の最新ワールド姿勢を求める。
        - 祖先に管理対象リンク prim がない場合は、親 prim は固定とみなして `refresh()` 時の姿勢を使う
          (ロボット外の親 `Xform` を動かした場合は `robot.refresh()` を呼ぶ)。
    """

    def __init__(self, stage: Usd.Stage, prim_paths: list[str]) -> None:
        self._stage = stage
        self._paths = list(prim_paths)
        self.refresh()

    @property
    def prim_paths(self) -> list[str]:
        return list(self._paths)

    @property
    def world_scales(self) -> np.ndarray:
        """各 prim のワールドスケール `(K, 3)`。"""
        return self._world_scale.copy()

    def gpu_local_params(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """GPU カーネルで `omni:fabric:localMatrix` を計算するための親変換・スケール情報を返す。

        戻り値:
            `(ancestor_prim_indices (K,), rel_xforms_xyzw (K, 7), parent_scales (K, 3), local_scales (K, 3))`。
            - `ancestor_prim_indices[k]`: 祖先にある管理対象リンクの `prim_paths` 上インデックス（無ければ `-1`）。
            - `rel_xforms_xyzw[k]`: `self._rel[k]`（剛体変換）を Warp `wp.transform` 規約 `[px, py, pz, qx, qy, qz, qw]` へ変換した配列。
            - `parent_scales[k]` / `local_scales[k]`: 親 prim のワールドスケールと、親スケール打ち消し済みのローカルスケール。
        """
        k = len(self._paths)
        if k == 0:
            return (
                np.zeros((0,), dtype=np.int32),
                np.zeros((0, 7), dtype=np.float32),
                np.ones((0, 3), dtype=np.float32),
                np.ones((0, 3), dtype=np.float32),
            )
        q_wxyz = tf.matrix_to_quat(self._rel[:, :3, :3])
        rel_xyzw = np.empty((k, 7), dtype=np.float32)
        rel_xyzw[:, :3] = self._rel[:, :3, 3]
        rel_xyzw[:, 3] = q_wxyz[:, 1]
        rel_xyzw[:, 4] = q_wxyz[:, 2]
        rel_xyzw[:, 5] = q_wxyz[:, 3]
        rel_xyzw[:, 6] = q_wxyz[:, 0]
        return (
            self._ancestor.astype(np.int32, copy=True),
            rel_xyzw,
            self._parent_scale.astype(np.float32, copy=True),
            self._local_scale.astype(np.float32, copy=True),
        )

    def refresh(self) -> None:
        """USD から親 prim と祖先リンクの姿勢・スケールを読み直す。

        USD API 呼び出しは `UsdGeom.XformCache` で prim ごとに 1 回だけ済ませ、
        スケール分離と相対変換計算は NumPy バッチで全 prim まとめて実行する。
        """
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        index = {p: i for i, p in enumerate(self._paths)}
        k = len(self._paths)
        eye = Gf.Matrix4d(1.0)
        parent_m, prim_m, anc_m = [], [], []
        ancestor = np.full(k, -1, dtype=int)  # 祖先にある管理対象リンク prim の番号 (無ければ -1)
        for i, path in enumerate(self._paths):
            prim = self._stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid():
                raise ValueError(f"prim が無い: {path}")
            parent = prim.GetParent()
            parent_m.append(eye if parent.IsPseudoRoot() else cache.GetLocalToWorldTransform(parent))
            prim_m.append(cache.GetLocalToWorldTransform(prim))
            # 祖先にある管理対象リンク prim は USD prim をたどらずパス文字列の親切り詰めで高速探索する
            anc_path = path.rsplit("/", 1)[0]
            while anc_path and anc_path not in index:
                anc_path = anc_path.rsplit("/", 1)[0] if "/" in anc_path[1:] else ""
            if anc_path:
                ancestor[i] = index[anc_path]
                anc_m.append(cache.GetLocalToWorldTransform(self._stage.GetPrimAtPath(anc_path)))
            else:
                anc_m.append(eye)
        self._ancestor = ancestor
        if k == 0:
            self._rel = np.zeros((0, 4, 4))
            self._parent_scale = self._local_scale = self._world_scale = np.ones((0, 3))
        else:
            # `Gf.Matrix4d` は行ベクトル形式 (第 3 行が並進) なので、転置して列ベクトル形式へ揃える
            to_np = lambda ms: np.swapaxes(np.array(ms, dtype=float), -1, -2)  # noqa: E731
            parent_rigid, parent_scale = split_scale_batch(to_np(parent_m))
            world_scale = split_scale_batch(to_np(prim_m))[1]
            anc_rigid = split_scale_batch(to_np(anc_m))[0]
            self._parent_scale = parent_scale
            self._world_scale = world_scale
            # 親 prim のスケールを打ち消して元のワールドスケールを保つためのローカルスケール
            self._local_scale = world_scale / parent_scale
            # 祖先リンク (スケール抜き) から見た親 prim (スケール抜き) の固定相対変換。
            # 祖先リンクが無い場合は `anc_rigid` が単位行列なので、親 prim のワールド姿勢そのものになる。
            self._rel = tf.invert(anc_rigid) @ parent_rigid
        self._has_ancestor = self._ancestor >= 0

    def solve(self, world: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """スケール抜きのワールド姿勢 `world (K, 4, 4)` (列ベクトル形式) をローカル姿勢へ変換する。

        戻り値:
            `(ローカル位置 (K, 3), ローカル回転行列 (K, 3, 3))`。
            親 prim に非単位スケール (`self._parent_scale`) がある場合、USD のローカル並進は親スケールで
            拡大されてワールドへ出るため、あらかじめ `self._parent_scale` で割って補正する。
        """
        parent = self._rel.copy()
        if self._has_ancestor.any():
            idx = np.nonzero(self._has_ancestor)[0]
            parent[idx] = world[self._ancestor[idx]] @ self._rel[idx]
        local = tf.invert(parent) @ world
        return local[:, :3, 3] / self._parent_scale, local[:, :3, :3]

    def local_matrices(self, world: np.ndarray) -> np.ndarray:
        """USD / Fabric のローカル行列 `(K, 4, 4)` を組み立てる (`Gf.Matrix4d` と同じ行ベクトル形式・スケール込み)。

        列ベクトル形式では `M_col[:3, :3] = R @ diag(s)` となるが、行ベクトル形式では転置が必要なため
        `out[:, :3, :3] = (rot * local_scale).T`、並進は第 3 行 `out[:, 3, :3] = pos` に配置する。
        """
        pos, rot = self.solve(world)
        out = np.zeros((len(self._paths), 4, 4))
        out[:, :3, :3] = np.swapaxes(rot * self._local_scale[:, None, :], -1, -2)
        out[:, 3, :3] = pos
        out[:, 3, 3] = 1.0
        return out


# ==============================================================================
# ライター抽象基底と USD ライター (GeometricUsdWriter)
# ==============================================================================


class GeometricTransformWriter(ABC):
    """リンク姿勢の書き込み先インターフェース。prim の並びは生成時に渡した `prim_paths` の順。"""

    @abstractmethod
    def write(self, solver: LocalPoseSolver, world: np.ndarray) -> None:
        """スケール抜きのワールド姿勢 `world (K, 4, 4)` (列ベクトル形式) を書き込む。"""

    def close(self) -> None:
        """保持している USD / Fabric リソースを解放する。"""


class GeometricUsdWriter(GeometricTransformWriter):
    """`GeometricLayer` の無名 Sublayer 上にある `xformOp:transform` 属性へ直接書き込むライター。

    `Usd.Attribute.Set` ではなく Sdf レベルの `AttributeSpec.default` を `Sdf.ChangeBlock` 内で
    まとめて更新する理由:
        - `Sdf.ChangeBlock` により、全リンク分の変更通知 (`Usd.Notice.ObjectsChanged`) を 1 回に集約できる。
        - Stage の EditTarget 切り替えコストを避け、1 リンクあたり約 12 µs まで高速化できる。
    """

    def __init__(self, layer: GeometricLayer, prim_paths: list[str]) -> None:
        self._layer = layer
        self._paths = list(prim_paths)
        self._specs: list[Sdf.AttributeSpec] | None = None
        self._specs_layer: Sdf.Layer | None = None

    @profile_zone("GeometricUsdWriter.write")
    def write(self, solver: LocalPoseSolver, world: np.ndarray) -> None:
        layer = self._layer.sdf_layer
        if layer is None:
            raise RuntimeError("Sublayer が付いていないので USD に書けない")
        # `GeometricLayer` が一度外されて付け直されると `Sdf.Layer` インスタンスが新しくなるため、
        # `self._specs_layer is not layer` を検知して `AttributeSpec` を取り直す。
        if self._specs is None or self._specs_layer is not layer:
            self._specs = self._layer.xform_specs(self._paths)
            self._specs_layer = layer
        flat = solver.local_matrices(world).reshape(len(self._paths), 16)
        with Sdf.ChangeBlock():
            for spec, row in zip(self._specs, flat):
                spec.default = Gf.Matrix4d(*row)

    def close(self) -> None:
        self._specs = None
        self._specs_layer = None


# ==============================================================================
# Fabric ローカル行列ライター (GeometricFabricWriter)
# ==============================================================================


class GeometricFabricWriter(GeometricTransformWriter):
    """Fabric のローカル行列へ姿勢を書き込むライター (描画は高速、USD へは書き出さない)。

    prim 数が `FABRIC_BATCH_MIN_PRIMS` (24) 以上なら `XformPrim.set_local_poses` の Warp 一括パス、
    未満なら `usdrt.hierarchy.IFabricHierarchy.set_local_xform` の個別書き込みを使う。
    """

    def __init__(self, stage: Usd.Stage, prim_paths: list[str], *, batch: bool | None = None) -> None:
        import usdrt
        from pxr import UsdUtils

        self._paths = list(prim_paths)
        self._batch = (len(prim_paths) >= FABRIC_BATCH_MIN_PRIMS) if batch is None else batch
        cache = UsdUtils.StageCache.Get()
        stage_id = cache.GetId(stage).ToLongInt()
        if stage_id < 0:
            stage_id = cache.Insert(stage).ToLongInt()
        self._rt_stage = usdrt.Usd.Stage.Attach(stage_id)
        self._hierarchy = usdrt.hierarchy.IFabricHierarchy().get_fabric_hierarchy(self._rt_stage.GetFabricId(), self._rt_stage.GetStageIdAsStageId())
        self._rt_paths = [usdrt.Sdf.Path(p) for p in prim_paths]
        self._usdrt = usdrt
        self._view = None

    @profile_zone("GeometricFabricWriter.write")
    def write(self, solver: LocalPoseSolver, world: np.ndarray) -> None:
        if self._batch:
            self._write_batch(solver, world)
        else:
            flat = solver.local_matrices(world).reshape(len(self._paths), 16)
            matrix = self._usdrt.Gf.Matrix4d
            for path, row in zip(self._rt_paths, flat):
                self._hierarchy.set_local_xform(path, matrix(*row))

    def _write_batch(self, solver: LocalPoseSolver, world: np.ndarray) -> None:
        import isaacsim.core.experimental.utils.backend as backend_utils
        import warp as wp

        if self._view is None:
            from isaacsim.core.experimental.prims import XformPrim

            self._view = XformPrim(self._paths)
        pos, rot = solver.solve(world)
        # `XformPrim.set_local_poses` の四元数規約は `(w, x, y, z)` であり `tf.matrix_to_quat` と一致する
        quat = tf.matrix_to_quat(rot)
        with backend_utils.use_backend("fabric"):
            self._view.set_local_poses(
                translations=wp.array(pos.astype(np.float32), dtype=wp.float32, device="cpu"),
                orientations=wp.array(quat.astype(np.float32), dtype=wp.float32, device="cpu"),
            )

    def read_world(self) -> np.ndarray:
        """Fabric 上のワールド行列 `(K, 4, 4)` (列ベクトル形式・スケール込み) を読み戻す確認用メソッド。

        `get_world_xform` の前に `update_world_xforms()` を呼んでローカル変更をワールドへ伝播させ、
        行ベクトル形式 (`usdrt.Gf.Matrix4d`) を `.T` で列ベクトル形式へ戻す。
        """
        self._hierarchy.update_world_xforms()
        return np.array([np.array(self._hierarchy.get_world_xform(p), dtype=float).reshape(4, 4).T for p in self._rt_paths])

    def close(self) -> None:
        self._view = None


# ==============================================================================
# GPU Fabric 直接ライター (GeometricGpuFabricWriter)
# ==============================================================================

# `GeometricGpuFabricWriter` が `IFabricHierarchy.update_world_xforms_gpu()` (GPU 階層伝播) を使うか、
# `update_world_xforms()` (CPU 階層伝播) を使うかの境界 prim 数。
# 実測 (RTX 3060 / 降順 100 反復): 7〜448 prim 帯では CPU 側 (0.07〜0.57 ms) が GPU 側 (0.09〜0.86 ms) より速く、
# 1,792〜7,040 prim では GPU 側 (0.32〜0.49 ms) が CPU 側 (0.96〜1.82 ms) の 3〜4 倍高速になる。
GPU_HIERARCHY_MIN_PRIMS = 512

_GPU_FABRIC_LOCAL_KERNEL = None


def _get_gpu_fabric_local_kernel():
    """`newton_body_q` から `omni:fabric:localMatrix` を GPU 上で直接生成する Warp カーネルを遅延コンパイルして返す。

    フラット配置 (親が固定 prim)・中間 Xform 挟み・ネスト配置 (祖先が別の管理対象リンク)・
    非単位スケールのすべてを `LocalPoseSolver` と同じ数式で 1 パス並列計算する。
    """
    global _GPU_FABRIC_LOCAL_KERNEL
    if _GPU_FABRIC_LOCAL_KERNEL is None:
        import warp as wp

        @wp.kernel(enable_backward=False)
        def _write_fabric_local_matrices(
            fabric_local: wp.fabricarray(dtype=wp.mat44d),
            newton_indices: wp.fabricarray(dtype=wp.uint32),
            ancestor_body_indices: wp.array(ndim=1, dtype=wp.int32),
            rel_xforms: wp.array(ndim=1, dtype=wp.transformf),
            parent_scales: wp.array(ndim=1, dtype=wp.vec3f),
            local_scales: wp.array(ndim=1, dtype=wp.vec3f),
            newton_body_q: wp.array(ndim=1, dtype=wp.transformf),
            body_count: int,
        ):
            i = int(wp.tid())
            idx = int(newton_indices[i])
            if idx < body_count:
                anc = ancestor_body_indices[idx]
                if anc >= 0 and anc < body_count:
                    parent_xform = wp.transform_multiply(newton_body_q[anc], rel_xforms[idx])
                else:
                    parent_xform = rel_xforms[idx]
                local_xform = wp.transform_multiply(wp.transform_inverse(parent_xform), newton_body_q[idx])
                ps = parent_scales[idx]
                lp = wp.vec3f(local_xform.p[0] / ps[0], local_xform.p[1] / ps[1], local_xform.p[2] / ps[2])
                # `wp.transform_compose` は列ベクトル形式 (`mat44f`)、Fabric の `omni:fabric:localMatrix` は
                # `Gf.Matrix4d` 準拠の行ベクトル形式であるため、転置して倍精度 `wp.mat44d` へ変換して書き込む。
                fabric_local[i] = wp.mat44d(wp.transpose(wp.transform_compose(lp, local_xform.q, local_scales[idx])))

        _GPU_FABRIC_LOCAL_KERNEL = _write_fabric_local_matrices
    return _GPU_FABRIC_LOCAL_KERNEL


class GeometricGpuFabricWriter:
    """Newton の `state.body_q` (Warp GPU 配列) を CPU を経由せず直接 Fabric の `omni:fabric:localMatrix` へ書くライター。

    なぜ `omni:fabric:worldMatrix` ではなく `omni:fabric:localMatrix` へ書き込むのか:
        1. Kit 109+ の Fabric Scene Delegate (FSD) では `omni:fabric:localMatrix` が正規の編集口、
           `omni:fabric:worldMatrix` は `IFabricHierarchy` が算出する読み取り専用キャッシュである。
        2. `worldMatrix` へ直接書き込むと、次フレームで `IFabricHierarchy` が CPU 側で
           `worldMatrix -> localMatrix` の逆算を強制実行して大台数ほど著しく遅くなり
           (54 軸 × 128 台 = 7,040 リンクで逆算だけで 4.46 ms)、ネスト階層では逆算順序不定リスクも伴う。
        3. `localMatrix` へ書き込んで `IFabricHierarchy.update_world_xforms_gpu()` (大規模時) または
           `update_world_xforms()` (小規模時) を呼ぶことで、GPU 上のまま全子孫 prim
           (末端リンクの子カメラ・センサー・見た目メッシュ等) へ正しく `worldMatrix` が伝播し、
           かつ 7,040 リンク規模で逆算方式の約 3.5〜4.3 倍高速になる。

    なぜ `SelectPrims` をキャッシュせず毎回取得するのか:
        `app.update()`・`timeline.play()`・`flush_to_usd()` のタイミングで Fabric 内部バケットが
        再配置されるため、`SelectPrims` を `PrepareForReuse()` なしで使い回すと書き込んでも反映されない
        (実測で 0.4〜0.7 m ズレる)。一方、毎回のフレッシュ取得は 3,584 prim でも約 0.18 ms と一定で軽量。
    """

    def __init__(
        self,
        stage: Usd.Stage,
        prim_paths: Sequence[str],
        body_indices: Sequence[int],
        *,
        solver: LocalPoseSolver | None = None,
        world_scales: np.ndarray | None = None,
        device: str = "cuda:0",
    ) -> None:
        import usdrt
        from pxr import UsdUtils

        self._stage = stage
        self._paths = list(prim_paths)
        self._body_indices = [int(i) for i in body_indices]
        self._device = str(device)
        # インスタンス固有のタグ属性名にし、複数ロボット / 複数 View が同一ステージに共存しても衝突しないようにする
        self._tag_idx = f"geom_newton:idx_{id(self)}"
        cache = UsdUtils.StageCache.Get()
        stage_id = cache.GetId(stage).ToLongInt()
        if stage_id < 0:
            stage_id = cache.Insert(stage).ToLongInt()
        self._rt_stage = usdrt.Usd.Stage.Attach(stage_id)
        self._hierarchy = usdrt.hierarchy.IFabricHierarchy().get_fabric_hierarchy(
            self._rt_stage.GetFabricId(), self._rt_stage.GetStageIdAsStageId()
        )
        self._usdrt = usdrt
        self._hierarchy_needs_rebuild = True
        self._closed = False

        self._ancestor_body_indices = None
        self._rel_xforms = None
        self._parent_scales = None
        self._local_scales = None
        self._alloc_size = 0

        if solver is not None:
            self.sync_from_solver(solver)
        else:
            self.sync_from_solver(LocalPoseSolver(stage, self._paths), world_scales_override=world_scales)
        self._tag_prims()

    def sync_from_solver(
        self,
        solver: LocalPoseSolver,
        *,
        world_scales_override: np.ndarray | None = None,
    ) -> None:
        """`LocalPoseSolver` が持つ親 prim 相対変換・祖先リンク・スケール情報を GPU 配列へ転送する。"""
        import warp as wp

        anc_prim_idx, rel_xyzw, p_scales, l_scales = solver.gpu_local_params()
        if world_scales_override is not None and len(l_scales) > 0:
            ws = np.asarray(world_scales_override, dtype=np.float32)
            l_scales = ws / p_scales

        max_idx = max(self._body_indices) if self._body_indices else -1
        size = max(max_idx + 1, 1)
        anc_by_body = np.full((size,), -1, dtype=np.int32)
        rel_by_body = np.zeros((size, 7), dtype=np.float32)
        rel_by_body[:, 6] = 1.0  # 単位四元数 (x=0, y=0, z=0, w=1)
        ps_by_body = np.ones((size, 3), dtype=np.float32)
        ls_by_body = np.ones((size, 3), dtype=np.float32)

        for k, nb_idx in enumerate(self._body_indices):
            if nb_idx < 0:
                continue
            ap = int(anc_prim_idx[k])
            anc_by_body[nb_idx] = int(self._body_indices[ap]) if ap >= 0 else -1
            rel_by_body[nb_idx] = rel_xyzw[k]
            ps_by_body[nb_idx] = p_scales[k]
            ls_by_body[nb_idx] = l_scales[k]

        self._alloc_size = size
        self._ancestor_body_indices = wp.array(anc_by_body, dtype=wp.int32, device=self._device)
        self._rel_xforms = wp.array(rel_by_body, dtype=wp.transformf, device=self._device)
        self._parent_scales = wp.array(ps_by_body, dtype=wp.vec3f, device=self._device)
        self._local_scales = wp.array(ls_by_body, dtype=wp.vec3f, device=self._device)
        self._hierarchy_needs_rebuild = True

    def _tag_prims(self) -> None:
        """対象 prim に Newton body インデックスのタグと Fabric 階層行列属性 (`localMatrix` / `worldMatrix`) を準備する。"""
        usdrt = self._usdrt
        for prim_path, nb_idx in zip(self._paths, self._body_indices):
            rt_prim = self._rt_stage.GetPrimAtPath(usdrt.Sdf.Path(prim_path))
            if not rt_prim.IsValid():
                continue
            rt_prim.CreateAttribute(self._tag_idx, usdrt.Sdf.ValueTypeNames.UInt, True)
            rt_prim.GetAttribute(self._tag_idx).Set(int(nb_idx))
            xf = usdrt.Rt.Xformable(rt_prim)
            # `SetWorldXformFromUsd()` は旧 OmniHydra 用の `_worldPosition/_worldOrientation/_worldScale` を
            # 生成して 1 フレーム巻き戻りを起こすため使わず、FSD 用の行列属性のみ必要時に作成する。
            if not rt_prim.HasAttribute("omni:fabric:localMatrix"):
                xf.CreateFabricHierarchyLocalMatrixAttr()
            if not rt_prim.HasAttribute("omni:fabric:worldMatrix"):
                xf.CreateFabricHierarchyWorldMatrixAttr()
        self._hierarchy_needs_rebuild = True

    def _ensure_capacity(self, body_count: int) -> None:
        """Newton の `body_count` が初期化時の最大 body 番号を上回った場合のみ GPU 配列を拡張する。"""
        if body_count <= self._alloc_size:
            return
        import warp as wp

        new_size = int(body_count)
        anc = np.full((new_size,), -1, dtype=np.int32)
        rel = np.zeros((new_size, 7), dtype=np.float32)
        rel[:, 6] = 1.0
        ps = np.ones((new_size, 3), dtype=np.float32)
        ls = np.ones((new_size, 3), dtype=np.float32)
        old_n = self._alloc_size
        anc[:old_n] = self._ancestor_body_indices.numpy()
        rel[:old_n] = self._rel_xforms.numpy()
        ps[:old_n] = self._parent_scales.numpy()
        ls[:old_n] = self._local_scales.numpy()
        self._alloc_size = new_size
        self._ancestor_body_indices = wp.array(anc, dtype=wp.int32, device=self._device)
        self._rel_xforms = wp.array(rel, dtype=wp.transformf, device=self._device)
        self._parent_scales = wp.array(ps, dtype=wp.vec3f, device=self._device)
        self._local_scales = wp.array(ls, dtype=wp.vec3f, device=self._device)

    @profile_zone("GeometricGpuFabricWriter.write_body_q")
    def write_body_q(self, body_q_wp, body_count: int) -> None:
        """Newton の `state.body_q` (`wp.array[wp.transform]`) を GPU カーネルで `omni:fabric:localMatrix` へ書き込み、
        続けて `IFabricHierarchy` で全子孫 prim へ `omni:fabric:worldMatrix` を伝播する。
        """
        if self._closed or not self._paths:
            return
        import warp as wp

        usdrt = self._usdrt
        require_attrs = [
            (usdrt.Sdf.ValueTypeNames.Matrix4d, "omni:fabric:localMatrix", usdrt.Usd.Access.ReadWrite),
            (usdrt.Sdf.ValueTypeNames.UInt, self._tag_idx, usdrt.Usd.Access.Read),
        ]
        # 毎回フレッシュに `SelectPrims` を取得し、Play=ON 切替やバケット再配置による陳腐化を防ぐ
        selection = self._rt_stage.SelectPrims(require_attrs=require_attrs, device=self._device)
        if selection.GetCount() < len(self._paths):
            self._tag_prims()
            selection = self._rt_stage.SelectPrims(require_attrs=require_attrs, device=self._device)
        count = int(selection.GetCount())
        if count == 0:
            return
        fabric_local = wp.fabricarray(selection, "omni:fabric:localMatrix")
        newton_indices = wp.fabricarray(selection, self._tag_idx)
        self._ensure_capacity(body_count)
        wp.launch(
            _get_gpu_fabric_local_kernel(),
            dim=count,
            inputs=[
                fabric_local,
                newton_indices,
                self._ancestor_body_indices,
                self._rel_xforms,
                self._parent_scales,
                self._local_scales,
                body_q_wp,
                int(body_count),
            ],
            device=self._device,
        )
        # 後続の `IFabricHierarchy` が未完了の `localMatrix` を読まないよう GPU 完了を同期する (必須・1 重目)
        wp.synchronize_device(self._device)
        # 大規模 prim 数は GPU 階層伝播、小規模は固定費の小さい CPU 階層伝播を選択する。
        # `update_world_xforms_gpu()` は内部で `update_kernel` と同一ストリームの `cuStreamSynchronize` まで
        # 完了してから返るため (nsys で 100/100 回確認済み)、直後の追加 `wp.synchronize_device` は不要。
        if count >= GPU_HIERARCHY_MIN_PRIMS:
            no_struct_changes = not self._hierarchy_needs_rebuild
            if self._hierarchy.update_world_xforms_gpu(no_struct_changes):
                self._hierarchy_needs_rebuild = False
                return
        self._hierarchy.update_world_xforms()
        self._hierarchy_needs_rebuild = False

    def close(self) -> None:
        """Fabric 上に付与したカスタムタグ属性 `self._tag_idx` と GPU 配列を解放する。

        `usdrt.Usd.Prim` の属性削除 API は `RemoveAttribute` ではなく `RemoveProperty` であるため、
        必ず `RemoveProperty` で削除し、ステージ破棄以外の予期しない例外は警告ログへ出す。
        """
        if self._closed:
            return
        self._closed = True
        try:
            usdrt = self._usdrt
            for prim_path in self._paths:
                rt_prim = self._rt_stage.GetPrimAtPath(usdrt.Sdf.Path(prim_path))
                if rt_prim.IsValid() and rt_prim.HasAttribute(self._tag_idx):
                    rt_prim.RemoveProperty(self._tag_idx)
        except Exception as exc:
            try:
                import carb

                carb.log_warn(f"[myext.robot.geometric_newton] GeometricGpuFabricWriter.close() のタグ削除に失敗した: {exc}")
            except ImportError:
                print(f"[myext.robot.geometric_newton] 警告: GeometricGpuFabricWriter.close() のタグ削除に失敗した: {exc}")
        self._ancestor_body_indices = None
        self._rel_xforms = None
        self._parent_scales = None
        self._local_scales = None
        self._alloc_size = 0
