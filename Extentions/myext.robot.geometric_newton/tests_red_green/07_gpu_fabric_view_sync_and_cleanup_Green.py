"""Red/Green 実測検証 07 (GREEN): GPU Fabric の localMatrix 保持・タグ削除・GeometricRobotView の 1F 戻り抑止を実測検証。

WinMerge で `07_gpu_fabric_view_sync_and_cleanup_Red.py` と比較すると、差分は `USE_FIXED_BEHAVIOR` のみです。
- RED (`False`):
  1. `omni:fabric:localMatrix` を実際に `RemoveProperty` で消すと、外部の `get_local_xform` 読み取りや子追従との整合が崩れること
  2. 誤った `RemoveAttribute(tag)` を呼ぶと例外が起きてタグ属性が全リンクにリークすること
  3. `GeometricRobotView` で `_usd_sync_pending` が無いと、`layer.apply()` / `flush_to_usd()` 直後の frame +1 で 1 フレーム戻りが起きること
- GREEN (`True`):
  1. `omni:fabric:localMatrix` を残したまま `worldMatrix` へ書き込み、リンク・子 `visual`・`get_local_xform` のすべてが整合すること
  2. 正しい `RemoveProperty(tag)` により `close()` 後のリークタグが 0 件になること
  3. `GeometricRobotView` に `_usd_sync_pending` を導入することで、初期化直後・`flush_to_usd()` 直後とも全フレーム `0.000000 m` になること

実行方法:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\tests_red_green\\07_gpu_fabric_view_sync_and_cleanup_Green.py --headless
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"

# === WinMerge 差分ポイント (Red=False / Green=True) ===
USE_FIXED_BEHAVIOR = True
# ======================================================


def _setup_ur10e_stage(num_robots: int = 2):
    import omni.usd
    from pxr import Gf, UsdGeom, UsdPhysics

    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(9.81)
    paths: list[str] = []
    for i in range(num_robots):
        p = f"/World/UR_{i}"
        prim = stage.DefinePrim(p, "Xform")
        prim.GetReferences().AddReference(UR10E_USD.as_posix())
        UsdGeom.Xformable(prim).ClearXformOpOrder()
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(0.0, i * 2.0, 0.0))
        paths.append(p)
    return stage, paths


def _read_fabric_world(rt_stage, path: str):
    import numpy as np
    import usdrt

    p = rt_stage.GetPrimAtPath(usdrt.Sdf.Path(path))
    if not p.IsValid() or not p.HasAttribute("omni:fabric:worldMatrix"):
        return np.full((4, 4), np.nan)
    return np.array(p.GetAttribute("omni:fabric:worldMatrix").Get(), dtype=float).reshape(4, 4).T


def main() -> None:
    sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
    from sim_app_launcher import create_simulation_app

    app = create_simulation_app(
        {"headless": True},
        extra_extensions=("myext.robot.geometric_newton",),
    )
    try:
        import numpy as np
        import usdrt
        from pxr import UsdUtils
        from myext.robot.geometric_newton import GeometricRobotView

        stage, paths = _setup_ur10e_stage(num_robots=2)
        for _ in range(4):
            app.update()
        stage_id = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
        rt_stage = usdrt.Usd.Stage.Attach(stage_id)
        hier = usdrt.hierarchy.IFabricHierarchy().get_fabric_hierarchy(
            rt_stage.GetFabricId(), rt_stage.GetStageIdAsStageId()
        )

        view = GeometricRobotView.from_articulations(
            stage,
            paths,
            write_target="fabric",
            collision_backend="newton",
            execution_mode="gpu_batch",
        )
        if not USE_FIXED_BEHAVIOR:
            # 旧挙動 (RED) の再現: _usd_sync_pending 無効化 + 旧 OmniHydra API SetWorldXformFromUsd() 呼び出し
            if hasattr(view, "_usd_sync_pending"):
                view._usd_sync_pending = False
            for p in view._prim_paths:
                rp = rt_stage.GetPrimAtPath(usdrt.Sdf.Path(p))
                if rp.IsValid():
                    usdrt.Rt.Xformable(rp).SetWorldXformFromUsd()

        q1 = np.array([0.0, -np.pi / 2, 0.0, -np.pi / 2, 0.0, 0.0])
        q2 = np.array([1.2, -0.7, 1.5, -1.1, 0.8, -0.5])
        q3 = np.array([-0.8, -1.3, 0.9, -0.6, -1.0, 0.4])

        def measure_max_err() -> float:
            exp = view.get_link_world_matrices()[:, view._prim_link_indices].reshape(-1, 4, 4)
            return max(
                float(np.linalg.norm(_read_fabric_world(rt_stage, p)[:3, 3] - exp[i, :3, 3]))
                for i, p in enumerate(view._prim_paths)
            )

        # ------------------------------------------------------------------
        # Check 1: 初期化直後の 1F 戻り
        # ------------------------------------------------------------------
        view.set_dof_positions(np.stack([q1, q2]))
        init_errs = [measure_max_err()]
        for _ in range(3):
            app.update()
            init_errs.append(measure_max_err())

        # ------------------------------------------------------------------
        # Check 2: flush_to_usd() 直後に別姿勢へ移動したときの 1F 戻り
        # ------------------------------------------------------------------
        view.flush_to_usd()
        if not USE_FIXED_BEHAVIOR and hasattr(view, "_usd_sync_pending"):
            view._usd_sync_pending = False
        view.set_dof_positions(np.stack([q2, q3]))
        flush_errs = [measure_max_err()]
        for _ in range(3):
            app.update()
            flush_errs.append(measure_max_err())

        # ------------------------------------------------------------------
        # Check 3: omni:fabric:localMatrix の保持と get_local_xform() の整合
        # ------------------------------------------------------------------
        gpu_writer = view._gpu_fabric()
        assert gpu_writer is not None
        tag_attr = gpu_writer._tag_idx
        link_paths = list(view._prim_paths)

        if not USE_FIXED_BEHAVIOR:
            # RED 側: 本当に RemoveProperty("omni:fabric:localMatrix") を実行した場合の影響を確認
            for p in link_paths:
                rp = rt_stage.GetPrimAtPath(usdrt.Sdf.Path(p))
                if rp.IsValid() and rp.HasAttribute("omni:fabric:localMatrix"):
                    rp.RemoveProperty("omni:fabric:localMatrix")
            view.set_dof_positions(np.stack([q3, q1]))
            app.update()

        local_missing = sum(
            not rt_stage.GetPrimAtPath(usdrt.Sdf.Path(p)).HasAttribute("omni:fabric:localMatrix")
            for p in link_paths
        )
        # get_local_xform() が非単位/最新姿勢を返せるか確認 (wrist_3_link の位置成分)
        wrist_path = [p for p in link_paths if p.endswith("wrist_3_link")][0]
        local_mat = np.array(hier.get_local_xform(usdrt.Sdf.Path(wrist_path)), dtype=float).reshape(4, 4).T
        local_is_identity = bool(np.allclose(local_mat, np.eye(4), atol=1e-6))

        # ------------------------------------------------------------------
        # Check 4: close() 後のタグ属性リーク確認
        # ------------------------------------------------------------------
        if not USE_FIXED_BEHAVIOR:
            # RED 側: 旧コードと同じ誤った RemoveAttribute 呼び出しを再現
            tag_remove_raised = False
            for p in link_paths:
                rp = rt_stage.GetPrimAtPath(usdrt.Sdf.Path(p))
                try:
                    rp.RemoveAttribute(tag_attr)
                except Exception:
                    tag_remove_raised = True
            leaked_tags = sum(
                rt_stage.GetPrimAtPath(usdrt.Sdf.Path(p)).HasAttribute(tag_attr) for p in link_paths
            )
            view.close()
        else:
            tag_remove_raised = False
            view.close()
            leaked_tags = sum(
                rt_stage.GetPrimAtPath(usdrt.Sdf.Path(p)).HasAttribute(tag_attr) for p in link_paths
            )

        print("\n=== SUMMARY ===")
        print(f"USE_FIXED_BEHAVIOR = {USE_FIXED_BEHAVIOR}")
        print(f"Check 1 (init  f0..f3 max_err) : {[round(x, 6) for x in init_errs]} m  (peak={max(init_errs):.6f} m)")
        print(f"Check 2 (flush f0..f3 max_err) : {[round(x, 6) for x in flush_errs]} m  (peak={max(flush_errs):.6f} m)")
        print(f"Check 3 (localMatrix missing)  : {local_missing}/{len(link_paths)}  (wrist get_local_xform==eye: {local_is_identity})")
        print(f"Check 4 (tag leak after close) : {leaked_tags}/{len(link_paths)}  (RemoveAttribute raised: {tag_remove_raised})")
    finally:
        app.close()


if __name__ == "__main__":
    main()
