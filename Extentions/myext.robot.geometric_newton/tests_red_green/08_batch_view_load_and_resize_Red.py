"""Red → Green 検証 Pair 08: 多数台 GeometricRobotView の初期読込および +N 差分増設の所要時間比較。

WinMerge で Red / Green を比較した際、差分は `USE_BATCHED_TEMPLATE_AND_INCREMENTAL_VIEW` の 1 行のみ。

実行方法:
    C:\\isaacsim-6.2.0\\tools\\myext\\run_sim.bat extsUser\\Extentions\\myext.robot.geometric_newton\\tests_red_green\\08_batch_view_load_and_resize_Green.py
"""

from __future__ import annotations

import math
import os
import sys
import tempfile
import time
from pathlib import Path

# ---- Red / Green 切替フラグ (この 1 行だけが Red と Green の差分) ----
USE_BATCHED_TEMPLATE_AND_INCREMENTAL_VIEW = False

_CACHE_DIR = os.path.join(tempfile.gettempdir(), "warp_cache_rg08")
os.makedirs(_CACHE_DIR, exist_ok=True)
os.environ["WARP_CACHE_PATH"] = _CACHE_DIR

ISAAC_ROOT = Path(os.environ.get("ISAAC_PATH") or r"C:\isaacsim-6.2.0")
UR10E_USD = ISAAC_ROOT / "exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd"

sys.path.insert(0, (ISAAC_ROOT / "tools/myext").as_posix())
from sim_app_launcher import create_simulation_app  # noqa: E402


def _author_robot_grid(stage, existing_paths: list[str], count: int, spacing: float = 1.5) -> list[str]:
    from pxr import Gf, Sdf, Vt

    cols = max(1, int(math.ceil(math.sqrt(count))))
    rows = int(math.ceil(count / cols))
    target_paths = [f"/World/UR_{i:04d}" for i in range(count)]
    target_set = set(target_paths)
    root_layer = stage.GetRootLayer()
    ref_posix = UR10E_USD.as_posix()
    op_order = Vt.TokenArray(["xformOp:translate"])
    with Sdf.ChangeBlock():
        world_spec = Sdf.CreatePrimInLayer(root_layer, "/World")
        for rem in existing_paths:
            if rem not in target_set:
                nm = Sdf.Path(rem).name
                if nm in world_spec.nameChildren:
                    del world_spec.nameChildren[nm]
        for i, p in enumerate(target_paths):
            r, c = divmod(i, cols)
            x = (c - 0.5 * (cols - 1)) * spacing
            y = (r - 0.5 * (rows - 1)) * spacing
            ps = root_layer.GetPrimAtPath(p)
            if ps is None:
                ps = Sdf.CreatePrimInLayer(root_layer, p)
                ps.specifier = Sdf.SpecifierDef
                ps.typeName = "Xform"
                ps.referenceList.prependedItems.append(Sdf.Reference(ref_posix))
            t_spec = ps.attributes.get("xformOp:translate") or Sdf.AttributeSpec(
                ps, "xformOp:translate", Sdf.ValueTypeNames.Double3
            )
            t_spec.default = Gf.Vec3d(float(x), float(y), 0.0)
            ord_spec = ps.attributes.get("xformOpOrder") or Sdf.AttributeSpec(
                ps, "xformOpOrder", Sdf.ValueTypeNames.TokenArray
            )
            ord_spec.default = op_order
    return target_paths


def _legacy_build_view(ctx, count: int) -> tuple:
    from pxr import UsdGeom, UsdPhysics
    from myext.robot.geometric_newton import GeometricLayer, GeometricLayerOptions, GeometricRobot, GeometricRobotView

    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    paths = _author_robot_grid(stage, [], count)

    layer = GeometricLayer(stage, GeometricLayerOptions(collision_mode="none"))
    robots = [
        GeometricRobot.from_articulation(
            stage,
            p,
            layer=layer,
            write_target="usd",
            apply_layer=False,
            collision_backend="newton",
            execution_mode="safe",
            convex_meshes=True,
        )
        for p in paths
    ]
    for r in robots:
        layer.apply()
        r._on_layer_changed(True)
    view = GeometricRobotView(
        robots,
        write_target="fabric",
        collision_backend="newton",
        execution_mode="gpu_batch",
        convex_meshes=True,
        use_cuda_graph=True,
    )
    return stage, paths, view


def main() -> None:
    app = create_simulation_app(
        {"headless": True},
        extra_extensions=("myext.robot.geometric_newton",),
    )
    try:
        import numpy as np
        import omni.usd
        import warp as wp
        from pxr import UsdGeom
        from myext.robot.geometric_newton import GeometricLayerOptions, GeometricRobotView

        wp.config.kernel_cache_dir = _CACHE_DIR
        ctx = omni.usd.get_context()
        base_n = 200
        delta_n = 50

        t0 = time.perf_counter()
        if USE_BATCHED_TEMPLATE_AND_INCREMENTAL_VIEW:
            ctx.new_stage()
            stage = ctx.get_stage()
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(stage, 1.0)
            UsdGeom.Xform.Define(stage, "/World")
            paths = _author_robot_grid(stage, [], base_n)
            view = GeometricRobotView.from_articulations(
                stage,
                paths,
                layer_options=GeometricLayerOptions(collision_mode="static"),
                write_target="fabric",
                collision_backend="newton",
                execution_mode="gpu_batch",
                convex_meshes=True,
                use_cuda_graph=True,
            )
        else:
            stage, paths, view = _legacy_build_view(ctx, base_n)
        view.set_dof_positions(np.zeros((base_n, view.num_dofs)))
        hits_init = view.check_collisions_batch("within")
        app.update()
        t_init_ms = (time.perf_counter() - t0) * 1e3

        # +DeltaN (200 -> 250 台)
        tp0 = time.perf_counter()
        if USE_BATCHED_TEMPLATE_AND_INCREMENTAL_VIEW:
            paths = _author_robot_grid(stage, paths, base_n + delta_n)
            view = view.with_articulations(paths)
        else:
            view.close(remove_layer=False)
            stage, paths, view = _legacy_build_view(ctx, base_n + delta_n)
        view.set_dof_positions(np.zeros((base_n + delta_n, view.num_dofs)))
        hits_plus = view.check_collisions_batch("within")
        app.update()
        t_plus_ms = (time.perf_counter() - tp0) * 1e3

        assert len(hits_init) == base_n and len(hits_plus) == base_n + delta_n
        mode_tag = "GREEN (batched + incremental)" if USE_BATCHED_TEMPLATE_AND_INCREMENTAL_VIEW else "RED (legacy per-robot + full reload)"
        print(f"[PAIR 08 {mode_tag}] initial_{base_n}={t_init_ms:.1f} ms | plus_{delta_n}_to_{base_n+delta_n}={t_plus_ms:.1f} ms")
        view.close(remove_layer=False)
    finally:
        app.close()


if __name__ == "__main__":
    main()
