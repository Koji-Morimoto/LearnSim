"""カスタムコライダー Sublayer (`.usda` / `Sdf.Layer`) の取り付け・Mute/Unmute・取り外し管理。

元のロボット USD ファイル (Root Layer) を一切書き換えず、`GeometricLayer` の直下にカスタムコライダー用
Sublayer を挿入・切り替えする責務を `GeometricRobot` 本体から分離したモジュール。
"""

from __future__ import annotations

import os
from typing import Callable, get_args

from pxr import Sdf, Usd

from ..usd.layer import GeometricLayer, LayerTarget

__all__ = ["ColliderSublayerManager"]


class ColliderSublayerManager:
    """ロボット 1 台に紐づくカスタムコライダー Sublayer 群のライフサイクルを管理する。"""

    def __init__(self, stage: Usd.Stage, geom_layer: GeometricLayer, on_reload: Callable[[], object]) -> None:
        self._stage = stage
        self._geom_layer = geom_layer
        self._on_reload = on_reload
        self._layers: list[tuple[str, LayerTarget]] = []

    @property
    def layer_identifiers(self) -> list[str]:
        """現在取り付けているカスタムコライダー Sublayer の識別子 (`Sdf.Layer.identifier`) 一覧。"""
        return [ident for ident, _ in self._layers]

    def _host_layer(self, target: LayerTarget) -> Sdf.Layer:
        if target not in get_args(LayerTarget):
            raise ValueError(f"target は {get_args(LayerTarget)} のどれか: {target!r}")
        return self._stage.GetSessionLayer() if target == "session" else self._stage.GetRootLayer()

    def _resolve_id(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, *, must_open: bool) -> str:
        if isinstance(layer_or_path, Sdf.Layer):
            return layer_or_path.identifier
        raw = os.fspath(layer_or_path)
        for ident, _ in self._layers:
            if ident == raw:
                return ident
        found = Sdf.Layer.Find(raw)
        if found is not None:
            return found.identifier
        if must_open:
            opened = Sdf.Layer.FindOrOpen(raw)
            if opened is None:
                raise FileNotFoundError(f"コライダー Sublayer を開けない: {raw!r}")
            return opened.identifier
        norm_raw = os.path.normcase(os.path.abspath(raw))
        for ident, _ in self._layers:
            if not ident.startswith("anon:") and os.path.normcase(os.path.abspath(ident)) == norm_raw:
                return ident
        return raw

    @staticmethod
    def _find_entry(host: Sdf.Layer, ident: str) -> str | None:
        norm_ident = None if ident.startswith("anon:") else os.path.normcase(os.path.abspath(ident))
        for entry in host.subLayerPaths:
            if entry == ident:
                return entry
            resolved = Sdf.Layer.Find(entry)
            if resolved is not None and resolved.identifier == ident:
                return entry
            if norm_ident is not None and not entry.startswith("anon:"):
                if os.path.normcase(os.path.abspath(entry)) == norm_ident:
                    return entry
        return None

    def attach(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, *, target: LayerTarget = "session") -> str:
        """`GeometricLayer` の直下にカスタムコライダー Sublayer を差し込み、コライダーを再読込する。"""
        ident = self._resolve_id(layer_or_path, must_open=True)
        host = self._host_layer(target)
        if self._find_entry(host, ident) is None:
            sdf_geom = self._geom_layer.sdf_layer
            insert_idx = 0
            if sdf_geom is not None:
                sub_paths = list(host.subLayerPaths)
                if sdf_geom.identifier in sub_paths:
                    insert_idx = sub_paths.index(sdf_geom.identifier) + 1
            host.subLayerPaths.insert(insert_idx, ident)
        if self._stage.IsLayerMuted(ident):
            self._stage.UnmuteLayer(ident)
        if not any(i == ident for i, _ in self._layers):
            self._layers.append((ident, target))
        self._on_reload()
        return ident

    def set_enabled(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer, enabled: bool) -> None:
        """取り付け済みカスタムコライダー Sublayer を USD の Mute / Unmute で即座に切り替える。"""
        ident = self._resolve_id(layer_or_path, must_open=False)
        if enabled:
            self._stage.UnmuteLayer(ident)
        else:
            self._stage.MuteLayer(ident)
        self._on_reload()

    def detach(self, layer_or_path: str | os.PathLike[str] | Sdf.Layer | None = None) -> bool:
        """カスタムコライダー Sublayer を取り外す (`None` なら全件取り外す)。"""
        if layer_or_path is None:
            targets = list(self._layers)
        else:
            ident = self._resolve_id(layer_or_path, must_open=False)
            matched = [(i, t) for i, t in self._layers if i == ident]
            targets = matched if matched else [(ident, "session"), (ident, "root")]
        removed_any = False
        removed_ids: set[str] = set()
        for ident, target in targets:
            host = self._host_layer(target)
            entry = self._find_entry(host, ident)
            if entry is not None:
                host.subLayerPaths.remove(entry)
                removed_any = True
                removed_ids.add(ident)
            if self._stage.IsLayerMuted(ident):
                self._stage.UnmuteLayer(ident)
        if removed_ids:
            self._layers = [(i, t) for i, t in self._layers if i not in removed_ids]
        elif layer_or_path is None:
            self._layers.clear()
        if removed_any:
            self._on_reload()
        return removed_any
