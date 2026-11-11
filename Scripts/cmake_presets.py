"""Resolve CMakePresets.json configure presets (inheritance and path macros) for helper scripts."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

DEFAULT_PRESET = "vs2026-x64"
ALT_PRESET = "vs2026-x64-alt"


def load_cmake_presets(root: Path) -> dict[str, Any]:
    presets_path = root / "CMakePresets.json"
    if not presets_path.exists():
        raise SystemExit(f"Missing CMakePresets.json: {presets_path}")
    return json.loads(presets_path.read_text(encoding="utf-8"))


def configure_preset(presets: dict[str, Any], name: str) -> dict[str, Any]:
    """Return the preset with inherited fields merged in (own fields win, then earlier parents)."""
    by_name = {preset.get("name"): preset for preset in presets.get("configurePresets", [])}
    if name not in by_name:
        raise SystemExit(f"Configure preset not found: {name}")
    preset = by_name[name]
    parents = preset.get("inherits", [])
    resolved: dict[str, Any] = {}
    for parent in reversed([parents] if isinstance(parents, str) else parents):
        inherited = configure_preset(presets, parent)
        cache_variables = {**resolved.get("cacheVariables", {}), **inherited["cacheVariables"]}
        resolved.update(inherited)
        resolved["cacheVariables"] = cache_variables
    cache_variables = {**resolved.get("cacheVariables", {}), **preset.get("cacheVariables", {})}
    resolved.update(preset)
    resolved["cacheVariables"] = cache_variables
    return resolved


def expand_preset_path(value: str, root: Path, preset_name: str) -> Path:
    path = Path(value.replace("${sourceDir}", str(root)).replace("${presetName}", preset_name))
    return (path if path.is_absolute() else root / path).resolve()


def build_dir_for_preset(root: Path, presets: dict[str, Any], preset_name: str) -> Path:
    binary_dir = configure_preset(presets, preset_name).get("binaryDir")
    if not binary_dir:
        raise SystemExit(f"Configure preset '{preset_name}' does not define binaryDir.")
    return expand_preset_path(binary_dir, root, preset_name)


def install_dir_for_preset(root: Path, presets: dict[str, Any], preset_name: str) -> Path:
    preset = configure_preset(presets, preset_name)
    install_dir = preset.get("installDir") or preset["cacheVariables"].get("CMAKE_INSTALL_PREFIX")
    if not install_dir:
        raise SystemExit(f"Configure preset '{preset_name}' does not define installDir.")
    return expand_preset_path(install_dir, root, preset_name)


def add_preset_arguments(parser: Any) -> None:
    parser.add_argument(
        "--preset",
        default=DEFAULT_PRESET,
        help=f"CMake configure preset to use. Defaults to {DEFAULT_PRESET}.",
    )
    parser.add_argument(
        "--alt",
        dest="preset",
        action="store_const",
        const=ALT_PRESET,
        help=(
            f"Shorthand for --preset {ALT_PRESET}: sibling build/install dirs, so you can build while "
            f"binaries from {DEFAULT_PRESET} are running."
        ),
    )
