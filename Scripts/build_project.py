#!/usr/bin/env python3
"""Generate the EvoEngine Visual Studio solution with CMake presets."""

from __future__ import annotations

import argparse
import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

from cmake_presets import add_preset_arguments, build_dir_for_preset, load_cmake_presets
from vcpkg_utils import (
    prepare_build_dir_for_toolchain,
    resolve_optional_cgal_vcpkg,
    vcpkg_toolchain_file,
)


def repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def format_command(command: list[str]) -> str:
    if os.name == "nt":
        return subprocess.list2cmdline(command)
    return shlex.join(command)


def run_step(name: str, command: list[str]) -> None:
    print(f"\n==> {name}", flush=True)
    print(format_command(command), flush=True)
    completed = subprocess.run(command, cwd=repo_root())
    if completed.returncode != 0:
        raise SystemExit(completed.returncode)


def clean_build_dir(root: Path, build_dir: Path) -> None:
    if not build_dir.exists():
        return

    allowed_root = (root / "out" / "build").resolve()
    try:
        build_dir.resolve().relative_to(allowed_root)
    except ValueError:
        raise SystemExit(
            f"Refusing to clean build directory outside {allowed_root}: {build_dir}"
        )

    print(f"Cleaning {build_dir}")
    shutil.rmtree(build_dir)


def find_solution_file(build_dir: Path) -> Path | None:
    solutions = sorted(build_dir.glob("*.sln"))
    if solutions:
        return solutions[0]
    modern_solutions = sorted(build_dir.glob("*.slnx"))
    if modern_solutions:
        return modern_solutions[0]
    return None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate the EvoEngine Visual Studio solution without building binaries."
    )
    add_preset_arguments(parser)
    parser.add_argument(
        "--clean",
        action="store_true",
        help="Delete the preset build directory before configuring.",
    )
    parser.add_argument(
        "--cmake-arg",
        action="append",
        default=[],
        help="Extra argument passed to CMake configure. May be repeated.",
    )
    parser.add_argument("--verbose", action="store_true", help="Pass verbose logging to CMake.")
    return parser.parse_args()


def main() -> int:
    if os.name != "nt":
        print(
            "Scripts/build_project.py targets Windows Visual Studio presets. "
            "Use direct CMake commands on non-Windows platforms.",
            file=sys.stderr,
        )
        return 1

    args = parse_args()
    root = repo_root()
    build_dir = build_dir_for_preset(root, load_cmake_presets(root), args.preset)

    if args.clean:
        clean_build_dir(root, build_dir)

    # Only inject vcpkg when CGAL is present; otherwise configure unchanged and CMake warns as before.
    vcpkg_root, vcpkg_configure_args = resolve_optional_cgal_vcpkg()
    if vcpkg_root is not None:
        os.environ.setdefault("VCPKG_ROOT", str(vcpkg_root))
        if prepare_build_dir_for_toolchain(build_dir, vcpkg_toolchain_file(vcpkg_root)):
            print("Removed stale CMakeCache.txt so CMAKE_TOOLCHAIN_FILE can switch to vcpkg.", flush=True)

    command = ["cmake", "--preset", args.preset, "-DBUILD_TESTING=ON", *vcpkg_configure_args]
    if args.verbose:
        command.append("--log-level=VERBOSE")
    command.extend(args.cmake_arg)
    run_step("Configure Visual Studio project", command)

    solution_path = find_solution_file(build_dir)
    if solution_path is None:
        print(f"\nVisual Studio solution: {build_dir / 'EvoEngine.sln'}")
        print("Warning: expected solution file was not found.", file=sys.stderr)
        return 1
    print(f"\nVisual Studio solution: {solution_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
