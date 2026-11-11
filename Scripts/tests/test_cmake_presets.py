from __future__ import annotations

import argparse
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cmake_presets import (
    ALT_PRESET,
    DEFAULT_PRESET,
    add_preset_arguments,
    build_dir_for_preset,
    configure_preset,
    install_dir_for_preset,
    load_cmake_presets,
)

REPO_ROOT = Path(__file__).resolve().parents[2]


class CMakePresetsTest(unittest.TestCase):
    def test_repo_presets_resolve_to_sibling_dirs(self) -> None:
        presets = load_cmake_presets(REPO_ROOT)
        for name in (DEFAULT_PRESET, ALT_PRESET):
            self.assertEqual(build_dir_for_preset(REPO_ROOT, presets, name), (REPO_ROOT / "out/build" / name).resolve())
            self.assertEqual(
                install_dir_for_preset(REPO_ROOT, presets, name), (REPO_ROOT / "out/install" / name).resolve()
            )

    def test_inheritance_precedence(self) -> None:
        presets = {
            "configurePresets": [
                {"name": "a", "binaryDir": "a", "cacheVariables": {"X": "a", "Y": "a"}},
                {"name": "b", "binaryDir": "b", "generator": "g", "cacheVariables": {"X": "b", "Z": "b"}},
                {"name": "child", "inherits": ["a", "b"], "cacheVariables": {"Y": "child"}},
            ]
        }
        resolved = configure_preset(presets, "child")
        self.assertEqual(resolved["binaryDir"], "a")
        self.assertEqual(resolved["generator"], "g")
        self.assertEqual(resolved["cacheVariables"], {"X": "a", "Y": "child", "Z": "b"})

    def test_alt_flag_selects_alt_preset(self) -> None:
        parser = argparse.ArgumentParser()
        add_preset_arguments(parser)
        self.assertEqual(parser.parse_args([]).preset, DEFAULT_PRESET)
        self.assertEqual(parser.parse_args(["--alt"]).preset, ALT_PRESET)
        self.assertEqual(parser.parse_args(["--preset", "custom"]).preset, "custom")


if __name__ == "__main__":
    unittest.main()
