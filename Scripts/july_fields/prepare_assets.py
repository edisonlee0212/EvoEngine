"""Fetch the pinned subset of the shared project and assemble a new field project."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

from textures import rebuild

HERE = Path(__file__).absolute().parent
ROOT = HERE.parents[1]
SUBMODULE = "Resources/DigitalAgricultureProject"
HANDOFF = "Handoffs/JulyFields"


def git(directory, *args, **kwargs):
    return subprocess.run(["git", "-C", str(directory), *args], check=True, text=True, **kwargs)


def source_path(path):
    return "test_lsystem_sorghum.eveproj" if path == "field.eveproj" else path


def prepare(shared, project):
    pin = git(ROOT, "rev-parse", "HEAD:" + SUBMODULE, capture_output=True).stdout.strip()
    url = git(ROOT, "config", "-f", ".gitmodules", "--get", f"submodule.{SUBMODULE}.url", capture_output=True).stdout.strip()
    shared.mkdir(parents=True, exist_ok=True)
    if not (shared / ".git").exists():
        git(shared, "init", "--quiet")
    git(shared, "config", "remote.origin.url", url)
    git(shared, "config", "remote.origin.promisor", "true")
    git(shared, "config", "remote.origin.partialclonefilter", "blob:none")
    if subprocess.run(["git", "-C", str(shared), "cat-file", "-e", pin + "^{commit}"],
                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode:
        git(shared, "fetch", "--no-tags", "--depth=1", "--filter=blob:none", "origin", pin)
    files = git(shared, "show", f"{pin}:{HANDOFF}/shared-files.txt", capture_output=True).stdout.splitlines()
    paths = [source_path(rel) for rel in files]
    skip_smudge = dict(os.environ, GIT_LFS_SKIP_SMUDGE="1")
    git(shared, "sparse-checkout", "set", "--no-cone", "--stdin",
        input=f"/{HANDOFF}/**\n" + "".join("/" + name + "\n" for name in paths), env=skip_smudge)
    git(shared, "checkout", "--detach", pin, env=skip_smudge)
    git(shared, "lfs", "pull", "--include=" + ",".join(paths), "--exclude=", "origin")
    recipe = json.loads((shared / HANDOFF / "recipe.json").read_text())
    recipe["asset_commit"] = pin
    for rel in files:
        if rel in recipe["textures"]:
            continue
        source = shared / source_path(rel)
        target = project / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)
    shutil.copytree(shared / HANDOFF / "overlay", project, dirs_exist_ok=True)
    rebuild(shared, project, recipe)
    for rel, expected in recipe["textures"].items():
        if hashlib.sha256((project / rel).read_bytes()).hexdigest() != expected:
            raise RuntimeError(f"Rebuilt texture differs from July reference: {rel}")
    (project.parent / "recipe.json").write_text(json.dumps(recipe, indent=2) + "\n")
    print(f"Prepared {project} from shared asset commit {pin[:12]}", flush=True)


if __name__ == "__main__":
    prepare(Path(sys.argv[1]), Path(sys.argv[2]))
