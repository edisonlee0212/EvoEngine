"""Build EvoEngine, assemble the shared project, and regenerate both July fields."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import venv

HERE = Path(__file__).absolute().parent
ROOT = HERE.parents[1]


def run(*command, cwd=ROOT):
    subprocess.run([str(arg) for arg in command], cwd=cwd, check=True)


def build_runtime(cache, jobs):
    toolkit = os.environ.get("CUDA_PATH")
    if not toolkit or not (Path(toolkit) / "bin/nvcc.exe").is_file():
        raise RuntimeError("Install the NVIDIA CUDA Toolkit with Visual Studio integration and set CUDA_PATH.")
    run("git", "-c", "core.longpaths=true", "submodule", "update", "--init", "--depth", "1",
        "--jobs", jobs, "--", "Extern/3rdParty")
    # Slang's compiler needs this subset of its own pinned dependencies.
    dependencies = ("cmark", "fast_float", "glslang", "lua", "lz4", "miniz", "spirv-headers",
                    "spirv-tools", "unordered_dense", "vulkan")
    run("git", "-C", ROOT / "Extern/3rdParty/slang/slang", "-c", "core.longpaths=true", "submodule",
        "update", "--init", "--depth", "1", "--jobs", jobs, "--", *("external/" + dep for dep in dependencies))
    build = cache / "build"
    install = cache / "install"
    enabled = ("CudaModule_SERVICE", "BillboardClouds_PACKAGE", "EcoSysLab_PACKAGE", "DatasetGeneration_PACKAGE",
               "DigitalAgriculture_PACKAGE", "LSystem_PACKAGE")
    disabled = ("PhysXPhysics_SERVICE", "Gpr_PACKAGE", "LogGrading_PACKAGE", "LogScanning_PACKAGE",
                "MeshRepair_PACKAGE", "TextureBaking_PACKAGE", "Universe_PACKAGE")
    # The pinned zlib moves its tracked configuration header aside in out-of-source builds.
    # Keep that behavior during compilation, then restore the caller's original bytes.
    header = ROOT / "Extern/3rdParty/zlib/zlib/zconf.h"
    original = header.read_bytes() if header.is_file() else None
    try:
        run("cmake", "-S", ROOT, "-B", build, "-G", "Visual Studio 18 2026", "-A", "x64", "-T", "host=x64",
            f"-DCMAKE_INSTALL_PREFIX={install.as_posix()}", "-DCMAKE_BUILD_TYPE=Release", "-DBUILD_TESTING=OFF", "-DEVOENGINE_INSTALL_PDBS=OFF",
            f"-DPython_EXECUTABLE={Path(sys.executable).as_posix()}", f"-DCUDA_TOOLKIT_ROOT_DIR={Path(toolkit).as_posix()}",
            *(f"-DEVOENGINE_ENABLE_{feature}=ON" for feature in enabled),
            *(f"-DEVOENGINE_ENABLE_{feature}=OFF" for feature in disabled),
            "-DEvoEngine_App-EvoEngineEditor=OFF", "-DEvoEngine_App-EvoEngineLauncher=OFF",
            "-DEvoEngine_App-DigitalAgricultureApp=ON", "-DPythonBinding-PyDigitalAgriculture=ON",
            "-DPythonBinding-PyEcoSysLab=OFF", "-DPythonBinding-PyEvoEngine=OFF")
        run("cmake", "--build", build, "--config", "RelWithDebInfo", "--target", "PyDigitalAgriculture",
            "DigitalAgricultureApp", "--parallel", jobs)
        run("cmake", "--install", build, "--config", "RelWithDebInfo", "--prefix", install)
    finally:
        moved = header.with_name("zconf.h.included")
        if original is not None and not header.exists() and moved.is_file() and moved.read_bytes() == original:
            with header.open("xb") as restored:
                restored.write(original)
    return install / "python"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "out/july-fields", help="Directory for completed field runs")
    parser.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1), help="Maximum parallel build jobs")
    parser.add_argument("--require-exact-images", action="store_true", help="Fail if any PNG differs from the reference GPU")
    args = parser.parse_args()
    if sys.platform != "win32" or sys.version_info[:2] != (3, 14) or sys.maxsize <= 2**32:
        parser.error("Use 64-bit CPython 3.14 on Windows.")
    if args.jobs < 1:
        parser.error("--jobs must be at least 1")
    for tool in ("git", "cmake"):
        if not shutil.which(tool):
            parser.error(f"Install {tool} and add it to PATH.")
    run("git", "lfs", "version")
    cache = ROOT / "out/july-cache"
    cache.mkdir(parents=True, exist_ok=True)
    # The build, venv and sparse Git cache are shared across runs from this checkout.
    import msvcrt
    with (cache / "running.lock").open("a+b") as lock:
        lock.seek(0)
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError as error:
            raise RuntimeError("Another July field run is using this checkout.") from error
        py = cache / "venv/Scripts/python.exe"
        if not py.exists():
            venv.EnvBuilder(with_pip=True).create(py.parents[1])
        run(py, "-m", "pip", "install", "--disable-pip-version-check", "--only-binary=:all:", "-r", HERE / "requirements.txt")
        runtime = build_runtime(cache, args.jobs)
        destination = args.output.absolute()
        destination.mkdir(parents=True, exist_ok=True)
        current = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=destination))
        run(py, "-u", HERE / "prepare_assets.py", cache / "shared", current / "project")
        reports = {}
        for field in ("upper", "lower"):
            print(f"Growing {field} field. Engine log: {current / (field + '.log')}", flush=True)
            with (current / (field + ".log")).open("w", encoding="utf-8") as log:
                result = subprocess.run([str(py), "-u", str(HERE / "render_field.py"), str(runtime), str(current), field],
                                        stdout=log, stderr=subprocess.STDOUT)
            if result.returncode:
                raise RuntimeError(f"{field} worker exited with {result.returncode}. See {current / (field + '.log')}")
            report = json.loads((current / field / "verification.json").read_text())
            reports[field] = report
            identical = all(image["matches_reference"] for image in report["images"].values())
            print(f"{field}: {report['plants']} plants, {report['triangles']:,} triangles. Reference PNG match: {identical}.")
            if args.require_exact_images and not identical:
                raise RuntimeError(f"{field} PNG differs from the reference. See {current / field / 'verification.json'}")
        revision = subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()
        summary = dict(engine_commit=revision, asset_commit=json.loads((current / "recipe.json").read_text())["asset_commit"],
                       fields=reports)
        (current / "verification.json").write_text(json.dumps(summary, indent=2) + "\n")
        pointer = destination / (current.name + ".tmp")
        pointer.write_text(current.name + "\n")
        pointer.replace(destination / "latest.txt")
        print(f"Both July fields are ready in {current}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
