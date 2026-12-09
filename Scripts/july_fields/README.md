# Regenerate the two July sorghum fields

From a Windows terminal, run this in a short writable directory such as C:\src.

```bat
cmd /d /c "git clone --depth 1 --branch codex/sorghum-july-fields https://github.com/edisonlee0212/EvoEngine.git JulySorghum && JulySorghum\Regenerate-July-Fields.cmd"
```

In an existing checkout of this branch, run `.\Regenerate-July-Fields.cmd`. The first run fetches the pinned source and shared assets, builds and installs the Windows engine, and creates an isolated Python environment. Later runs reuse the build and download caches. Each run writes a new result directory. Use `--jobs 4` to reduce parallel compilation on a smaller machine.

## Windows prerequisites

Use 64-bit CPython 3.14 with the Windows `py` launcher, Git for Windows with Git LFS, CMake with the Visual Studio 18 2026 generator, Visual Studio 2026 with Desktop development with C++ and a Windows SDK, the Vulkan SDK, and the NVIDIA CUDA Toolkit with Visual Studio integration. The reference machine uses CUDA 13.2, a Vulkan 1.4 SDK, and a GeForce RTX 5090. The renderer needs an NVIDIA GPU and driver supporting CUDA, OptiX and the engine's Vulkan features. Before running, sign in to Git for Windows with a GitHub account that can read the private Penanito/EvoEngine_SorghumProject repository. The first run needs internet access to GitHub, GitLab and PyPI. The build requires substantially more disk space than the field project.

## Files produced

The command prints the completed directory under `out/july-fields`, and `latest.txt` contains its name.

- `project/field.eveproj` and its Assets directory contain the shared project. In that project, `GeneratedAssets/Scenes/July_upper_planting.evescene` and `July_lower_planting.evescene` store the planted layouts with their descriptors and seeds.
- `upper/field.png` and `lower/field.png` are the mature overhead views. The upper directory also contains BTx623 and Pawaga close-ups. Each field has a per-plant state file and a verification report.
- `verification.json` records both fields, the engine and asset revisions, the geometry checks, and whether each saved PNG matches the reference SHA-256. Both fields use seed 11731, with 26 plants in each of 17 rows.

The script checks plant positions, seeds, leaf counts, leaf direction and bend measurements, triangle counts, and texture availability. PNG bytes may differ with a different GPU or driver. Pass `--require-exact-images` to require the reference image hashes as well.

## Shared assets

The generator reads the Sorghum submodule URL and pinned revision from this checkout. Its sparse Git LFS download contains the shared ground, equipment, textures and metadata listed in `shared-files.txt`. The private asset revision supplies the fitted scene, cultivar files and render recipe under Handoffs/JulyFields. The recipe rebuilds both edited color textures and checks their hashes. The original field photographs, earlier experiment folders and a preinstalled copy of EvoEngine are unnecessary.

The field uses the original PARBAR scene and July cultivar descriptors from [the BTx623 and Pawaga field project](https://github.com/laporpe/btx_pawaga_sphere_orbit/tree/2e4d72a44d6304098b3c5f559b5604cfcb2b849b) and the shared meshes and textures from [the pinned Sorghum asset project](https://github.com/Penanito/EvoEngine_SorghumProject/tree/8eaf70346399a87c1c254da80f957939ef5b6b5d).
