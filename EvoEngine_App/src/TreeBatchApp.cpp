#include <Application.hpp>

#include "AppBootstrap.hpp"
#include "AssetManager.hpp"
#include "PackageManager.hpp"
#include "PathUtils.hpp"
#include "ProjectManager.hpp"
#include "Scene.hpp"

#include <filesystem>
#include <iostream>
#include <string>

using namespace evo_engine;

namespace {
std::filesystem::path ResolveDefaultProjectPath() {
  auto resource_folder_path = path_utils::FindAncestorChildPath("Resources", std::filesystem::current_path(), 8);
  if (resource_folder_path.empty()) {
    resource_folder_path = path_utils::NormalizeAbsolutePath("Resources");
  }
  return std::filesystem::absolute(resource_folder_path / "EcoSysLabProject" / "test.eveproj");
}

std::filesystem::path ResolveProjectPathFromArgs(const int argc, char** argv) {
  for (int i = 1; i + 1 < argc; ++i) {
    if (std::string(argv[i] ? argv[i] : "") == "--project") {
      return std::filesystem::absolute(argv[i + 1]);
    }
  }
  return ResolveDefaultProjectPath();
}

bool WantsHelpOnly(const int argc, char** argv) {
  if (argc <= 1) {
    return true;
  }
  if (argc == 2) {
    const std::string arg = argv[1] ? argv[1] : "";
    return arg == "--help" || arg == "-h";
  }
  return false;
}

/// Keep in sync with EcoSysLab PrintUsage() in TreeBatchAppMain.cpp.
void PrintUsage() {
  std::cerr
      << "Usage: TreeBatchApp <options>\n"
      << "  Headless EcoSysLab batch: grow trees, Kinetic Voronoi mesh, export OBJs (optionally N jobs in parallel).\n"
      << "  With no arguments (or --help): print this message and exit; nothing is grown or meshed.\n"
      << "\n"
      << "Modes (growth sampling)\n"
      << "  Default (production) — used unless --test is set:\n"
      << "    years               random in [2, 8]   (or --years / --years-min/max)\n"
      << "    end_node_strands    random in [4, 100] (or --end-node-strands / -min/max)\n"
      << "    max_strands         not enforced\n"
      << "  --test — caps for quick smoke runs (overrides the ranges above unless fixed on CLI):\n"
      << "    years               random in [0.5, 2]  (fixed --years clamped to <= 2)\n"
      << "    end_node_strands    random in [4, 40]\n"
      << "    max_strands         1000 after BuildStrandModel (fail job if exceeded)\n"
      << "\n"
      << "Shared defaults (both modes unless overridden)\n"
      << "  --count 1\n"
      << "  --seed               random_device if omitted\n"
      << "  --project            Resources/EcoSysLabProject/test.eveproj\n"
      << "  --out                <project>/Metadata/batch_jobs/<timestamp>/\n"
      << "  --descriptor-dir     TreeDescriptors/Basic  (random *.tree, skip RootSystem*)\n"
      << "  segment length      min 0.005 / max 0.01\n"
      << "  --meshing kinetic    --mesh-workers 4  --job-processes 0\n"
      << "  meshing cutoffs     alpha 10 / branch-alpha 10 / look-ahead 0 / spline-tension 1\n"
      << "  OBJ export          on: bark.obj, full_combined.obj, full_by_segment.obj\n"
      << "\n"
      << "Options\n"
      << "  --project <eveproj>  --count N  --out <dir>  --seed <u32>  --test\n"
      << "  --descriptor <path>  --descriptor-dir <dir>\n"
      << "  --years <f> | --years-min/--years-max\n"
      << "  --end-node-strands <n> | --end-node-strands-min/--max  (min >= 4)\n"
      << "  --max-strands <n>    (meaningful with --test; default 1000 in test mode)\n"
      << "  --alpha-cutoff --branch-alpha-cutoff --look-ahead --start --spline-tension\n"
      << "  --bark-smooth-iterations --bark-smooth-strength [--no-]bark-smooth-lock-boundary\n"
      << "  [--no-]bark-smooth-uvs [--bark-subdivide] [--no-]collect-meshing-statistics\n"
      << "  --start <section>      (kinetic bootstrap section index; default 0, same as kinDS-demo --start)\n"
      << "  --debug-svg            (kinDS visual-debug SVGs under <job>/debug_svg/)\n"
      << "  --check-intersections  (unique Delaunay-Voronoi segment errors -> <job>/intersection_errors.csv)\n"
      << "  --incremental-meshes   (Combined OBJ after each section under <job>/incremental_meshes/)\n"
      << "  --no-parallelize-branches  (serial kinetic schedule after a runtime-branch cut; default is parallel)\n"
      << "  --recompute-segment-pairs  (rebuild physics segment pairs from mesh adjacency; lateral pairs beyond the\n"
      << "                              per-segment slot limit are pruned by smallest contact area)\n"
      << "  --mesh-workers N  --export-obj / --no-export-obj\n"
      << "  --job-processes N    (run up to N jobs at once, each in its own TreeBatchApp process: growth, strands,\n"
      << "                        meshing, OBJ export. 0 = all jobs in this process. A failed or crashed job is\n"
      << "                        noted in catalog.csv and the run continues. Child output: <job>/job.log)\n"
      << "  --worker-job <k> --worker-master-seed <u32>  (internal: one job of a --job-processes run)\n"
      << "  --experiment <cli_id>  (repeatable; load Assets/VolumetricExperiments/*.yml)\n"
      << "  --all-experiments      --list-experiments\n"
      << "  --help\n"
      << "\n"
      << "YAML experiments (Assets/VolumetricExperiments/*.yml)\n"
      << "  --experiment / --all-experiments grow and mesh the same configs as the editor buttons.\n"
      << "  CLI --years / --end-node-strands / --alpha-cutoff / --seed override YAML when set.\n"
      << "  --count is ignored while experiments are selected (one job per listed config).\n"
      << "\n"
      << "Examples\n"
      << "  TreeBatchApp --test --count 1 --seed 0\n"
      << "  TreeBatchApp --count 10 --seed 42 --out D:/batch/run1\n"
      << "  TreeBatchApp --count 20 --job-processes 4 --mesh-workers 2\n"
      << "  TreeBatchApp --experiment OakThickStump100\n"
      << "  TreeBatchApp --experiment OakThickStump100 --debug-svg\n"
      << "  TreeBatchApp --experiment SmallTrunk --start 15\n"
      << "  TreeBatchApp --experiment SmallTrunk --check-intersections\n"
      << "  TreeBatchApp --experiment SmallTrunk --incremental-meshes\n"
      << "  TreeBatchApp --experiment SmallTrunk --no-parallelize-branches\n"
      << "  TreeBatchApp --all-experiments --out D:/batch/experiments\n"
      << "  TreeBatchApp --list-experiments\n";
}
}  // namespace

int main(const int argc, char** argv) {
  if (WantsHelpOnly(argc, argv)) {
    PrintUsage();
    return 0;
  }

  Application application;

  ApplicationInitializationSettings application_configs;
  application_configs.application_mode = ApplicationMode::Headless;
  application_configs.application_name = "TreeBatchApp";
  application_configs.project_path = ResolveProjectPathFromArgs(argc, argv);
  application_configs.enable_runtime_packages = true;
  application_configs.startup_runtime_packages = {"EcoSysLab"};
  application_configs.use_custom_title_bar = false;
  ApplyApplicationModeDefaults(application_configs);
  // Scan Assets metadata only; load TreeDescriptors/Climate/Soil on demand via GetAsset.
  // Eager LoadAllPendingAssets would deserialize .evescene files and Init DynamicTreeStrands (Vulkan).
  application_configs.load_project_assets = false;
  application_configs.load_project_start_scene = false;
  application_configs.load_default_resources = false;
  application_configs.enable_docking = false;
  application_configs.enable_viewport = false;

  // No RenderLayer → no Vulkan. EcoSysLab loads from Packages/ via PackageManager.
  ApplicationContext::Get().Initialize(application_configs);

  // Empty working scene (Climate/Soil created by EcoSysLabRunTreeBatch helpers).
  {
    const auto scene = AssetManager::CreateTemporaryAsset<Scene>();
    ApplicationContext::Get().Attach(scene);
  }

  using EcoSysLabRunTreeBatchFn = int (*)(int, char**);
  const auto run_batch = reinterpret_cast<EcoSysLabRunTreeBatchFn>(
      PackageManager::GetLoadedPackageSymbol("EcoSysLab", "EcoSysLabRunTreeBatch"));
  if (!run_batch) {
    std::cerr << "EcoSysLabRunTreeBatch export missing from loaded EcoSysLab package\n";
    ApplicationContext::Get().Terminate();
    return 1;
  }

  const int exit_code = run_batch(argc, argv);
  ApplicationContext::Get().Terminate();
  return exit_code;
}
