#include "TreeBatchPipeline.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <random>
#include <thread>

#include "Application.hpp"
#include "AssetManager.hpp"
#include "BufferExporter.hpp"
#include "Climate.hpp"
#include "DsKineticVoronoiMeshing.hpp"
#include "DsMaterials.hpp"
#include "EcoSysLabLayer.hpp"
#include "EcoSysLabPaths.hpp"
#include "KineticMeshCachePipeline.hpp"
#include "ProjectManager.hpp"
#include "Scene.hpp"
#include "Soil.hpp"
#include "VolumetricTreeExperiment.hpp"
#include "kinDS/kinDS/MeshingBuffer.hpp"
#include "kinDS/kinDS/ObjExporter.hpp"

using namespace eco_sys_lab_package;
using namespace evo_engine;

namespace {

std::filesystem::path NormalizeDescriptorRelative(const std::filesystem::path& path) {
  if (path.is_absolute()) {
    const auto assets = ProjectManager::GetAssetsFolderPath();
    std::error_code ec;
    const auto rel = std::filesystem::relative(path, assets, ec);
    if (!ec) {
      const std::string s = rel.generic_string();
      if (!s.empty() && s.find("..") == std::string::npos) {
        return s;
      }
    }
    return path;
  }
  return path.lexically_normal().generic_string();
}

}  // namespace

void eco_sys_lab_package::ApplyTreeBatchMeshingSettings(const TreeBatchMeshingSettings& settings) {
  auto& ms = DsKineticVoronoiMeshing::meshing_settings;
  ms.alpha_cutoff = settings.alpha_cutoff;
  ms.branch_alpha_cutoff = settings.branch_alpha_cutoff;
  ms.look_ahead = settings.look_ahead;
  ms.start_section = settings.start_section;
  ms.spline_tension = settings.spline_tension;
  ms.bark_smooth_iterations = settings.bark_smooth_iterations;
  ms.bark_smooth_strength = settings.bark_smooth_strength;
  ms.bark_smooth_lock_boundary = settings.bark_smooth_lock_boundary;
  ms.bark_smooth_uvs = settings.bark_smooth_uvs;
  ms.bark_subdivide = settings.bark_subdivide;
  ms.debug_svg = settings.debug_svg;
  ms.check_intersections = settings.check_intersections;
  ms.parallelize_independent_runtime_branches = settings.parallelize_independent_runtime_branches;
  ms.export_incremental_meshes = settings.export_incremental_meshes;
  ms.collect_meshing_statistics = settings.collect_meshing_statistics;
  ms.flush_meshing_statistics_each_section = settings.flush_statistics_each_section;
  ms.store_mesh_metadata = settings.store_mesh_metadata;
  ms.hinge_only_profile_plane_mix = settings.hinge_only_profile_plane_mix;
}

bool eco_sys_lab_package::EnsureBatchClimateAndSoil(std::string* error_message) {
  const auto scene = ApplicationContext::Get().GetActiveScene();
  if (!scene) {
    if (error_message) {
      *error_message = "No active scene for Climate/Soil";
    }
    return false;
  }

  if (EcoSysLabLayer::FindClimate().expired()) {
    const auto climate_desc =
        std::dynamic_pointer_cast<ClimateDescriptor>(ProjectManager::GetOrCreateAsset("Climate.climate"));
    if (!climate_desc) {
      if (error_message) {
        *error_message = "Failed to load Climate.climate";
      }
      return false;
    }
    const Entity climate_entity = scene->CreateEntity("Climate");
    const auto climate = scene->GetOrSetPrivateComponent<Climate>(climate_entity).lock();
    climate->climate_descriptor_ref = climate_desc;
    climate->InitializeClimateModel();
  }

  if (EcoSysLabLayer::FindSoil().expired()) {
    const auto soil_desc =
        std::dynamic_pointer_cast<SoilDescriptor>(ProjectManager::GetOrCreateAsset("Soils/PlayGround.soil"));
    if (!soil_desc) {
      if (error_message) {
        *error_message = "Failed to load Soils/PlayGround.soil";
      }
      return false;
    }
    const Entity soil_entity = scene->CreateEntity("Soil");
    const auto soil = scene->GetOrSetPrivateComponent<Soil>(soil_entity).lock();
    soil->soil_descriptor_ref = soil_desc;
    soil->InitializeSoilModel();
  }
  return true;
}

std::shared_ptr<TreeDescriptor> eco_sys_lab_package::LoadTreeDescriptorForBatch(
    const std::filesystem::path& relative_or_absolute) {
  const std::filesystem::path relative = NormalizeDescriptorRelative(relative_or_absolute);
  const auto asset = ProjectManager::GetAsset(relative);
  const auto tree_descriptor = std::dynamic_pointer_cast<TreeDescriptor>(asset);
  if (!tree_descriptor) {
    const auto absolute = ProjectManager::GetAssetsFolderPath() / relative.lexically_normal();
    EVOENGINE_ERROR("TreeBatch: tree descriptor missing or failed to load (" << relative.string()
                                                                             << "). Expected: " << absolute.string());
    return {};
  }
  if (!tree_descriptor->shoot_descriptor.Get<IShootDescriptor>()) {
    EVOENGINE_ERROR("TreeBatch: tree descriptor has no shoot descriptor (" << relative.string() << ").");
    return {};
  }
  return tree_descriptor;
}

std::vector<std::filesystem::path> eco_sys_lab_package::ListBatchTreeDescriptors(
    const std::filesystem::path& descriptor_dir) {
  std::vector<std::filesystem::path> out;
  const auto assets = ProjectManager::GetAssetsFolderPath();
  std::filesystem::path root = descriptor_dir;
  if (!root.is_absolute()) {
    root = assets / root;
  }
  if (!std::filesystem::exists(root)) {
    EVOENGINE_ERROR("TreeBatch: descriptor dir missing: " << root.string());
    return out;
  }
  for (const auto& entry : std::filesystem::recursive_directory_iterator(root)) {
    if (!entry.is_regular_file() || entry.path().extension() != ".tree") {
      continue;
    }
    const std::string stem = entry.path().stem().string();
    if (stem.rfind("RootSystem", 0) == 0) {
      continue;
    }
    std::error_code ec;
    auto rel = std::filesystem::relative(entry.path(), assets, ec);
    if (ec) {
      continue;
    }
    out.push_back(rel.generic_string());
  }
  std::sort(out.begin(), out.end());
  return out;
}

bool eco_sys_lab_package::BeginBatchTreeGrowth(const std::shared_ptr<TreeDescriptor>& descriptor,
                                               const float growth_years, const int growth_iterations,
                                               const int growth_seed, const int end_node_strands,
                                               Entity& out_tree_entity, std::string* error_message,
                                               const VolumetricTreeExperiment* experiment) {
  const auto scene = ApplicationContext::Get().GetActiveScene();
  const auto layer = ApplicationContext::Get().GetLayer<EcoSysLabLayer>();
  if (!scene || !layer) {
    if (error_message) {
      *error_message = "Active scene or EcoSysLabLayer missing";
    }
    return false;
  }
  if (!descriptor) {
    if (error_message) {
      *error_message = "Null tree descriptor";
    }
    return false;
  }
  if (end_node_strands < 4) {
    if (error_message) {
      *error_message = "end_node_strands must be >= 4";
    }
    return false;
  }
  if (growth_iterations <= 0 && growth_years <= 0.f) {
    if (error_message) {
      *error_message = "growth_years or growth_iterations must be > 0";
    }
    return false;
  }
  if (!EnsureBatchClimateAndSoil(error_message)) {
    return false;
  }

  // Remove previous batch trees so Climate/Soil stay but growth stays isolated.
  if (const std::vector<Entity>* trees = scene->UnsafeGetPrivateComponentOwnersList<Tree>()) {
    std::vector<Entity> copy = *trees;
    for (const Entity& e : copy) {
      if (scene->IsEntityValid(e)) {
        scene->DeleteEntity(e);
      }
    }
  }

  out_tree_entity = scene->CreateEntity("TreeBatchTree");
  const auto tree = scene->GetOrSetPrivateComponent<Tree>(out_tree_entity).lock();
  if (!tree) {
    if (error_message) {
      *error_message = "Failed to create Tree component";
    }
    return false;
  }

  GlobalTransform gt{};
  scene->SetDataComponent(out_tree_entity, gt);
  tree->tree_descriptor_ref = descriptor;
  tree->shoot_model.seed = growth_seed;
  tree->shoot_strand_model.seed = growth_seed;
  tree->strand_model_parameters.strands_along_branch = 0;
  if (experiment) {
    ApplyVolumetricTreeStrandPreset(*experiment, tree);
  }
  tree->strand_model_parameters.end_node_strands = end_node_strands;

  layer->StopAutoGrow();
  layer->SetOnAutoGrowFinished({});
  if (growth_iterations > 0) {
    layer->StartAutoGrowIterations(growth_iterations);
    EVOENGINE_LOG("TreeBatch: growing " << growth_iterations << " iterations (seed=" << growth_seed
                                        << ", end_node_strands=" << end_node_strands << ")");
  } else {
    layer->StartAutoGrow(growth_years);
    EVOENGINE_LOG("TreeBatch: growing " << growth_years << " years (seed=" << growth_seed
                                        << ", end_node_strands=" << end_node_strands << ")");
  }
  return true;
}

bool eco_sys_lab_package::FinishBatchTreeGrowth(const Entity& tree_entity, StrandModel& out_strand_model,
                                                size_t& out_strand_count, const int max_strands,
                                                std::string* error_message) {
  const auto scene = ApplicationContext::Get().GetActiveScene();
  if (!scene || !scene->IsEntityValid(tree_entity)) {
    if (error_message) {
      *error_message = "Tree entity invalid after growth";
    }
    return false;
  }
  const auto tree = scene->GetOrSetPrivateComponent<Tree>(tree_entity).lock();
  if (!tree) {
    if (error_message) {
      *error_message = "Tree component missing after growth";
    }
    return false;
  }

  tree->BuildStrandModel();
  out_strand_model = tree->shoot_strand_model;
  out_strand_count = out_strand_model.strand_model_skeleton.data.strand_group.PeekStrands().size();
  EVOENGINE_LOG("TreeBatch: BuildStrandModel produced " << out_strand_count << " strands");
  if (max_strands >= 0 && static_cast<int>(out_strand_count) > max_strands) {
    if (error_message) {
      *error_message = "strand_count " + std::to_string(out_strand_count) + " exceeds max_strands " +
                       std::to_string(max_strands);
    }
    return false;
  }
  return true;
}

bool eco_sys_lab_package::RunBatchKineticMeshing(
    StrandModel& strand_model, DynamicStrandsInitializeParameters initialize_parameters, const int subdivision_seed,
    const std::string& description, const std::string& experiment_tag, const std::filesystem::path& stats_csv_path,
    const int mesh_workers, std::shared_ptr<DynamicStrands>& out_dynamic_strands, std::string& out_input_hash,
    std::string* error_message) {
  initialize_parameters.meshing_type = MeshingType::KineticVoronoi;
  out_dynamic_strands.reset();
  out_input_hash.clear();

  auto& ms = DsKineticVoronoiMeshing::meshing_settings;
  const bool previous_dry_run = ms.dry_run_strand_tree_only;
  const bool previous_debug_export = ms.debug_export_meshes;
  const bool previous_skip_load = ms.cache_hit_skip_load;
  const bool previous_override = ms.override_meshing_buffer;
  const bool previous_debug_svg = ms.debug_svg;
  const auto previous_debug_svg_root = ms.debug_svg_output_root;
  const bool previous_incremental_meshes = ms.export_incremental_meshes;
  const auto previous_incremental_meshes_root = ms.incremental_meshes_output_root;
  const size_t previous_workers = ms.kinds_parallel_for_workers;
  const auto previous_stats_csv = ms.meshing_statistics_csv_path;
  const auto previous_intersection_csv = ms.intersection_errors_csv_path;
  const auto previous_experiment_name = ms.meshing_statistics_experiment_name;
  const auto previous_description = ms.meshing_buffer_description;

  const auto restore = [&]() {
    ms.dry_run_strand_tree_only = previous_dry_run;
    ms.debug_export_meshes = previous_debug_export;
    ms.cache_hit_skip_load = previous_skip_load;
    ms.override_meshing_buffer = previous_override;
    ms.debug_svg = previous_debug_svg;
    ms.debug_svg_output_root = previous_debug_svg_root;
    ms.export_incremental_meshes = previous_incremental_meshes;
    ms.incremental_meshes_output_root = previous_incremental_meshes_root;
    ms.kinds_parallel_for_workers = previous_workers;
    ms.meshing_statistics_csv_path = previous_stats_csv;
    ms.intersection_errors_csv_path = previous_intersection_csv;
    ms.meshing_statistics_experiment_name = previous_experiment_name;
    ms.meshing_buffer_description = previous_description;
  };

  try {
    ms.dry_run_strand_tree_only = false;
    ms.debug_export_meshes = false;
    ms.cache_hit_skip_load = false;
    // Match the old worker's force_remesh-when-collecting-stats so CSV rows are written.
    // Debug SVGs also need a live runMeshingAlgorithm; a cache hit would skip them.
    ms.override_meshing_buffer =
        ms.collect_meshing_statistics || ms.debug_svg || ms.check_intersections || ms.export_incremental_meshes;
    ms.kinds_parallel_for_workers = static_cast<size_t>(std::max(1, mesh_workers));
    ms.meshing_statistics_csv_path = stats_csv_path;
    ms.meshing_statistics_experiment_name = experiment_tag;
    ms.meshing_buffer_description = description;
    const std::filesystem::path job_dir =
        stats_csv_path.empty() ? std::filesystem::current_path() : stats_csv_path.parent_path();
    if (ms.debug_svg) {
      ms.debug_svg_output_root = job_dir / "debug_svg";
    }
    if (ms.check_intersections) {
      ms.intersection_errors_csv_path = job_dir / "intersection_errors.csv";
    }
    if (ms.export_incremental_meshes) {
      ms.incremental_meshes_output_root = job_dir / "incremental_meshes";
    }

    if (!stats_csv_path.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(stats_csv_path.parent_path(), ec);
    }
    if (!ms.debug_svg_output_root.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(ms.debug_svg_output_root, ec);
    }
    if (!ms.incremental_meshes_output_root.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(ms.incremental_meshes_output_root, ec);
    }

    EVOENGINE_LOG("TreeBatch: meshing " << experiment_tag << " in-process (workers=" << std::max(1, mesh_workers)
                                        << ", start_section=" << ms.start_section
                                        << ", parallelize_branches="
                                        << (ms.parallelize_independent_runtime_branches ? 1 : 0)
                                        << ", collect_stats=" << (ms.collect_meshing_statistics ? 1 : 0)
                                        << ", debug_svg=" << (ms.debug_svg ? 1 : 0)
                                        << ", check_intersections=" << (ms.check_intersections ? 1 : 0)
                                        << ", incremental_meshes=" << (ms.export_incremental_meshes ? 1 : 0) << ")...");
    if (ms.debug_svg) {
      EVOENGINE_LOG("TreeBatch: writing kinDS debug SVGs to " << ms.debug_svg_output_root.generic_string());
    }
    if (ms.check_intersections) {
      EVOENGINE_LOG("TreeBatch: writing intersection errors to " << ms.intersection_errors_csv_path.generic_string());
    }
    if (ms.export_incremental_meshes) {
      EVOENGINE_LOG("TreeBatch: writing incremental meshes to "
                    << ms.incremental_meshes_output_root.generic_string());
    }

    DsMaterials materials;
    auto dynamic_strands = std::make_shared<DynamicStrands>(materials);
    dynamic_strands->InitMeshingAlgorithm(MeshingType::KineticVoronoi);

    auto strand_model_strand_group = strand_model.strand_model_skeleton.data.strand_group;
    std::mt19937 random_engine(static_cast<uint32_t>(subdivision_seed));
    DtsStrandGroup randomly_subdivided_strand_group{};
    DtsStrandGroup uniformly_subdivided_strand_group{};
    dynamic_strands->InitializeData(random_engine, initialize_parameters, strand_model.strand_model_skeleton,
                                    strand_model_strand_group, randomly_subdivided_strand_group,
                                    uniformly_subdivided_strand_group);

    auto* meshing = dynamic_strands->kinetic_voronoi_meshing.get();
    if (!meshing || !meshing->last_meshing_succeeded_) {
      restore();
      if (error_message) {
        *error_message = "Kinetic meshing failed";
      }
      return false;
    }
    if (meshing->last_meshing_input_hash_.empty()) {
      restore();
      if (error_message) {
        *error_message = "Kinetic meshing produced no input hash";
      }
      return false;
    }

    out_input_hash = meshing->last_meshing_input_hash_;
    out_dynamic_strands = std::move(dynamic_strands);
    EVOENGINE_LOG("TreeBatch: meshing finished (hash=" << out_input_hash << ")");
    restore();
    return true;
  } catch (const std::exception& ex) {
    restore();
    if (error_message) {
      *error_message = std::string("RunBatchKineticMeshing failed: ") + ex.what();
    }
    EVOENGINE_ERROR("RunBatchKineticMeshing failed (" << ex.what() << ").");
    return false;
  } catch (...) {
    restore();
    if (error_message) {
      *error_message = "RunBatchKineticMeshing failed (unknown exception)";
    }
    EVOENGINE_ERROR("RunBatchKineticMeshing failed (unknown exception).");
    return false;
  }
}

bool eco_sys_lab_package::ExportBatchStrandTreeJob(
    StrandModel& strand_model, DynamicStrandsInitializeParameters initialize_parameters, const int subdivision_seed,
    const std::string& description, const std::string& experiment_tag, const std::filesystem::path& strand_tree_path,
    const std::filesystem::path& job_path, const std::filesystem::path& stats_csv_path,
    const std::filesystem::path& log_path, const int mesh_workers,
    std::shared_ptr<DynamicStrands>& out_dynamic_strands, std::string& out_input_hash, std::string* error_message) {
  initialize_parameters.meshing_type = MeshingType::KineticVoronoi;
  out_dynamic_strands.reset();
  out_input_hash.clear();
  if (!ExportPrecomputeStrandTreeJob(strand_model, initialize_parameters, subdivision_seed, true, description,
                                     experiment_tag, strand_tree_path, job_path, stats_csv_path, log_path, mesh_workers,
                                     &out_dynamic_strands, &out_input_hash)) {
    if (error_message) {
      *error_message = "ExportPrecomputeStrandTreeJob failed";
    }
    return false;
  }
  return true;
}

bool eco_sys_lab_package::RunBatchMeshingWorker(const std::filesystem::path& job_path,
                                                const std::filesystem::path& log_path,
                                                const std::filesystem::path& working_directory, int* out_exit_code,
                                                std::string* error_message) {
  PrecomputeWorkerProcess process;
  std::string spawn_error;
  if (!SpawnPrecomputeWorkerProcess(job_path, log_path, working_directory, process, &spawn_error)) {
    if (error_message) {
      *error_message = spawn_error.empty() ? "Failed to spawn KineticMeshPrecomputeApp" : spawn_error;
    }
    return false;
  }

  for (;;) {
    const PrecomputeWorkerPollResult poll = PollPrecomputeWorkerProcess(process);
    if (poll.status == PrecomputeWorkerPollStatus::StillRunning) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }
    if (poll.status == PrecomputeWorkerPollStatus::Lost) {
      if (error_message) {
        *error_message = "Meshing worker process lost";
      }
      return false;
    }
    if (out_exit_code) {
      *out_exit_code = poll.exit_code;
    }
    if (poll.exit_code != 0) {
      if (error_message) {
        *error_message = "Meshing worker exited with code " + std::to_string(poll.exit_code);
      }
      return false;
    }
    return true;
  }
}

bool eco_sys_lab_package::ExportBatchObjs(const std::shared_ptr<DynamicStrands>& dynamic_strands,
                                          const std::filesystem::path& mesh_buffer_bin,
                                          const std::filesystem::path& job_dir,
                                          const TreeBatchObjExportSettings& settings, std::string* error_message) {
  if (!settings.export_obj) {
    return true;
  }
  if (!dynamic_strands || !dynamic_strands->kinetic_voronoi_meshing ||
      !dynamic_strands->kinetic_voronoi_meshing->strand_tree) {
    if (error_message) {
      *error_message = "DynamicStrands / StrandTree missing for OBJ export";
    }
    return false;
  }
  if (!std::filesystem::exists(mesh_buffer_bin)) {
    if (error_message) {
      *error_message = "MeshBuffers missing: " + mesh_buffer_bin.string();
    }
    return false;
  }

  auto* meshing = dynamic_strands->kinetic_voronoi_meshing.get();
  GlobalTransform root_transform{};
  root_transform.value = meshing->last_meshing_root_transform_;

  kinDS::MeshingBufferPayload payload;
  if (!kinDS::loadMeshingBuffer(mesh_buffer_bin, root_transform.value, payload, true)) {
    if (error_message) {
      *error_message = "Failed to load MeshBuffers: " + mesh_buffer_bin.string();
    }
    return false;
  }
  if (payload.meshlets.empty()) {
    if (error_message) {
      *error_message = "MeshBuffers contain no CPU meshlets";
    }
    return false;
  }

  std::vector<kinDS::VoronoiMesh> meshes = std::move(payload.meshlets);
  std::vector<std::vector<int>> neighbors = std::move(payload.neighbors);
  const std::vector<size_t> meshing_to_physics = std::move(payload.meshing_to_physics);
  const std::vector<std::vector<size_t>> meshing_strand_to_segment = std::move(payload.strand_to_segment);
  const auto& physics_strand_to_segment = meshing->strand_tree->getPhysicsStrandToSegmentIndices();

  meshing->PrepareSegmentMeshletsForGpu(meshes, neighbors, meshing_to_physics, root_transform);
  meshing->segment_meshlet_vertices.clear();
  meshing->segment_meshlet_triangles.clear();
  meshing->PopulateGpuMeshletBuffers(meshes, physics_strand_to_segment, meshing_strand_to_segment, neighbors,
                                     meshing_to_physics, root_transform);

  std::error_code ec;
  std::filesystem::create_directories(job_dir, ec);

  const bool prev_smoothing = MeshletObjExport::enable_smoothing;
  const bool prev_separate = MeshletObjExport::separate_bark_obj_group;
  const bool prev_per_meshlet = MeshletObjExport::per_meshlet_objects;
  MeshletObjExport::enable_smoothing = settings.export_smoothing;
  MeshletObjExport::separate_bark_obj_group = settings.separate_bark_obj_group;

  const auto restore_export_flags = [&]() {
    MeshletObjExport::enable_smoothing = prev_smoothing;
    MeshletObjExport::separate_bark_obj_group = prev_separate;
    MeshletObjExport::per_meshlet_objects = prev_per_meshlet;
  };

  try {
    if (settings.export_bark) {
      if (!meshing->has_bark_debug_mesh_ || meshing->bark_debug_mesh_.getTriangleCount() == 0) {
        EVOENGINE_WARNING("TreeBatch: bark debug mesh empty; skipping bark.obj");
      } else {
        kinDS::ObjWriteOptions options;
        options.framework_compatible = true;
        options.write_obj_groups = false;
        const auto bark_path = job_dir / "bark.obj";
        kinDS::ObjExporter::writeMesh(meshing->bark_debug_mesh_, bark_path, options);
        EVOENGINE_LOG("TreeBatch: wrote " << bark_path.string());
      }
    }

    // Material/texture OBJ (bark + interior), same path as editor "Export Kinetic meshlets (OBJ)".
    if (settings.export_full_combined) {
      MeshletObjExport::per_meshlet_objects = false;
      const auto path = job_dir / "full_combined.obj";
      MeshletObjExport::ExportObj(path, meshing->segment_meshlet_vertices, meshing->segment_meshlet_triangles,
                                  dynamic_strands->segments, 1.0, 1.0, 0.0f, dynamic_strands->segment_pairs,
                                  dynamic_strands->segment_data_list, meshing->segment_meshlet_vertex_metadata,
                                  meshing->segment_meshlet_face_metadata);
      EVOENGINE_LOG("TreeBatch: wrote " << path.string());
    }

    if (settings.export_full_by_segment) {
      MeshletObjExport::per_meshlet_objects = true;
      const auto path = job_dir / "full_by_segment.obj";
      MeshletObjExport::ExportObj(path, meshing->segment_meshlet_vertices, meshing->segment_meshlet_triangles,
                                  dynamic_strands->segments, 1.0, 1.0, 0.0f, dynamic_strands->segment_pairs,
                                  dynamic_strands->segment_data_list, meshing->segment_meshlet_vertex_metadata,
                                  meshing->segment_meshlet_face_metadata);
      EVOENGINE_LOG("TreeBatch: wrote " << path.string());
    }
  } catch (const std::exception& ex) {
    restore_export_flags();
    if (error_message) {
      *error_message = std::string("OBJ export failed: ") + ex.what();
    }
    return false;
  }

  restore_export_flags();
  return true;
}
