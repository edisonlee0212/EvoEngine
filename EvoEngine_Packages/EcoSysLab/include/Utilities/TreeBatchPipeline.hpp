#pragma once

#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "DynamicStrands.hpp"
#include "DynamicStrandsInitializationParameters.hpp"
#include "PrecomputeWorkerProcess.hpp"
#include "StrandModel.hpp"
#include "Tree.hpp"
#include "TreeDescriptor.hpp"

namespace eco_sys_lab_package {

struct VolumetricTreeExperiment;

/// Settings for CPU OBJ export after a successful MeshBuffers write.
struct TreeBatchObjExportSettings {
  bool export_obj = true;
  bool export_bark = true;
  bool export_full_combined = true;
  bool export_full_by_segment = true;
  bool export_smoothing = true;
  bool separate_bark_obj_group = true;
};

/// Kinetic meshing knobs mirrored from the editor UI / CLI.
struct TreeBatchMeshingSettings {
  double alpha_cutoff = 10.0;
  double branch_alpha_cutoff = 10.0;
  size_t look_ahead = 0;
  size_t start_section = 0;
  float spline_tension = 1.0f;
  int bark_smooth_iterations = 0;
  float bark_smooth_strength = 0.5f;
  bool bark_smooth_lock_boundary = true;
  bool bark_smooth_uvs = true;
  bool bark_subdivide = false;
  bool debug_svg = false;
  bool check_intersections = false;
  /// Default on (matches EcoSysLab kinetic meshing). --no-parallelize-branches disables it.
  bool parallelize_independent_runtime_branches = true;
  bool export_incremental_meshes = false;
  bool collect_meshing_statistics = true;
  bool flush_statistics_each_section = true;
  bool store_mesh_metadata = false;
  bool hinge_only_profile_plane_mix = false;
};

void ApplyTreeBatchMeshingSettings(const TreeBatchMeshingSettings& settings);

/// Ensure Climate + Soil entities exist on the active scene (required for Tree growth).
[[nodiscard]] bool EnsureBatchClimateAndSoil(std::string* error_message = nullptr);

/// Load a shoot tree descriptor; returns null if missing or has no shoot descriptor.
[[nodiscard]] std::shared_ptr<TreeDescriptor> LoadTreeDescriptorForBatch(const std::filesystem::path& relative_or_absolute);

/// Enumerate sorted project-relative `.tree` paths under @p descriptor_dir (skip RootSystem*).
[[nodiscard]] std::vector<std::filesystem::path> ListBatchTreeDescriptors(const std::filesystem::path& descriptor_dir);

/// Create a Tree entity, assign descriptor/seeds/strand tip count, start EcoSysLab auto-grow.
/// Caller pumps Application::Loop until EcoSysLabLayer::IsAutoGrowing() is false.
[[nodiscard]] bool BeginBatchTreeGrowth(const std::shared_ptr<TreeDescriptor>& descriptor, float growth_years,
                                        int growth_iterations, int growth_seed, int end_node_strands,
                                        Entity& out_tree_entity, std::string* error_message = nullptr,
                                        const VolumetricTreeExperiment* experiment = nullptr);

/// After growth: BuildStrandModel, count strands, optionally enforce @p max_strands (use <0 to skip).
[[nodiscard]] bool FinishBatchTreeGrowth(const Entity& tree_entity, StrandModel& out_strand_model, size_t& out_strand_count,
                                         int max_strands = -1, std::string* error_message = nullptr);

/// Grow-path meshing: initialize DynamicStrands and run Kinetic Voronoi in-process (no StrandTree job / worker).
[[nodiscard]] bool RunBatchKineticMeshing(StrandModel& strand_model,
                                          DynamicStrandsInitializeParameters initialize_parameters,
                                          int subdivision_seed, const std::string& description,
                                          const std::string& experiment_tag,
                                          const std::filesystem::path& stats_csv_path, int mesh_workers,
                                          std::shared_ptr<DynamicStrands>& out_dynamic_strands,
                                          std::string& out_input_hash, std::string* error_message = nullptr);

/// Export StrandTree + job.txt for KineticMeshPrecomputeApp (dry-run, no Vulkan).
[[nodiscard]] bool ExportBatchStrandTreeJob(StrandModel& strand_model,
                                            DynamicStrandsInitializeParameters initialize_parameters, int subdivision_seed,
                                            const std::string& description, const std::string& experiment_tag,
                                            const std::filesystem::path& strand_tree_path,
                                            const std::filesystem::path& job_path,
                                            const std::filesystem::path& stats_csv_path,
                                            const std::filesystem::path& log_path, int mesh_workers,
                                            std::shared_ptr<DynamicStrands>& out_dynamic_strands, std::string& out_input_hash,
                                            std::string* error_message = nullptr);

/// Spawn KineticMeshPrecomputeApp and block until exit.
[[nodiscard]] bool RunBatchMeshingWorker(const std::filesystem::path& job_path, const std::filesystem::path& log_path,
                                         const std::filesystem::path& working_directory, int* out_exit_code = nullptr,
                                         std::string* error_message = nullptr);

/// Load MeshBuffers meshlets, prepare bark, write bark + material/texture full OBJs (CPU, no Upload).
[[nodiscard]] bool ExportBatchObjs(const std::shared_ptr<DynamicStrands>& dynamic_strands,
                                   const std::filesystem::path& mesh_buffer_bin, const std::filesystem::path& job_dir,
                                   const TreeBatchObjExportSettings& settings, std::string* error_message = nullptr);

}  // namespace eco_sys_lab_package
