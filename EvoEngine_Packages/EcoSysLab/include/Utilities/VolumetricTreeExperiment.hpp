#pragma once

#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace eco_sys_lab_package {

class Tree;

inline constexpr const char* kSmallTrunkExperimentCliId = "SmallTrunk";
inline constexpr const char* kOakThickStump100ExperimentCliId = "OakThickStump100";
inline constexpr const char* kVolumetricTreeExperimentsAssetFolder = "VolumetricExperiments";
inline constexpr const char* kVolumetricTreeExperimentFileExtension = ".yml";

struct VolumetricTreeExperiment {
  std::string cli_id;
  std::string display_name;
  std::string tree_descriptor_path;
  float growth_years = 0.f;
  int growth_iterations = 0;
  enum class StrandPreset {
    OakTrunkFullProcess,
    StockyTrunk,
    OakThickStump
  } strand_preset = StrandPreset::OakTrunkFullProcess;
  int end_node_strands = 100;
  double alpha_cutoff = 10.0;
  double branch_alpha_cutoff = 10.0;
  float spline_tension = 1.0f;
  int seed = 0;
  float min_segment_length = 0.005f;
  float max_segment_length = 0.01f;
  std::string meshing_buffer_description;
  std::string tooltip;
  int order = 1000;
};

[[nodiscard]] std::filesystem::path VolumetricTreeExperimentsDirectory();
[[nodiscard]] std::filesystem::path VolumetricTreeExperimentsDirectoryFromProject(
    const std::filesystem::path& project_path);
[[nodiscard]] std::vector<VolumetricTreeExperiment> LoadVolumetricTreeExperimentsFromDirectory(
    const std::filesystem::path& directory);
void ReloadVolumetricTreeExperiments();
[[nodiscard]] const std::vector<VolumetricTreeExperiment>& GetVolumetricTreeExperiments();
[[nodiscard]] const VolumetricTreeExperiment* FindVolumetricTreeExperiment(std::string_view cli_id);

void ApplyVolumetricTreeStrandPreset(const VolumetricTreeExperiment& experiment, const std::shared_ptr<Tree>& tree);

}  // namespace eco_sys_lab_package
