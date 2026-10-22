#include "VolumetricTreeExperiment.hpp"

#include "Console.hpp"
#include "DsKineticVoronoiMeshing.hpp"
#include "DynamicStrands.hpp"
#include "ProjectManager.hpp"
#include "Tree.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstdint>
#include <mutex>
#include <unordered_set>

namespace eco_sys_lab_package {
namespace {

std::mutex g_experiments_mutex;
std::vector<VolumetricTreeExperiment> g_experiments;
std::uint64_t g_experiments_stamp = 0;
bool g_experiments_loaded = false;

void ApplyOakTrunkFullProcessTreePreset(const std::shared_ptr<Tree>& tree, const int end_node_strands) {
  tree->strand_model_parameters.end_node_strands = end_node_strands;
  tree->strand_model_parameters.strand_radius_distribution.mean.max_value = 0.004f;
  tree->strand_model_parameters.strand_radius_distribution.mean.curve = Curve2D(1.0f, 0.6f, {0, 0}, {1, 1});
  auto& values = tree->strand_model_parameters.strand_radius_distribution.mean.curve.UnsafeGetValues();
  values[2] = glm::vec2(0.0f, -0.4f);
  values[3] = glm::vec2(-0.1f, 0.0f);
}

void ApplyStockyTrunkTreePreset(const std::shared_ptr<Tree>& tree, const int end_node_strands) {
  tree->strand_model_parameters.end_node_strands = end_node_strands;
  tree->strand_model_parameters.center_attraction_strength = 6000.f;
  tree->strand_model_parameters.strand_radius_distribution.mean.max_value = 0.0055f;
  tree->strand_model_parameters.strand_radius_distribution.mean.curve = Curve2D(1.0f, 0.45f, {0, 0}, {1, 1});
  auto& values = tree->strand_model_parameters.strand_radius_distribution.mean.curve.UnsafeGetValues();
  values[2] = glm::vec2(0.15f, -0.55f);
  values[3] = glm::vec2(-0.05f, 0.0f);
}

void ApplyOakThickStumpPreset(const std::shared_ptr<Tree>& tree, const int end_node_strands) {
  tree->strand_model_parameters.end_node_strands = end_node_strands;
}

VolumetricTreeExperiment::StrandPreset ParseStrandPreset(const std::string& name) {
  if (name == "StockyTrunk") {
    return VolumetricTreeExperiment::StrandPreset::StockyTrunk;
  }
  if (name == "OakThickStump") {
    return VolumetricTreeExperiment::StrandPreset::OakThickStump;
  }
  return VolumetricTreeExperiment::StrandPreset::OakTrunkFullProcess;
}

bool IsExperimentFile(const std::filesystem::path& path) {
  return path.extension() == kVolumetricTreeExperimentFileExtension;
}

template <typename T>
T YamlGet(const YAML::Node& node, const char* key, const T& fallback) {
  const YAML::Node child = node[key];
  if (!child || child.IsNull()) {
    return fallback;
  }
  try {
    return child.as<T>();
  } catch (const YAML::Exception&) {
    return fallback;
  }
}

bool ParseExperimentYaml(const std::filesystem::path& path, VolumetricTreeExperiment& out, std::string* error) {
  YAML::Node node;
  try {
    node = YAML::LoadFile(path.string());
  } catch (const YAML::Exception& ex) {
    if (error) {
      *error = std::string("invalid YAML: ") + ex.what();
    }
    return false;
  }
  if (!node || !node.IsMap()) {
    if (error) {
      *error = "root must be a map";
    }
    return false;
  }

  out.cli_id = YamlGet<std::string>(node, "cli_id", path.stem().string());
  out.display_name = YamlGet<std::string>(node, "display_name", out.cli_id);
  out.tree_descriptor_path = YamlGet<std::string>(node, "tree_descriptor", std::string{});
  if (out.tree_descriptor_path.empty()) {
    out.tree_descriptor_path = YamlGet<std::string>(node, "tree_descriptor_path", std::string{});
  }
  out.growth_years = YamlGet<float>(node, "growth_years", 0.f);
  out.growth_iterations = YamlGet<int>(node, "growth_iterations", 0);
  out.strand_preset = ParseStrandPreset(YamlGet<std::string>(node, "strand_preset", std::string{"OakTrunkFullProcess"}));
  out.end_node_strands = YamlGet<int>(node, "end_node_strands", 100);
  out.alpha_cutoff = YamlGet<double>(node, "alpha_cutoff", 10.0);
  out.branch_alpha_cutoff = YamlGet<double>(node, "branch_alpha_cutoff", out.alpha_cutoff);
  out.spline_tension = YamlGet<float>(node, "spline_tension", 1.0f);
  out.seed = YamlGet<int>(node, "seed", 0);
  out.min_segment_length = YamlGet<float>(node, "min_segment_length", 0.005f);
  out.max_segment_length = YamlGet<float>(node, "max_segment_length", 0.01f);
  out.meshing_buffer_description = YamlGet<std::string>(
      node, "meshing_buffer_description",
      "created from DynamicStrandsDemo scripted experiment: " + out.display_name);
  out.tooltip = YamlGet<std::string>(node, "tooltip", std::string{});
  out.order = YamlGet<int>(node, "order", 1000);

  if (out.cli_id.empty() || out.tree_descriptor_path.empty()) {
    if (error) {
      *error = "cli_id and tree_descriptor are required";
    }
    return false;
  }
  if (out.growth_years <= 0.f && out.growth_iterations <= 0) {
    if (error) {
      *error = "growth_years or growth_iterations must be > 0";
    }
    return false;
  }
  return true;
}

std::uint64_t DirectoryStamp(const std::filesystem::path& directory) {
  std::uint64_t stamp = 0;
  std::error_code ec;
  if (!std::filesystem::is_directory(directory, ec)) {
    return 0;
  }
  for (const auto& entry : std::filesystem::directory_iterator(directory, ec)) {
    if (ec || !entry.is_regular_file(ec) || !IsExperimentFile(entry.path())) {
      continue;
    }
    const auto size = entry.file_size(ec);
    const auto write_time = entry.last_write_time(ec);
    stamp ^= static_cast<std::uint64_t>(size) + 0x9e3779b97f4a7c15ull;
    stamp ^= static_cast<std::uint64_t>(write_time.time_since_epoch().count()) +
             static_cast<std::uint64_t>(std::hash<std::string>{}(entry.path().filename().string()));
  }
  return stamp;
}

void SortExperiments(std::vector<VolumetricTreeExperiment>& experiments) {
  std::sort(experiments.begin(), experiments.end(),
            [](const VolumetricTreeExperiment& a, const VolumetricTreeExperiment& b) {
              if (a.order != b.order) {
                return a.order < b.order;
              }
              return a.cli_id < b.cli_id;
            });
}

}  // namespace

std::filesystem::path VolumetricTreeExperimentsDirectory() {
  const auto assets = evo_engine::ProjectManager::GetAssetsFolderPath();
  if (!assets.empty()) {
    return assets / kVolumetricTreeExperimentsAssetFolder;
  }
  const auto project = evo_engine::ProjectManager::GetProjectPath();
  if (!project.empty()) {
    return project.parent_path() / "Assets" / kVolumetricTreeExperimentsAssetFolder;
  }
  return {};
}

std::filesystem::path VolumetricTreeExperimentsDirectoryFromProject(const std::filesystem::path& project_path) {
  if (!project_path.empty()) {
    return project_path.parent_path() / "Assets" / kVolumetricTreeExperimentsAssetFolder;
  }
  return VolumetricTreeExperimentsDirectory();
}

std::vector<VolumetricTreeExperiment> LoadVolumetricTreeExperimentsFromDirectory(
    const std::filesystem::path& directory) {
  std::vector<VolumetricTreeExperiment> experiments;
  std::unordered_set<std::string> seen_ids;
  std::error_code ec;
  if (!std::filesystem::is_directory(directory, ec)) {
    return experiments;
  }
  for (const auto& entry : std::filesystem::directory_iterator(directory, ec)) {
    if (ec || !entry.is_regular_file(ec) || !IsExperimentFile(entry.path())) {
      continue;
    }
    VolumetricTreeExperiment experiment;
    std::string error;
    if (!ParseExperimentYaml(entry.path(), experiment, &error)) {
      EVOENGINE_ERROR("VolumetricExperiments: skipped " << entry.path().filename().string() << " (" << error << ")");
      continue;
    }
    if (!seen_ids.insert(experiment.cli_id).second) {
      EVOENGINE_ERROR("VolumetricExperiments: skipped " << entry.path().filename().string() << " (duplicate cli_id "
                                                        << experiment.cli_id << ")");
      continue;
    }
    experiments.push_back(std::move(experiment));
  }
  SortExperiments(experiments);
  return experiments;
}

void ReloadVolumetricTreeExperiments() {
  std::lock_guard<std::mutex> lock(g_experiments_mutex);
  const auto directory = VolumetricTreeExperimentsDirectory();
  g_experiments = LoadVolumetricTreeExperimentsFromDirectory(directory);
  g_experiments_stamp = DirectoryStamp(directory);
  g_experiments_loaded = true;
}

const std::vector<VolumetricTreeExperiment>& GetVolumetricTreeExperiments() {
  const auto directory = VolumetricTreeExperimentsDirectory();
  const std::uint64_t stamp = DirectoryStamp(directory);
  std::lock_guard<std::mutex> lock(g_experiments_mutex);
  if (!g_experiments_loaded || stamp != g_experiments_stamp) {
    g_experiments = LoadVolumetricTreeExperimentsFromDirectory(directory);
    g_experiments_stamp = stamp;
    g_experiments_loaded = true;
  }
  return g_experiments;
}

const VolumetricTreeExperiment* FindVolumetricTreeExperiment(const std::string_view cli_id) {
  if (cli_id.empty()) {
    return nullptr;
  }
  for (const auto& experiment : GetVolumetricTreeExperiments()) {
    if (experiment.cli_id == cli_id) {
      return &experiment;
    }
  }
  return nullptr;
}

void ApplyVolumetricTreeStrandPreset(const VolumetricTreeExperiment& experiment, const std::shared_ptr<Tree>& tree) {
  switch (experiment.strand_preset) {
    case VolumetricTreeExperiment::StrandPreset::OakTrunkFullProcess:
      ApplyOakTrunkFullProcessTreePreset(tree, experiment.end_node_strands);
      break;
    case VolumetricTreeExperiment::StrandPreset::StockyTrunk:
      ApplyStockyTrunkTreePreset(tree, experiment.end_node_strands);
      break;
    case VolumetricTreeExperiment::StrandPreset::OakThickStump:
      ApplyOakThickStumpPreset(tree, experiment.end_node_strands);
      break;
  }
  DsKineticVoronoiMeshing::meshing_settings.alpha_cutoff = experiment.alpha_cutoff;
  DsKineticVoronoiMeshing::meshing_settings.branch_alpha_cutoff = experiment.branch_alpha_cutoff;
  DsKineticVoronoiMeshing::meshing_settings.spline_tension = experiment.spline_tension;
}

void ApplyVolumetricTreePhysicsPreset(DynamicStrands::PhysicsParameters& physics_parameters) {
  physics_parameters.bundle_strength_factor = 1.0f;
  physics_parameters.crack_bd_shrinkage_offset = 0.0f;
  physics_parameters.crack_R_scale = 0.0f;
  physics_parameters.crack_T_scale = 1.0f;
  physics_parameters.boundary_strength_decay_factor = 6.0f;
  physics_parameters.internal_pattern = 1;
  physics_parameters.bd_offset = 0.06f;
  physics_parameters.HL_threshold = 0.1f;
  physics_parameters.matrixAb = glm::mat3(0.5f, 0.0f, 0.0f, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 2.0f);
  physics_parameters.bb = 0.5f;
  physics_parameters.be = 0.5f;
}

}  // namespace eco_sys_lab_package
