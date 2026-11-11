#include <Application.hpp>

#include "EcoSysLabLayer.hpp"
#include "Json.hpp"
#include "PackageManager.hpp"
#include "PathUtils.hpp"
#include "TreeBatchPipeline.hpp"
#include "VolumetricTreeExperiment.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#ifdef _WIN32
#  include <share.h>
#endif

using namespace evo_engine;
using namespace eco_sys_lab_package;
using json = nlohmann::json;

namespace {

std::string SanitizeJobFolderToken(std::string token) {
  for (char& c : token) {
    if (c == '/' || c == '\\' || c == ':' || c == '*' || c == '?' || c == '"' || c == '<' || c == '>' || c == '|' ||
        c == ' ') {
      c = '_';
    }
  }
  while (!token.empty() && (token.back() == '.' || token.back() == '_')) {
    token.pop_back();
  }
  return token.empty() ? "tree" : token;
}

std::string MakeJobFolderName(const int job_index, const std::filesystem::path& descriptor_path, const float years,
                              const std::string& experiment_cli_id) {
  if (!experiment_cli_id.empty()) {
    return SanitizeJobFolderToken(experiment_cli_id) + "_job" + std::to_string(job_index);
  }
  std::ostringstream years_oss;
  years_oss << std::fixed << std::setprecision(2) << years;
  return SanitizeJobFolderToken(descriptor_path.stem().string()) + "_y" + years_oss.str() + "_job" +
         std::to_string(job_index);
}

/// kinDS writes timestamped siblings of the base path, e.g. meshing_statistics_<tag>_<n>_YYYYMMDD_….csv
std::filesystem::path FindLatestMeshingStatisticsCsv(const std::filesystem::path& job_dir) {
  std::filesystem::path best;
  std::filesystem::file_time_type best_time{};
  std::error_code ec;
  if (!std::filesystem::is_directory(job_dir, ec)) {
    return {};
  }
  for (const auto& entry : std::filesystem::directory_iterator(job_dir, ec)) {
    if (ec || !entry.is_regular_file(ec)) {
      continue;
    }
    const std::string name = entry.path().filename().string();
    if (entry.path().extension() != ".csv") {
      continue;
    }
    if (name.rfind("meshing_statistics", 0) != 0) {
      continue;
    }
    if (name.find("event_list") != std::string::npos || name.find("partial") != std::string::npos) {
      continue;
    }
    const auto write_time = entry.last_write_time(ec);
    if (ec) {
      continue;
    }
    if (best.empty() || write_time > best_time) {
      best = entry.path();
      best_time = write_time;
    }
  }
  return best;
}

/// Extract the CSV data line whose first column is "total" (header not included).
std::optional<std::string> ExtractMeshingStatisticsTotalsRow(const std::filesystem::path& stats_csv) {
  std::ifstream in(stats_csv);
  if (!in) {
    return std::nullopt;
  }
  std::string line;
  while (std::getline(in, line)) {
    if (line.rfind("total,", 0) == 0 || line == "total") {
      return line;
    }
  }
  return std::nullopt;
}

std::optional<std::string> ReadCsvHeaderLine(const std::filesystem::path& stats_csv) {
  std::ifstream in(stats_csv);
  if (!in) {
    return std::nullopt;
  }
  std::string header;
  if (!std::getline(in, header) || header.empty()) {
    return std::nullopt;
  }
  return header;
}

/// CSV kept open for the whole run; other processes may only read it (Windows share mode). Rows are appended
/// and flushed one at a time under a mutex so concurrent jobs never interleave.
class LockedCsvWriter {
 public:
  explicit LockedCsvWriter(const std::filesystem::path& path, const std::string& header = {})
#ifdef _WIN32
      : stream_(path, std::ios::out | std::ios::trunc, _SH_DENYWR)
#else
      : stream_(path, std::ios::out | std::ios::trunc)
#endif
  {
    if (!header.empty()) {
      stream_ << header << '\n' << std::flush;
      header_written_ = true;
    }
  }

  /// Writes `header` first if nothing has been written yet.
  void AppendRow(const std::string& row, const std::string& header = {}) {
    std::lock_guard lock(mutex_);
    if (!header_written_ && !header.empty()) {
      stream_ << header << '\n';
      header_written_ = true;
    }
    stream_ << row << '\n' << std::flush;
  }

 private:
  std::mutex mutex_;
  std::ofstream stream_;
  bool header_written_ = false;
};

void AppendMeshingStatisticsSummaryRow(LockedCsvWriter& summary, const std::filesystem::path& stats_csv,
                                       const std::string& job_id, const int job_index,
                                       const std::filesystem::path& descriptor_path, const float years,
                                       const int end_node_strands, const size_t strand_count,
                                       const std::string& input_hash, const bool succeeded) {
  const auto totals = ExtractMeshingStatisticsTotalsRow(stats_csv);
  if (!totals.has_value()) {
    return;
  }
  const auto stats_header = ReadCsvHeaderLine(stats_csv).value_or(
      "section_id,runtime_branch_id,runtime_s,strand_count,branch_count,segment_count,Subdivision,Section,"
      "Separation,Flip,Radius,Crossing,alpha,triangle_count,vertex_count,failure");
  std::ostringstream row;
  row << job_id << ',' << job_index << ',' << descriptor_path.generic_string() << ',' << years << ','
      << end_node_strands << ',' << strand_count << ',' << input_hash << ',' << (succeeded ? 1 : 0) << ','
      << totals.value();
  summary.AppendRow(
      row.str(),
      "job_id,job_index,descriptor,years,end_node_strands,growth_strand_count,input_hash,succeeded," + stats_header);
}

struct CliConfig {
  std::filesystem::path project_path;
  int count = 1;
  std::filesystem::path out_dir;
  uint32_t master_seed = 0;
  bool master_seed_from_cli = false;
  bool test_mode = false;

  std::filesystem::path descriptor;  // empty = random
  bool descriptor_from_cli = false;
  std::filesystem::path descriptor_dir = "TreeDescriptors/Basic";

  bool years_from_cli = false;
  float years = 0.f;
  float years_min = 2.f;
  float years_max = 8.f;

  bool end_node_strands_from_cli = false;
  int end_node_strands = 4;
  int end_node_strands_min = 4;
  int end_node_strands_max = 100;
  int max_strands = -1;  // only enforced in test mode (1000)

  float min_segment_length = 0.005f;
  float max_segment_length = 0.01f;

  std::string meshing = "kinetic";
  int mesh_workers = 4;
  int max_concurrent_mesh = 1;

  TreeBatchObjExportSettings obj{};
  TreeBatchMeshingSettings meshing_settings{};

  bool list_experiments = false;
  bool all_experiments = false;
  std::vector<std::string> experiment_cli_ids;
  bool alpha_cutoff_from_cli = false;
  bool branch_alpha_cutoff_from_cli = false;
  bool spline_tension_from_cli = false;
  bool min_segment_length_from_cli = false;
  bool max_segment_length_from_cli = false;
};

void PrintUsage() {
  std::cerr
      << "Usage: TreeBatchApp <options>\n"
      << "  Headless EcoSysLab batch: grow trees, Kinetic Voronoi mesh in-process, export OBJs.\n"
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
      << "  --meshing kinetic    --mesh-workers 4  --max-concurrent-mesh 1\n"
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
      << "  --mesh-workers N  --export-obj / --no-export-obj\n"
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
      << "  TreeBatchApp --experiment OakThickStump100\n"
      << "  TreeBatchApp --experiment OakThickStump100 --debug-svg\n"
      << "  TreeBatchApp --experiment SmallTrunk --start 15\n"
      << "  TreeBatchApp --experiment SmallTrunk --check-intersections\n"
      << "  TreeBatchApp --experiment SmallTrunk --incremental-meshes\n"
      << "  TreeBatchApp --experiment SmallTrunk --no-parallelize-branches\n"
      << "  TreeBatchApp --all-experiments --out D:/batch/experiments\n"
      << "  TreeBatchApp --list-experiments\n";
}

/// Exit codes from ParseArgs: run / show help (exit 0) / error (exit 1).
enum class ParseArgsResult { Run, Help, Error };

bool RequireValue(const int argc, char** argv, int& i, std::string& out) {
  if (i + 1 >= argc) {
    return false;
  }
  out = argv[++i];
  return true;
}

uint32_t MixSeed(const uint32_t master, const uint32_t job_index, const uint32_t salt) {
  uint32_t x = master ^ (job_index * 0x9E3779B9u) ^ (salt * 0x85EBCA6Bu);
  x ^= x >> 16;
  x *= 0x7FEB352Du;
  x ^= x >> 15;
  x *= 0x846CA68Bu;
  x ^= x >> 16;
  return x;
}

std::string TimestampNow() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
#ifdef _WIN32
  localtime_s(&tm, &t);
#else
  localtime_r(&t, &tm);
#endif
  std::ostringstream oss;
  oss << std::put_time(&tm, "%Y%m%d_%H%M%S");
  return oss.str();
}

ParseArgsResult ParseArgs(const int argc, char** argv, CliConfig& cfg, std::vector<std::string>& argv_record) {
  if (argc <= 1) {
    PrintUsage();
    return ParseArgsResult::Help;
  }

  for (int i = 1; i < argc; ++i) {
    argv_record.emplace_back(argv[i] ? argv[i] : "");
  }

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i] ? argv[i] : "";
    std::string value;
    auto need = [&](const char* name) -> bool {
      if (!RequireValue(argc, argv, i, value)) {
        std::cerr << name << " requires a value\n";
        return false;
      }
      return true;
    };

    if (arg == "--help" || arg == "-h") {
      PrintUsage();
      return ParseArgsResult::Help;
    }
    if (arg == "--project") {
      if (!need("--project"))
        return ParseArgsResult::Error;
      cfg.project_path = value;
    } else if (arg == "--count") {
      if (!need("--count"))
        return ParseArgsResult::Error;
      cfg.count = std::max(1, std::stoi(value));
    } else if (arg == "--out") {
      if (!need("--out"))
        return ParseArgsResult::Error;
      cfg.out_dir = value;
    } else if (arg == "--seed") {
      if (!need("--seed"))
        return ParseArgsResult::Error;
      cfg.master_seed = static_cast<uint32_t>(std::stoul(value));
      cfg.master_seed_from_cli = true;
    } else if (arg == "--test") {
      cfg.test_mode = true;
    } else if (arg == "--experiment") {
      if (!need("--experiment"))
        return ParseArgsResult::Error;
      cfg.experiment_cli_ids.push_back(value);
    } else if (arg == "--all-experiments") {
      cfg.all_experiments = true;
    } else if (arg == "--list-experiments") {
      cfg.list_experiments = true;
    } else if (arg == "--descriptor") {
      if (!need("--descriptor"))
        return ParseArgsResult::Error;
      cfg.descriptor = value;
      cfg.descriptor_from_cli = true;
    } else if (arg == "--descriptor-dir") {
      if (!need("--descriptor-dir"))
        return ParseArgsResult::Error;
      cfg.descriptor_dir = value;
    } else if (arg == "--years") {
      if (!need("--years"))
        return ParseArgsResult::Error;
      cfg.years = std::stof(value);
      cfg.years_from_cli = true;
    } else if (arg == "--years-min") {
      if (!need("--years-min"))
        return ParseArgsResult::Error;
      cfg.years_min = std::stof(value);
    } else if (arg == "--years-max") {
      if (!need("--years-max"))
        return ParseArgsResult::Error;
      cfg.years_max = std::stof(value);
    } else if (arg == "--end-node-strands") {
      if (!need("--end-node-strands"))
        return ParseArgsResult::Error;
      cfg.end_node_strands = std::stoi(value);
      cfg.end_node_strands_from_cli = true;
    } else if (arg == "--end-node-strands-min") {
      if (!need("--end-node-strands-min"))
        return ParseArgsResult::Error;
      cfg.end_node_strands_min = std::stoi(value);
    } else if (arg == "--end-node-strands-max") {
      if (!need("--end-node-strands-max"))
        return ParseArgsResult::Error;
      cfg.end_node_strands_max = std::stoi(value);
    } else if (arg == "--max-strands") {
      if (!need("--max-strands"))
        return ParseArgsResult::Error;
      cfg.max_strands = std::stoi(value);
    } else if (arg == "--min-segment-length") {
      if (!need("--min-segment-length"))
        return ParseArgsResult::Error;
      cfg.min_segment_length = std::stof(value);
      cfg.min_segment_length_from_cli = true;
    } else if (arg == "--max-segment-length") {
      if (!need("--max-segment-length"))
        return ParseArgsResult::Error;
      cfg.max_segment_length = std::stof(value);
      cfg.max_segment_length_from_cli = true;
    } else if (arg == "--meshing") {
      if (!need("--meshing"))
        return ParseArgsResult::Error;
      cfg.meshing = value;
    } else if (arg == "--alpha-cutoff") {
      if (!need("--alpha-cutoff"))
        return ParseArgsResult::Error;
      cfg.meshing_settings.alpha_cutoff = std::stod(value);
      cfg.alpha_cutoff_from_cli = true;
    } else if (arg == "--branch-alpha-cutoff") {
      if (!need("--branch-alpha-cutoff"))
        return ParseArgsResult::Error;
      cfg.meshing_settings.branch_alpha_cutoff = std::stod(value);
      cfg.branch_alpha_cutoff_from_cli = true;
    } else if (arg == "--look-ahead") {
      if (!need("--look-ahead"))
        return ParseArgsResult::Error;
      cfg.meshing_settings.look_ahead = static_cast<size_t>(std::stoull(value));
    } else if (arg == "--start") {
      if (!need("--start"))
        return ParseArgsResult::Error;
      cfg.meshing_settings.start_section = static_cast<size_t>(std::stoull(value));
    } else if (arg == "--spline-tension") {
      if (!need("--spline-tension"))
        return ParseArgsResult::Error;
      cfg.meshing_settings.spline_tension = std::stof(value);
      cfg.spline_tension_from_cli = true;
    } else if (arg == "--bark-smooth-iterations") {
      if (!need("--bark-smooth-iterations"))
        return ParseArgsResult::Error;
      cfg.meshing_settings.bark_smooth_iterations = std::stoi(value);
    } else if (arg == "--bark-smooth-strength") {
      if (!need("--bark-smooth-strength"))
        return ParseArgsResult::Error;
      cfg.meshing_settings.bark_smooth_strength = std::stof(value);
    } else if (arg == "--bark-smooth-lock-boundary") {
      cfg.meshing_settings.bark_smooth_lock_boundary = true;
    } else if (arg == "--no-bark-smooth-lock-boundary") {
      cfg.meshing_settings.bark_smooth_lock_boundary = false;
    } else if (arg == "--bark-smooth-uvs") {
      cfg.meshing_settings.bark_smooth_uvs = true;
    } else if (arg == "--no-bark-smooth-uvs") {
      cfg.meshing_settings.bark_smooth_uvs = false;
    } else if (arg == "--bark-subdivide") {
      cfg.meshing_settings.bark_subdivide = true;
    } else if (arg == "--no-bark-subdivide") {
      cfg.meshing_settings.bark_subdivide = false;
    } else if (arg == "--collect-meshing-statistics") {
      cfg.meshing_settings.collect_meshing_statistics = true;
    } else if (arg == "--no-collect-meshing-statistics") {
      cfg.meshing_settings.collect_meshing_statistics = false;
    } else if (arg == "--debug-svg" || arg == "--debug-files") {
      cfg.meshing_settings.debug_svg = true;
    } else if (arg == "--check-intersections") {
      cfg.meshing_settings.check_intersections = true;
    } else if (arg == "--incremental-meshes") {
      cfg.meshing_settings.export_incremental_meshes = true;
    } else if (arg == "--parallelize-branches") {
      cfg.meshing_settings.parallelize_independent_runtime_branches = true;
    } else if (arg == "--no-parallelize-branches") {
      cfg.meshing_settings.parallelize_independent_runtime_branches = false;
    } else if (arg == "--flush-statistics-each-section") {
      cfg.meshing_settings.flush_statistics_each_section = true;
    } else if (arg == "--store-mesh-metadata") {
      cfg.meshing_settings.store_mesh_metadata = true;
    } else if (arg == "--no-store-mesh-metadata") {
      cfg.meshing_settings.store_mesh_metadata = false;
    } else if (arg == "--hinge-only-profile-plane-mix") {
      cfg.meshing_settings.hinge_only_profile_plane_mix = true;
    } else if (arg == "--mesh-workers") {
      if (!need("--mesh-workers"))
        return ParseArgsResult::Error;
      cfg.mesh_workers = std::max(1, std::stoi(value));
    } else if (arg == "--max-concurrent-mesh") {
      if (!need("--max-concurrent-mesh"))
        return ParseArgsResult::Error;
      cfg.max_concurrent_mesh = std::max(1, std::stoi(value));
    } else if (arg == "--export-obj") {
      cfg.obj.export_obj = true;
    } else if (arg == "--no-export-obj") {
      cfg.obj.export_obj = false;
    } else if (arg == "--export-bark-obj") {
      cfg.obj.export_bark = true;
    } else if (arg == "--no-export-bark-obj") {
      cfg.obj.export_bark = false;
    } else if (arg == "--export-full-combined-obj") {
      cfg.obj.export_full_combined = true;
    } else if (arg == "--no-export-full-combined-obj") {
      cfg.obj.export_full_combined = false;
    } else if (arg == "--export-full-by-segment-obj") {
      cfg.obj.export_full_by_segment = true;
    } else if (arg == "--no-export-full-by-segment-obj") {
      cfg.obj.export_full_by_segment = false;
    } else if (arg == "--export-smoothing") {
      cfg.obj.export_smoothing = true;
    } else if (arg == "--no-export-smoothing") {
      cfg.obj.export_smoothing = false;
    } else if (arg == "--separate-bark-obj-group") {
      cfg.obj.separate_bark_obj_group = true;
    } else if (arg == "--no-separate-bark-obj-group") {
      cfg.obj.separate_bark_obj_group = false;
    } else if (arg == "--headless" || arg == "--editor" || arg == "--player" || arg == "--application-mode" ||
               arg == "--mode") {
      // Ignore shared app-mode flags if passed; TreeBatchApp is always headless.
      if (arg == "--application-mode" || arg == "--mode") {
        if (i + 1 < argc) {
          ++i;
        }
      }
    } else {
      std::cerr << "Unknown argument: " << arg << "\n";
      PrintUsage();
      return ParseArgsResult::Error;
    }
  }

  if (cfg.meshing != "kinetic") {
    std::cerr << "--meshing only supports 'kinetic' in v1 (got '" << cfg.meshing << "')\n";
    return ParseArgsResult::Error;
  }
  if (cfg.end_node_strands_from_cli && cfg.end_node_strands < 4) {
    std::cerr << "--end-node-strands must be >= 4\n";
    return ParseArgsResult::Error;
  }
  if (cfg.end_node_strands_min < 4) {
    std::cerr << "--end-node-strands-min must be >= 4\n";
    return ParseArgsResult::Error;
  }
  if (cfg.end_node_strands_max < cfg.end_node_strands_min) {
    std::cerr << "--end-node-strands-max must be >= min\n";
    return ParseArgsResult::Error;
  }

  if (cfg.test_mode) {
    cfg.years_min = std::min(cfg.years_min, 2.f);
    cfg.years_max = std::min(cfg.years_max, 2.f);
    if (cfg.years_from_cli) {
      cfg.years = std::min(cfg.years, 2.f);
    }
    if (!cfg.years_from_cli) {
      cfg.years_min = 0.5f;
      cfg.years_max = 2.f;
    }
    if (!cfg.end_node_strands_from_cli) {
      cfg.end_node_strands_min = 4;
      cfg.end_node_strands_max = std::min(cfg.end_node_strands_max, 40);
    }
    if (cfg.max_strands < 0) {
      cfg.max_strands = 1000;
    }
  }

  if (!cfg.master_seed_from_cli) {
    cfg.master_seed = std::random_device{}();
  }
  return ParseArgsResult::Run;
}

json ConfigToJson(const CliConfig& cfg, const std::vector<std::string>& argv_record,
                  const std::vector<std::filesystem::path>& pool) {
  json j;
  j["argv"] = argv_record;
  j["master_seed"] = cfg.master_seed;
  j["master_seed_from_cli"] = cfg.master_seed_from_cli;
  j["configuration"] = cfg.test_mode ? "test" : "production";
  j["test"] = cfg.test_mode;
  j["years_min"] = cfg.years_min;
  j["years_max"] = cfg.years_max;
  j["end_node_strands_min"] = cfg.end_node_strands_min;
  j["end_node_strands_max"] = cfg.end_node_strands_max;
  j["max_strands"] = cfg.max_strands;
  j["count"] = cfg.count;
  j["project"] = cfg.project_path.generic_string();
  j["out"] = cfg.out_dir.generic_string();
  j["descriptor_dir"] = cfg.descriptor_dir.generic_string();
  j["descriptor_pool"] = json::array();
  for (const auto& p : pool) {
    j["descriptor_pool"].push_back(p.generic_string());
  }
  j["meshing"] = cfg.meshing;
  j["experiments"] = cfg.experiment_cli_ids;
  j["all_experiments"] = cfg.all_experiments;
  j["alpha_cutoff"] = cfg.meshing_settings.alpha_cutoff;
  j["branch_alpha_cutoff"] = cfg.meshing_settings.branch_alpha_cutoff;
  j["look_ahead"] = cfg.meshing_settings.look_ahead;
  j["start_section"] = cfg.meshing_settings.start_section;
  j["spline_tension"] = cfg.meshing_settings.spline_tension;
  j["bark_smooth_iterations"] = cfg.meshing_settings.bark_smooth_iterations;
  j["bark_smooth_strength"] = cfg.meshing_settings.bark_smooth_strength;
  j["bark_smooth_lock_boundary"] = cfg.meshing_settings.bark_smooth_lock_boundary;
  j["bark_smooth_uvs"] = cfg.meshing_settings.bark_smooth_uvs;
  j["bark_subdivide"] = cfg.meshing_settings.bark_subdivide;
  j["collect_meshing_statistics"] = cfg.meshing_settings.collect_meshing_statistics;
  j["debug_svg"] = cfg.meshing_settings.debug_svg;
  j["check_intersections"] = cfg.meshing_settings.check_intersections;
  j["incremental_meshes"] = cfg.meshing_settings.export_incremental_meshes;
  j["parallelize_independent_runtime_branches"] = cfg.meshing_settings.parallelize_independent_runtime_branches;
  j["mesh_workers"] = cfg.mesh_workers;
  j["obj"] = {{"export_obj", cfg.obj.export_obj},
              {"export_bark", cfg.obj.export_bark},
              {"export_full_combined", cfg.obj.export_full_combined},
              {"export_full_by_segment", cfg.obj.export_full_by_segment},
              {"export_smoothing", cfg.obj.export_smoothing},
              {"separate_bark_obj_group", cfg.obj.separate_bark_obj_group}};
  return j;
}

void PumpUntilGrowthDone(Application& application, const EcoSysLabLayer& layer) {
  while (layer.IsAutoGrowing()) {
    if (!application.Loop()) {
      break;
    }
  }
}

}  // namespace

EVOENGINE_PACKAGE_EXPORT void EcoSysLabPrintTreeBatchUsage() {
  PrintUsage();
}

EVOENGINE_PACKAGE_EXPORT int EcoSysLabRunTreeBatch(const int argc, char** argv) {
  // Host (TreeBatchApp) owns Application Initialize/Terminate with EcoSysLab loaded from Packages/.
  auto& application = ApplicationContext::Get();
  if (application.GetApplicationStatus() == Application::ExecutionStatus::Uninitialized) {
    std::cerr << "EcoSysLabRunTreeBatch requires an initialized Application with EcoSysLab loaded\n";
    return 1;
  }

  CliConfig cfg;
  std::vector<std::string> argv_record;
  try {
    const ParseArgsResult parse_result = ParseArgs(argc, argv, cfg, argv_record);
    if (parse_result == ParseArgsResult::Help) {
      return 0;
    }
    if (parse_result == ParseArgsResult::Error) {
      return 1;
    }
  } catch (const std::exception& ex) {
    std::cerr << "Argument parse error: " << ex.what() << "\n";
    return 1;
  }

  if (cfg.project_path.empty()) {
    cfg.project_path = application.GetApplicationInfo().project_path;
  }

  const auto experiments_dir = VolumetricTreeExperimentsDirectoryFromProject(cfg.project_path);
  const auto available_experiments = LoadVolumetricTreeExperimentsFromDirectory(experiments_dir);
  if (cfg.list_experiments) {
    if (available_experiments.empty()) {
      std::cerr << "No YAML experiments in " << experiments_dir.string() << "\n";
      return 1;
    }
    for (const auto& experiment : available_experiments) {
      std::cout << experiment.cli_id << '\t' << experiment.display_name << '\t';
      if (experiment.growth_iterations > 0) {
        std::cout << "iterations=" << experiment.growth_iterations;
      } else {
        std::cout << "years=" << experiment.growth_years;
      }
      std::cout << "\tstrands=" << experiment.end_node_strands << "\talpha=" << experiment.alpha_cutoff << '\n';
    }
    return 0;
  }

  std::vector<VolumetricTreeExperiment> selected_experiments;
  if (cfg.all_experiments) {
    selected_experiments = available_experiments;
    if (selected_experiments.empty()) {
      std::cerr << "No YAML experiments in " << experiments_dir.string() << "\n";
      return 1;
    }
  } else {
    for (const auto& cli_id : cfg.experiment_cli_ids) {
      const auto it = std::find_if(available_experiments.begin(), available_experiments.end(),
                                   [&](const VolumetricTreeExperiment& experiment) {
                                     return experiment.cli_id == cli_id;
                                   });
      if (it == available_experiments.end()) {
        std::cerr << "Unknown experiment '" << cli_id << "'. Use --list-experiments.\n";
        return 1;
      }
      selected_experiments.push_back(*it);
    }
  }
  const bool using_experiments = !selected_experiments.empty();

  const auto eco = application.GetLayer<EcoSysLabLayer>();
  if (!eco) {
    std::cerr << "EcoSysLabLayer missing; ensure EcoSysLab package is loaded\n";
    return 1;
  }
  eco->SetDemoGrowthEnabled(false);

  if (cfg.out_dir.empty()) {
    cfg.out_dir = cfg.project_path.parent_path() / "Metadata" / "batch_jobs" / TimestampNow();
  }
  std::error_code ec;
  std::filesystem::create_directories(cfg.out_dir, ec);
  if (ec) {
    std::cerr << "Failed to create out dir: " << cfg.out_dir.string() << "\n";
    return 1;
  }

  const auto pool =
      using_experiments ? std::vector<std::filesystem::path>{} : ListBatchTreeDescriptors(cfg.descriptor_dir);
  if (!using_experiments && !cfg.descriptor_from_cli && pool.empty()) {
    std::cerr << "No .tree descriptors in pool " << cfg.descriptor_dir.string() << "\n";
    return 1;
  }

  {
    std::ofstream run_cfg(cfg.out_dir / "run_config.json");
    run_cfg << ConfigToJson(cfg, argv_record, pool).dump(2);
  }

  LockedCsvWriter catalog(cfg.out_dir / "catalog.csv",
                          "job_id,descriptor,descriptor_source,years,years_source,end_node_strands,"
                          "end_node_strands_source,job_seed,growth_seed,subdivision_seed,strand_count,input_hash,"
                          "succeeded,mesh_buffer,error");
  LockedCsvWriter stats_summary(cfg.out_dir / "meshing_statistics_summary.csv");

  application.Start(false);

  int failures = 0;
  const std::filesystem::path working_dir = cfg.project_path.parent_path();
  const int job_count = using_experiments ? static_cast<int>(selected_experiments.size()) : cfg.count;

  for (int job_index = 0; job_index < job_count; ++job_index) {
    const uint32_t job_seed = MixSeed(cfg.master_seed, static_cast<uint32_t>(job_index), 1u);
    uint32_t growth_seed = MixSeed(cfg.master_seed, static_cast<uint32_t>(job_index), 2u);
    const uint32_t subdivision_seed = MixSeed(cfg.master_seed, static_cast<uint32_t>(job_index), 3u);
    std::mt19937 rng(job_seed);

    const VolumetricTreeExperiment* experiment =
        using_experiments ? &selected_experiments[static_cast<size_t>(job_index)] : nullptr;

    std::string descriptor_source = "cli";
    std::filesystem::path descriptor_path = cfg.descriptor;
    std::string years_source = "cli";
    float years = cfg.years;
    int growth_iterations = 0;
    std::string strands_source = "cli";
    int end_node_strands = cfg.end_node_strands;

    if (experiment) {
      descriptor_path = experiment->tree_descriptor_path;
      descriptor_source = "experiment";
      if (!cfg.years_from_cli) {
        years = experiment->growth_years;
        growth_iterations = experiment->growth_iterations;
        years_source = "experiment";
      }
      if (!cfg.end_node_strands_from_cli) {
        end_node_strands = experiment->end_node_strands;
        strands_source = "experiment";
      }
      if (!cfg.alpha_cutoff_from_cli) {
        cfg.meshing_settings.alpha_cutoff = experiment->alpha_cutoff;
      }
      if (!cfg.branch_alpha_cutoff_from_cli) {
        cfg.meshing_settings.branch_alpha_cutoff = experiment->branch_alpha_cutoff;
      }
      if (!cfg.spline_tension_from_cli) {
        cfg.meshing_settings.spline_tension = experiment->spline_tension;
      }
      if (!cfg.min_segment_length_from_cli) {
        cfg.min_segment_length = experiment->min_segment_length;
      }
      if (!cfg.max_segment_length_from_cli) {
        cfg.max_segment_length = experiment->max_segment_length;
      }
      if (!cfg.master_seed_from_cli) {
        growth_seed = static_cast<uint32_t>(experiment->seed);
      }
    } else {
      if (!cfg.descriptor_from_cli) {
        std::uniform_int_distribution<size_t> pick(0, pool.size() - 1);
        descriptor_path = pool[pick(rng)];
        descriptor_source = "random";
      }
      if (!cfg.years_from_cli) {
        std::uniform_real_distribution<float> years_dist(cfg.years_min, cfg.years_max);
        years = years_dist(rng);
        years_source = "random";
      }
      if (!cfg.end_node_strands_from_cli) {
        std::uniform_int_distribution<int> strands_dist(cfg.end_node_strands_min, cfg.end_node_strands_max);
        end_node_strands = strands_dist(rng);
        strands_source = "random";
      }
    }

    const std::string job_id =
        MakeJobFolderName(job_index, descriptor_path, years, experiment ? experiment->cli_id : std::string{});
    const std::filesystem::path job_dir = cfg.out_dir / job_id;
    std::filesystem::create_directories(job_dir, ec);

    json job_inputs;
    job_inputs["job_index"] = job_index;
    job_inputs["job_id"] = job_id;
    job_inputs["job_seed"] = job_seed;
    job_inputs["growth_seed"] = growth_seed;
    job_inputs["subdivision_seed"] = subdivision_seed;
    job_inputs["descriptor"] = descriptor_path.generic_string();
    job_inputs["descriptor_source"] = descriptor_source;
    job_inputs["years"] = years;
    job_inputs["years_source"] = years_source;
    job_inputs["growth_iterations"] = growth_iterations;
    if (experiment) {
      job_inputs["experiment"] = experiment->cli_id;
    }
    job_inputs["end_node_strands"] = end_node_strands;
    job_inputs["end_node_strands_source"] = strands_source;
    job_inputs["min_segment_length"] = cfg.min_segment_length;
    job_inputs["max_segment_length"] = cfg.max_segment_length;
    job_inputs["alpha_cutoff"] = cfg.meshing_settings.alpha_cutoff;
    job_inputs["branch_alpha_cutoff"] = cfg.meshing_settings.branch_alpha_cutoff;
    job_inputs["look_ahead"] = cfg.meshing_settings.look_ahead;
    job_inputs["start_section"] = cfg.meshing_settings.start_section;
    job_inputs["mesh_workers"] = cfg.mesh_workers;
    job_inputs["meshing"] = cfg.meshing;
    job_inputs["max_strands"] = cfg.max_strands;
    job_inputs["test"] = cfg.test_mode;

    bool succeeded = false;
    std::string error;
    std::string input_hash;
    size_t strand_count = 0;
    std::filesystem::path mesh_buffer_bin;

    ApplyTreeBatchMeshingSettings(cfg.meshing_settings);

    try {
      const auto descriptor = LoadTreeDescriptorForBatch(descriptor_path);
      if (!descriptor) {
        throw std::runtime_error("Failed to load descriptor " + descriptor_path.string());
      }

      Entity tree_entity{};
      if (!BeginBatchTreeGrowth(descriptor, years, growth_iterations, static_cast<int>(growth_seed), end_node_strands,
                                tree_entity, &error, experiment)) {
        throw std::runtime_error(error.empty() ? "BeginBatchTreeGrowth failed" : error);
      }
      if (experiment) {
        ApplyTreeBatchMeshingSettings(cfg.meshing_settings);
      }
      PumpUntilGrowthDone(application, *eco);

      StrandModel strand_model;
      const int max_strands_cap = cfg.test_mode ? cfg.max_strands : -1;
      if (!FinishBatchTreeGrowth(tree_entity, strand_model, strand_count, max_strands_cap, &error)) {
        throw std::runtime_error(error.empty() ? "FinishBatchTreeGrowth failed" : error);
      }
      job_inputs["strand_count"] = strand_count;

      DynamicStrandsInitializeParameters init{};
      init.min_segment_length = cfg.min_segment_length;
      init.max_segment_length = cfg.max_segment_length;
      init.root_transform = application.GetActiveScene()->GetDataComponent<GlobalTransform>(tree_entity);
      init.meshing_type = MeshingType::KineticVoronoi;

      const auto stats_csv_base = job_dir / "meshing_statistics.csv";
      job_inputs["meshing_statistics_base"] = stats_csv_base.generic_string();
      if (cfg.meshing_settings.debug_svg) {
        job_inputs["debug_svg"] = (job_dir / "debug_svg").generic_string();
      }
      job_inputs["check_intersections"] = cfg.meshing_settings.check_intersections;
      if (cfg.meshing_settings.check_intersections) {
        job_inputs["intersection_errors"] = (job_dir / "intersection_errors.csv").generic_string();
      }
      if (cfg.meshing_settings.export_incremental_meshes) {
        job_inputs["incremental_meshes"] = (job_dir / "incremental_meshes").generic_string();
      }
      job_inputs["parallelize_independent_runtime_branches"] =
          cfg.meshing_settings.parallelize_independent_runtime_branches;
      std::shared_ptr<DynamicStrands> dynamic_strands;
      if (!RunBatchKineticMeshing(strand_model, init, static_cast<int>(subdivision_seed), "TreeBatchApp " + job_id,
                                  job_id, stats_csv_base, cfg.mesh_workers, dynamic_strands, input_hash, &error)) {
        throw std::runtime_error(error.empty() ? "RunBatchKineticMeshing failed" : error);
      }
      job_inputs["input_hash"] = input_hash;

      mesh_buffer_bin = working_dir / "MeshBuffers" / (input_hash + ".bin");
      job_inputs["mesh_buffer"] = mesh_buffer_bin.generic_string();

      if (!ExportBatchObjs(dynamic_strands, mesh_buffer_bin, job_dir, cfg.obj, &error)) {
        throw std::runtime_error(error.empty() ? "OBJ export failed" : error);
      }

      succeeded = true;
    } catch (const std::exception& ex) {
      error = ex.what();
      succeeded = false;
      ++failures;
      std::cerr << "TreeBatch job " << job_id << " failed: " << error << "\n";
    }

    const auto stats_csv = FindLatestMeshingStatisticsCsv(job_dir);
    if (!stats_csv.empty()) {
      job_inputs["meshing_statistics"] = stats_csv.generic_string();
      AppendMeshingStatisticsSummaryRow(stats_summary, stats_csv, job_id, job_index, descriptor_path, years,
                                        end_node_strands, strand_count, input_hash, succeeded);
    } else if (cfg.meshing_settings.collect_meshing_statistics) {
      // Cache-hit remesh skip or failed meshing leaves no per-tree CSV.
      EVOENGINE_WARNING("TreeBatch: no meshing_statistics*.csv in " << job_dir.string());
    }

    job_inputs["succeeded"] = succeeded;
    job_inputs["error"] = error;
    if (cfg.obj.export_obj) {
      job_inputs["bark_obj"] = (job_dir / "bark.obj").generic_string();
      job_inputs["full_combined_obj"] = (job_dir / "full_combined.obj").generic_string();
      job_inputs["full_by_segment_obj"] = (job_dir / "full_by_segment.obj").generic_string();
    }
    {
      std::ofstream ji(job_dir / "job_inputs.json");
      ji << job_inputs.dump(2);
    }

    std::ostringstream catalog_row;
    catalog_row << job_id << ',' << descriptor_path.generic_string() << ',' << descriptor_source << ',' << years << ','
                << years_source << ',' << end_node_strands << ',' << strands_source << ',' << job_seed << ','
                << growth_seed << ',' << subdivision_seed << ',' << strand_count << ',' << input_hash << ','
                << (succeeded ? "1" : "0") << ',' << mesh_buffer_bin.generic_string() << ',' << '"' << error << '"';
    catalog.AppendRow(catalog_row.str());
  }

  std::cout << "TreeBatchApp finished: " << (job_count - failures) << "/" << job_count
            << " succeeded. Out: " << cfg.out_dir.string() << "\n";
  return failures == 0 ? 0 : 2;
}
