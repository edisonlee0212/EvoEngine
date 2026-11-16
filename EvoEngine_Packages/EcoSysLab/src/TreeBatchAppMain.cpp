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
#include <thread>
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

/// Growth years for CSV output; always with decimals (e.g. "4.0000", "1.7181").
std::string FormatYears(const float years) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4) << years;
  return oss.str();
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

/// CSV appended one row at a time: each row opens, writes and closes the file, so finished jobs show up immediately
/// and another program (e.g. a spreadsheet viewer) may open it meanwhile. Rows that cannot be written because the file
/// is locked stay queued, are retried on the next append and at destruction, and are reported instead of dropped.
class LockedCsvWriter {
 public:
  explicit LockedCsvWriter(std::filesystem::path path, const std::string& header = {}) : path_(std::move(path)) {
    std::ofstream truncate(path_, std::ios::out | std::ios::trunc);
    if (!header.empty()) {
      header_ = header;
      pending_.push_back(header);
      header_written_ = true;
      Flush();
    }
  }

  ~LockedCsvWriter() {
    std::lock_guard lock(mutex_);
    // Give a viewer holding the file up to 10 s, then save the rows next to it instead of losing them.
    for (int attempt = 0; attempt < 20 && !Flush(); ++attempt) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    if (!pending_.empty()) {
      std::filesystem::path fallback = path_;
      fallback.replace_extension(".unwritten.csv");
      std::ofstream out(fallback, std::ios::out | std::ios::trunc);
      if (pending_.front() != header_) {
        out << header_ << '\n';
      }
      for (const std::string& line : pending_) {
        out << line << '\n';
      }
      std::cerr << "TreeBatch: " << path_.string() << " stayed locked; " << pending_.size() << " row(s) saved to "
                << fallback.string() << "\n";
    }
  }

  /// Writes `header` first if nothing has been written yet.
  void AppendRow(const std::string& row, const std::string& header = {}) {
    std::lock_guard lock(mutex_);
    if (!header_written_ && !header.empty()) {
      header_ = header;
      pending_.push_back(header);
      header_written_ = true;
    }
    pending_.push_back(row);
    if (!Flush()) {
      std::cerr << "TreeBatch: " << path_.filename().string() << " is locked; " << pending_.size()
                << " row(s) queued for retry\n";
    }
  }

 private:
  /// Appends all queued rows; returns false (keeping them queued) if the file cannot be written.
  bool Flush() {
    if (pending_.empty()) {
      return true;
    }
    std::ostringstream text;
    for (const std::string& line : pending_) {
      text << line << '\n';
    }
#ifdef _WIN32
    std::ofstream out(path_, std::ios::out | std::ios::app, _SH_DENYWR);
#else
    std::ofstream out(path_, std::ios::out | std::ios::app);
#endif
    if (!(out << text.str() << std::flush)) {
      return false;
    }
    pending_.clear();
    return true;
  }

  std::filesystem::path path_;
  std::mutex mutex_;
  std::vector<std::string> pending_;
  std::string header_;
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
  row << job_id << ',' << job_index << ',' << descriptor_path.generic_string() << ',' << FormatYears(years) << ','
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
  int job_processes = 0;           // 0 = run jobs in this process; N > 0 = up to N TreeBatchApp child processes
  int worker_job = -1;             // internal: run only this job index (child of --job-processes)
  bool master_seed_fixed = false;  // internal: seed handed down by the parent, not a CLI --seed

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
    } else if (arg == "--recompute-segment-pairs") {
      cfg.meshing_settings.recompute_segment_pairs = true;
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
    } else if (arg == "--job-processes") {
      if (!need("--job-processes"))
        return ParseArgsResult::Error;
      cfg.job_processes = std::max(0, std::stoi(value));
    } else if (arg == "--worker-job") {
      if (!need("--worker-job"))
        return ParseArgsResult::Error;
      cfg.worker_job = std::stoi(value);
    } else if (arg == "--worker-master-seed") {
      if (!need("--worker-master-seed"))
        return ParseArgsResult::Error;
      cfg.master_seed = static_cast<uint32_t>(std::stoul(value));
      cfg.master_seed_fixed = true;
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

  if (!cfg.master_seed_from_cli && !cfg.master_seed_fixed) {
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
  j["job_processes"] = cfg.job_processes;
  j["obj"] = {{"export_obj", cfg.obj.export_obj},
              {"export_bark", cfg.obj.export_bark},
              {"export_full_combined", cfg.obj.export_full_combined},
              {"export_full_by_segment", cfg.obj.export_full_by_segment},
              {"export_smoothing", cfg.obj.export_smoothing},
              {"separate_bark_obj_group", cfg.obj.separate_bark_obj_group}};
  return j;
}

/// One batch job: run in this process (@ref RunBatchJobInProcess) or by a TreeBatchApp child (--worker-job).
struct BatchJob {
  int index = 0;
  std::string id;
  std::filesystem::path dir;
  const VolumetricTreeExperiment* experiment = nullptr;
  std::filesystem::path descriptor_path;
  std::string descriptor_source = "cli";
  std::string years_source = "cli";
  std::string strands_source = "cli";
  float years = 0.f;
  int growth_iterations = 0;
  int end_node_strands = 0;
  uint32_t job_seed = 0;
  uint32_t growth_seed = 0;
  uint32_t subdivision_seed = 0;
  size_t strand_count = 0;
  std::string input_hash;
  std::filesystem::path mesh_buffer_bin;
  bool succeeded = false;
  std::string error;
  json inputs;
  PrecomputeWorkerProcess process;  // child process when dispatched
};

/// Derive job @p index's inputs from the master seed (identical in parent and child). Experiment
/// overrides are applied to @p cfg, as they were before jobs could run in child processes.
BatchJob PrepareBatchJob(CliConfig& cfg, const int index, const std::vector<VolumetricTreeExperiment>& experiments,
                         const std::vector<std::filesystem::path>& pool) {
  BatchJob job;
  job.index = index;
  job.job_seed = MixSeed(cfg.master_seed, static_cast<uint32_t>(index), 1u);
  job.growth_seed = MixSeed(cfg.master_seed, static_cast<uint32_t>(index), 2u);
  job.subdivision_seed = MixSeed(cfg.master_seed, static_cast<uint32_t>(index), 3u);
  std::mt19937 rng(job.job_seed);

  job.experiment = experiments.empty() ? nullptr : &experiments[static_cast<size_t>(index)];
  job.descriptor_path = cfg.descriptor;
  job.years = cfg.years;
  job.end_node_strands = cfg.end_node_strands;

  if (const VolumetricTreeExperiment* experiment = job.experiment) {
    job.descriptor_path = experiment->tree_descriptor_path;
    job.descriptor_source = "experiment";
    if (!cfg.years_from_cli) {
      job.years = experiment->growth_years;
      job.growth_iterations = experiment->growth_iterations;
      job.years_source = "experiment";
    }
    if (!cfg.end_node_strands_from_cli) {
      job.end_node_strands = experiment->end_node_strands;
      job.strands_source = "experiment";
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
      job.growth_seed = static_cast<uint32_t>(experiment->seed);
    }
  } else {
    if (!cfg.descriptor_from_cli) {
      std::uniform_int_distribution<size_t> pick(0, pool.size() - 1);
      job.descriptor_path = pool[pick(rng)];
      job.descriptor_source = "random";
    }
    if (!cfg.years_from_cli) {
      std::uniform_real_distribution<float> years_dist(cfg.years_min, cfg.years_max);
      job.years = years_dist(rng);
      job.years_source = "random";
    }
    if (!cfg.end_node_strands_from_cli) {
      std::uniform_int_distribution<int> strands_dist(cfg.end_node_strands_min, cfg.end_node_strands_max);
      job.end_node_strands = strands_dist(rng);
      job.strands_source = "random";
    }
  }

  job.id =
      MakeJobFolderName(index, job.descriptor_path, job.years, job.experiment ? job.experiment->cli_id : std::string{});
  job.dir = cfg.out_dir / job.id;
  std::error_code ec;
  std::filesystem::create_directories(job.dir, ec);

  json& inputs = job.inputs;
  inputs["job_index"] = index;
  inputs["job_id"] = job.id;
  inputs["job_seed"] = job.job_seed;
  inputs["growth_seed"] = job.growth_seed;
  inputs["subdivision_seed"] = job.subdivision_seed;
  inputs["descriptor"] = job.descriptor_path.generic_string();
  inputs["descriptor_source"] = job.descriptor_source;
  inputs["years"] = job.years;
  inputs["years_source"] = job.years_source;
  inputs["growth_iterations"] = job.growth_iterations;
  if (job.experiment) {
    inputs["experiment"] = job.experiment->cli_id;
  }
  inputs["end_node_strands"] = job.end_node_strands;
  inputs["end_node_strands_source"] = job.strands_source;
  inputs["min_segment_length"] = cfg.min_segment_length;
  inputs["max_segment_length"] = cfg.max_segment_length;
  inputs["alpha_cutoff"] = cfg.meshing_settings.alpha_cutoff;
  inputs["branch_alpha_cutoff"] = cfg.meshing_settings.branch_alpha_cutoff;
  inputs["look_ahead"] = cfg.meshing_settings.look_ahead;
  inputs["start_section"] = cfg.meshing_settings.start_section;
  inputs["mesh_workers"] = cfg.mesh_workers;
  inputs["meshing"] = cfg.meshing;
  inputs["max_strands"] = cfg.max_strands;
  inputs["test"] = cfg.test_mode;
  return job;
}

std::string CsvQuote(std::string value) {
  std::replace(value.begin(), value.end(), '\n', ' ');
  std::replace(value.begin(), value.end(), '\r', ' ');
  std::string out = "\"";
  for (const char c : value) {
    out += c == '"' ? "\"\"" : std::string(1, c);
  }
  return out + '"';
}

/// Last line of @p path containing @p needle, capped for CSV notes. '\r' progress-bar updates count as lines.
std::string LastLogLine(const std::filesystem::path& path, const std::string& needle) {
  std::ifstream in(path);
  std::string line;
  std::string last;
  while (std::getline(in, line)) {
    std::istringstream segments(line);
    std::string segment;
    while (std::getline(segments, segment, '\r')) {
      if (segment.find(needle) != std::string::npos) {
        last = segment;
      }
    }
  }
  constexpr size_t kMaxLength = 300;
  return last.size() > kMaxLength ? last.substr(0, kMaxLength) + "..." : last;
}

/// Child exited: adopt the results it wrote to job_inputs.json, or turn a crash into a catalog note.
void CompleteChildJob(BatchJob& job, const PrecomputeWorkerPollResult& poll) {
  const bool exited_normally =
      poll.status == PrecomputeWorkerPollStatus::Exited && (poll.exit_code == 0 || poll.exit_code == 2);
  try {
    std::ifstream in(job.dir / "job_inputs.json");
    const json child = json::parse(in);
    if (exited_normally && child.contains("succeeded")) {
      job.inputs = child;
      job.succeeded = child.value("succeeded", false);
      job.error = child.value("error", std::string{});
      job.strand_count = child.value("strand_count", size_t{0});
      job.input_hash = child.value("input_hash", std::string{});
      job.mesh_buffer_bin = child.value("mesh_buffer", std::string{});
      return;
    }
  } catch (const std::exception&) {
    // Missing or partial job_inputs.json: the child died before finishing the job.
  }
  job.succeeded = false;
  job.error = poll.status == PrecomputeWorkerPollStatus::Lost
                  ? "Job process lost"
                  : "Job process exited with code " + std::to_string(poll.exit_code);
  // Last kinDS / EvoEngine error before the crash.
  std::string detail = LastLogLine(job.dir / "job.log", "ERROR");
  if (detail.empty()) {
    detail = LastLogLine(job.dir / "job.log", "Error");
  }
  job.error += (detail.empty() ? "" : ": " + detail) + " (see job.log)";
}

/// Record results (and the job's meshing statistics CSV) in <job>/job_inputs.json.
void WriteJobInputs(BatchJob& job, const CliConfig& cfg) {
  const auto stats_csv = FindLatestMeshingStatisticsCsv(job.dir);
  if (!stats_csv.empty()) {
    job.inputs["meshing_statistics"] = stats_csv.generic_string();
  } else if (cfg.meshing_settings.collect_meshing_statistics) {
    // Cache-hit remesh skip or failed meshing leaves no per-tree CSV.
    EVOENGINE_WARNING("TreeBatch: no meshing_statistics*.csv in " << job.dir.string());
  }
  job.inputs["succeeded"] = job.succeeded;
  job.inputs["error"] = job.error;
  if (cfg.obj.export_obj) {
    job.inputs["bark_obj"] = (job.dir / "bark.obj").generic_string();
    job.inputs["full_combined_obj"] = (job.dir / "full_combined.obj").generic_string();
    job.inputs["full_by_segment_obj"] = (job.dir / "full_by_segment.obj").generic_string();
  }
  // Write to a temporary file and rename, so a failed write never leaves a truncated job_inputs.json.
  const std::filesystem::path path = job.dir / "job_inputs.json";
  const std::filesystem::path tmp = job.dir / "job_inputs.json.tmp";
  bool written = false;
  {
    std::ofstream ji(tmp, std::ios::out | std::ios::trunc);
    written = static_cast<bool>(ji << job.inputs.dump(2) << std::flush);
  }
  std::error_code ec;
  if (written) {
    std::filesystem::rename(tmp, path, ec);
  }
  if (!written || ec) {
    EVOENGINE_WARNING("TreeBatch: could not write " << path.string() << (ec ? ": " + ec.message() : std::string{}));
  }
}

/// Append the job's catalog and meshing-summary rows (parent process only).
void AppendJobRows(const BatchJob& job, LockedCsvWriter& catalog, LockedCsvWriter& stats_summary) {
  if (job.inputs.contains("meshing_statistics")) {
    AppendMeshingStatisticsSummaryRow(stats_summary, job.inputs["meshing_statistics"].get<std::string>(), job.id,
                                      job.index, job.descriptor_path, job.years, job.end_node_strands, job.strand_count,
                                      job.input_hash, job.succeeded);
  }
  std::ostringstream row;
  row << job.id << ',' << job.descriptor_path.generic_string() << ',' << job.descriptor_source << ','
      << FormatYears(job.years) << ',' << job.years_source << ',' << job.end_node_strands << ',' << job.strands_source
      << ',' << job.job_seed << ',' << job.growth_seed << ',' << job.subdivision_seed << ',' << job.strand_count << ','
      << job.input_hash << ',' << (job.succeeded ? "1" : "0") << ',' << job.mesh_buffer_bin.generic_string() << ','
      << CsvQuote(job.error);
  catalog.AppendRow(row.str());
}

void PumpUntilGrowthDone(Application& application, const EcoSysLabLayer& layer) {
  while (layer.IsAutoGrowing()) {
    if (!application.Loop()) {
      break;
    }
  }
}

/// Grow, build strands, mesh and export OBJs for @p job; failures land in job.error.
void RunBatchJobInProcess(BatchJob& job, const CliConfig& cfg, Application& application, const EcoSysLabLayer& eco,
                          const std::filesystem::path& working_dir) {
  json& inputs = job.inputs;
  std::string& error = job.error;
  ApplyTreeBatchMeshingSettings(cfg.meshing_settings);
  try {
    const auto descriptor = LoadTreeDescriptorForBatch(job.descriptor_path);
    if (!descriptor) {
      throw std::runtime_error("Failed to load descriptor " + job.descriptor_path.string());
    }

    Entity tree_entity{};
    if (!BeginBatchTreeGrowth(descriptor, job.years, job.growth_iterations, static_cast<int>(job.growth_seed),
                              job.end_node_strands, tree_entity, &error, job.experiment)) {
      throw std::runtime_error(error.empty() ? "BeginBatchTreeGrowth failed" : error);
    }
    if (job.experiment) {
      ApplyTreeBatchMeshingSettings(cfg.meshing_settings);
    }
    PumpUntilGrowthDone(application, eco);

    StrandModel strand_model;
    const int max_strands_cap = cfg.test_mode ? cfg.max_strands : -1;
    if (!FinishBatchTreeGrowth(tree_entity, strand_model, job.strand_count, max_strands_cap, &error)) {
      throw std::runtime_error(error.empty() ? "FinishBatchTreeGrowth failed" : error);
    }
    inputs["strand_count"] = job.strand_count;

    DynamicStrandsInitializeParameters init{};
    init.min_segment_length = cfg.min_segment_length;
    init.max_segment_length = cfg.max_segment_length;
    init.root_transform = application.GetActiveScene()->GetDataComponent<GlobalTransform>(tree_entity);
    init.meshing_type = MeshingType::KineticVoronoi;

    const auto stats_csv_base = job.dir / "meshing_statistics.csv";
    inputs["meshing_statistics_base"] = stats_csv_base.generic_string();
    if (cfg.meshing_settings.debug_svg) {
      inputs["debug_svg"] = (job.dir / "debug_svg").generic_string();
    }
    inputs["check_intersections"] = cfg.meshing_settings.check_intersections;
    if (cfg.meshing_settings.check_intersections) {
      inputs["intersection_errors"] = (job.dir / "intersection_errors.csv").generic_string();
    }
    if (cfg.meshing_settings.export_incremental_meshes) {
      inputs["incremental_meshes"] = (job.dir / "incremental_meshes").generic_string();
    }
    inputs["parallelize_independent_runtime_branches"] = cfg.meshing_settings.parallelize_independent_runtime_branches;

    std::shared_ptr<DynamicStrands> dynamic_strands;
    if (!RunBatchKineticMeshing(strand_model, init, static_cast<int>(job.subdivision_seed), "TreeBatchApp " + job.id,
                                job.id, stats_csv_base, cfg.mesh_workers, dynamic_strands, job.input_hash, &error)) {
      throw std::runtime_error(error.empty() ? "RunBatchKineticMeshing failed" : error);
    }
    inputs["input_hash"] = job.input_hash;
    job.mesh_buffer_bin = working_dir / "MeshBuffers" / (job.input_hash + ".bin");
    inputs["mesh_buffer"] = job.mesh_buffer_bin.generic_string();
    if (!ExportBatchObjs(dynamic_strands, job.mesh_buffer_bin, job.dir, cfg.obj, &error)) {
      throw std::runtime_error(error.empty() ? "OBJ export failed" : error);
    }
    job.succeeded = true;
  } catch (const std::exception& ex) {
    error = ex.what();
    job.succeeded = false;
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
  // Absolute so job paths in logs/JSON and handed to --job-processes children are unambiguous.
  cfg.out_dir = std::filesystem::absolute(cfg.out_dir);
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

  const std::filesystem::path working_dir = cfg.project_path.parent_path();
  const int job_count = using_experiments ? static_cast<int>(selected_experiments.size()) : cfg.count;

  // Child of --job-processes: run one job, write <job>/job_inputs.json; the parent owns the top-level files.
  if (cfg.worker_job >= 0) {
    if (cfg.worker_job >= job_count) {
      std::cerr << "--worker-job " << cfg.worker_job << " out of range (" << job_count << " jobs)\n";
      return 1;
    }
    BatchJob job = PrepareBatchJob(cfg, cfg.worker_job, selected_experiments, pool);
    application.Start(false);
    RunBatchJobInProcess(job, cfg, application, *eco, working_dir);
    WriteJobInputs(job, cfg);
    if (!job.succeeded) {
      std::cerr << "TreeBatch job " << job.id << " failed: " << job.error << "\n";
    }
    return job.succeeded ? 0 : 2;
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
  std::vector<BatchJob> running;
  const auto finish = [&](BatchJob& job) {
    if (!job.succeeded) {
      ++failures;
      std::cerr << "TreeBatch job " << job.id << " failed: " << job.error << "\n";
    }
    WriteJobInputs(job, cfg);
    AppendJobRows(job, catalog, stats_summary);
  };
  // Finish exited children; block until at most @p max_running are still running.
  const auto reap_children = [&](const size_t max_running) {
    for (;;) {
      for (auto it = running.begin(); it != running.end();) {
        const PrecomputeWorkerPollResult poll = PollPrecomputeWorkerProcess(it->process);
        if (poll.status == PrecomputeWorkerPollStatus::StillRunning) {
          ++it;
          continue;
        }
        CompleteChildJob(*it, poll);
        finish(*it);
        it = running.erase(it);
      }
      if (running.size() <= max_running) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  };
  // Children repeat our arguments; later flags override earlier ones. Same working directory, so
  // relative paths (project, descriptors) resolve identically.
  const auto child_args = [&](const int job_index) {
    std::vector<std::string> args = argv_record;
    args.insert(args.end(), {"--out", cfg.out_dir.string(), "--job-processes", "0", "--worker-job",
                             std::to_string(job_index), "--worker-master-seed", std::to_string(cfg.master_seed)});
    return args;
  };

  for (int job_index = 0; job_index < job_count; ++job_index) {
    BatchJob job = PrepareBatchJob(cfg, job_index, selected_experiments, pool);
    if (cfg.job_processes <= 0) {
      RunBatchJobInProcess(job, cfg, application, *eco, working_dir);
      finish(job);
      continue;
    }
    reap_children(static_cast<size_t>(cfg.job_processes - 1));
    std::error_code remove_ec;
    std::filesystem::remove(job.dir / "job_inputs.json", remove_ec);  // only the child's result counts
    std::string spawn_error;
    if (!SpawnSiblingProcess("TreeBatchApp", child_args(job_index), job.dir / "job.log",
                             std::filesystem::current_path(), job.process, &spawn_error)) {
      job.error = "Failed to spawn job process: " + spawn_error;
      finish(job);
      continue;
    }
    EVOENGINE_LOG("TreeBatch: started " << job.id << " in child process pid=" << job.process.pid);
    running.push_back(std::move(job));
  }
  reap_children(0);

  std::cout << "TreeBatchApp finished: " << (job_count - failures) << "/" << job_count
            << " succeeded. Out: " << cfg.out_dir.string() << "\n";
  return failures == 0 ? 0 : 2;
}
