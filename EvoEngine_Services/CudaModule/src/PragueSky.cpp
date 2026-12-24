#include "HosekSky.hpp"

#include <array>
#include <cstdlib>
#include <filesystem>
#include <iterator>
#include <stdexcept>
#ifdef _WIN32
#  define NOMINMAX
#  include <windows.h>
#endif
#include "../third_party/PragueSky/PragueSkyModel.h"

namespace evo_engine {
namespace {
std::filesystem::path GroundDataset() {
  if (const auto* path = std::getenv("EVOENGINE_PRAGUE_DATASET"))
    return path;
#ifdef _WIN32
  HMODULE module = nullptr;
  wchar_t path[MAX_PATH];
  if (GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                         reinterpret_cast<LPCWSTR>(&GroundDataset), &module) &&
      GetModuleFileNameW(module, path, MAX_PATH)) {
    const auto installed =
        std::filesystem::path(path).parent_path().parent_path() / "share/PragueSky/PragueSkyModelDatasetGround.dat";
    if (std::filesystem::is_regular_file(installed))
      return installed;
  }
#endif
  return PRAGUE_SKY_DATASET;
}

const PragueSkyModel& GroundSky() {
  static const auto model = [] {
    PragueSkyModel value;
    const auto file = GroundDataset();
    if (!std::filesystem::is_regular_file(file))
      throw std::runtime_error("Set EVOENGINE_PRAGUE_DATASET to PragueSkyModelDatasetGround.dat");
    value.initialize(file.string());
    return value;
  }();
  return model;
}

// Prague's 40 nm bin centers with nonzero CIE response. Linear sRGB, normalized as in MakeSky.
const glm::dvec3 kRgbWeights[] = {{.00043328, -.00036863, .00257813},        {.04022270, -.03590498, .25799209},
                                  {.00671820, -.03740952, .66206672},        {-.23067039, .22928060, .08307842},
                                  {-.20046340, .56489871, -.05877775},       {.61057178, .27852560, -.04670623},
                                  {.81719061, -.04245724, -.01122567},       {.16492542, -.01699293, -.00122406},
                                  {.0114184473, -.0012407814, -.0000766827}, {.0006936803, -.0000753785, -.0000046585},
                                  {.0000417266, -.0000045342, -.0000002802}, {.0000025357, -.0000002755, -.0000000170}};
}  // namespace

bool HosekSkyLut::PragueAvailable() {
  return std::filesystem::is_regular_file(GroundDataset());
}

void HosekSkyLut::BuildPrague(double elevation, double visibility_km, double albedo) {
  const auto& model = GroundSky();
  radius = kPragueRadius;
  relative_azimuth = true;
  sun_zenith = float(glm::half_pi<double>() - elevation);
  const auto radiance = [&](double theta, double azimuth, bool direct) {
    const PragueSkyModel::Vector3 dir(std::sin(theta) * std::cos(azimuth), std::sin(theta) * std::sin(azimuth),
                                      std::cos(theta));
    const auto params = model.computeParameters({0, 0, 0}, dir, elevation, 0, visibility_km, albedo);
    glm::dvec3 rgb(0);
    for (size_t i = 0; i < std::size(kRgbWeights); ++i) {
      const double nm = 380.0 + i * 40.0;
      rgb += kRgbWeights[i] * (direct ? model.sunRadiance(params, nm) : model.skyRadiance(params, nm));
    }
    return glm::max(glm::vec3(rgb), glm::vec3(0));
  };
  for (size_t j = 0; j < std::size(sky); ++j) {
    const double theta = glm::half_pi<double>() * j / (std::size(sky) - 1);
    for (size_t i = 0; i < std::size(sky[j]); ++i)
      sky[j][i] = radiance(theta, glm::pi<double>() * i / (std::size(sky[j]) - 1), false);
  }
  // Within the Prague disk only atmospheric transmittance varies, as a function of zenith.
  for (size_t j = 0; j < std::size(disk); ++j) {
    const double offset = (2.0 * j / (std::size(disk) - 1) - 1.0) * radius * .999999;
    const double theta = glm::clamp(glm::half_pi<double>() - elevation + offset, 0.0, glm::half_pi<double>());
    const auto value = radiance(theta, 0, true);
    for (auto& cell : disk[j])
      cell = value;
  }
}
}  // namespace evo_engine
