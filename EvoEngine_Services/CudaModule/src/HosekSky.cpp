#include "HosekSky.hpp"

#include <cmath>
#include <iterator>
#include <memory>

extern "C" {
#include "../third_party/ArHosek/ArHosekSkyModel.h"
}

namespace evo_engine {
namespace {
// PBRT makesky's 13 piecewise-linear spectral samples. Each basis function is integrated
// against CIE 1931 XYZ at 1 nm, normalized by 106.856895 and converted to linear sRGB.
const glm::dvec3 kRgbWeights[] = {
    {0, 0, 0},
    {4.2088924735e-05, -3.5471538945e-05, 0.0002475198338},
    {0.0022789950424, -0.0019815645862, 0.01398635416},
    {0.035952497315, -0.033792376205, 0.26196173844},
    {0.020117981873, -0.035953349815, 0.52044620631},
    {-0.12804531443, 0.11107225977, 0.21103308851},
    {-0.23765126495, 0.3656945767, -0.0042301789301},
    {0.040291562914, 0.41159813203, -0.048583296574},
    {0.57479641618, 0.17223701138, -0.032819657345},
    {0.62851951618, -0.015549081104, -0.010744666895},
    {0.22905873249, -0.020856695465, -0.0020397064563},
    {0.035646122428, -0.0037768375109, -0.00025132176184},
    {0.0030751682848, -0.00033394785352, -2.0662825269e-05},
};
}  // namespace

void HosekSkyLut::Build(double elevation, double turbidity, double albedo) {
  std::unique_ptr<ArHosekSkyModelState, decltype(&arhosekskymodelstate_free)> model(
      arhosekskymodelstate_alloc_init(elevation, turbidity, albedo), arhosekskymodelstate_free);
  radius = kRadius;
  relative_azimuth = false;
  sun_zenith = float(glm::half_pi<double>() - elevation);
  const auto radiance = [&](double theta, double gamma, bool direct) {
    glm::dvec3 rgb(0);
    for (size_t i = 1; i < std::size(kRgbWeights); ++i) {
      const double lambda = 320.0 + 400.0 * i / (std::size(kRgbWeights) - 1);
      const double scatter = arhosekskymodel_radiance(model.get(), theta, gamma, lambda);
      const double value =
          direct ? arhosekskymodel_solar_radiance(model.get(), theta, gamma, lambda) - scatter : scatter;
      rgb += value * kRgbWeights[i];
    }
    return glm::max(glm::vec3(rgb), glm::vec3(0));
  };
  for (size_t j = 0; j < std::size(sky); ++j) {
    const double theta = glm::half_pi<double>() * j / (std::size(sky) - 1);
    for (size_t i = 0; i < std::size(sky[j]); ++i)
      sky[j][i] = radiance(theta, glm::pi<double>() * i / (std::size(sky[j]) - 1), false);
  }
  for (size_t j = 0; j < std::size(disk); ++j) {
    const double offset = (2.0 * j / (std::size(disk) - 1) - 1.0) * model->solar_radius;
    const double theta = glm::clamp(double(sun_zenith) + offset, 0.0, glm::half_pi<double>());
    for (size_t i = 0; i < std::size(disk[j]); ++i) {
      // Sample the one-sided limit at the limb. Direct() clips outside the disk.
      const double gamma = model->solar_radius * glm::min(0.99999999, double(i) / (std::size(disk[j]) - 1));
      disk[j][i] = radiance(theta, gamma, true);
    }
  }
}
}  // namespace evo_engine
