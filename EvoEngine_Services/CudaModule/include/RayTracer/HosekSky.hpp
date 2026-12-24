#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>

namespace evo_engine {
enum class SkydomeModel { Nishita, HosekWilkie, Prague };

// Tables are functions of view zenith and angle to the sun. Azimuth changes need no rebuild.
struct HosekSkyLut {
  static constexpr float kRadius = 0.255f * 3.14159265358979323846f / 180.f;
  static constexpr float kPragueRadius = 0.004654793f;
  float radius = kRadius;
  float sun_zenith;
  bool relative_azimuth = false;
  glm::vec3 sky[129][257];
  glm::vec3 disk[33][65];

  void Build(double elevation, double turbidity, double albedo);

  void BuildPrague(double elevation, double visibility_km, double albedo);
  static bool PragueAvailable();

  template <int H, int W>
  GLM_FUNC_QUALIFIER static glm::vec3 Lookup(const glm::vec3 (&data)[H][W], float u, float v) {
    const float x = glm::clamp(u, 0.f, 1.f) * (W - 1);
    const float y = glm::clamp(v, 0.f, 1.f) * (H - 1);
    const int i = glm::min(int(x), W - 2), j = glm::min(int(y), H - 2);
    return glm::mix(glm::mix(data[j][i], data[j][i + 1], x - i), glm::mix(data[j + 1][i], data[j + 1][i + 1], x - i),
                    y - j);
  }

  GLM_FUNC_QUALIFIER glm::vec3 Scattered(glm::vec3 dir, glm::vec3 sun) const {
    if (dir.y <= 0.f)
      return glm::vec3(0.f);
    const float gamma = relative_azimuth
                            ? glm::atan(glm::abs(dir.x * sun.z - dir.z * sun.x), dir.x * sun.x + dir.z * sun.z)
                            : glm::acos(glm::clamp(glm::dot(dir, sun), -1.f, 1.f));
    return Lookup(sky, gamma / glm::pi<float>(), glm::acos(glm::min(dir.y, 1.f)) / glm::half_pi<float>());
  }

  GLM_FUNC_QUALIFIER glm::vec3 Direct(glm::vec3 dir, glm::vec3 sun) const {
    // The chord is better conditioned than acos(dot) for a ~0.25 degree disk.
    const float chord = glm::length(dir - sun);
    if (dir.y <= 0.f || chord >= 2.f * glm::sin(0.5f * radius))
      return glm::vec3(0.f);
    const float zenith = glm::atan(glm::length(glm::vec2(dir.x, dir.z)), dir.y);
    const float gamma = 2.f * glm::asin(chord * 0.5f);
    return Lookup(disk, gamma / radius, 0.5f + (zenith - sun_zenith) / (2.f * radius));
  }
};
}  // namespace evo_engine
