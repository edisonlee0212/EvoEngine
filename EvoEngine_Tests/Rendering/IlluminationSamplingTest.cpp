#include "EvoEngine_SDK_PCH.hpp"

#include <CUDABuffer.hpp>
#include <CUDAModule.hpp>
#include <EnvironmentalMap.hpp>
#include <gtest/gtest.h>
#include <glm/gtc/constants.hpp>

#include <cmath>

using namespace evo_engine;

class IlluminationSampling : public testing::Test {
 protected:
  inline static std::vector<Vertex> vertices;
  inline static std::vector<glm::uvec3> triangles;

  static void SetUpTestSuite() {
    CudaModule::Init();
    vertices.resize(3);
    vertices[0].position = {-1000, -1, -1000};
    vertices[1].position = {-1000, -1, 1000};
    vertices[2].position = {1000, -1, -1000};
    for (auto& v : vertices) {
      v.normal = {0, 1, 0};
      v.tangent = {1, 0, 0};
    }
    triangles = {{0, 1, 2}};
    auto& tracer = *CudaModule::GetRayTracer();
    auto& geometry = tracer.geometries[1];
    geometry.remove_flag = false;
    geometry.update_flag = true;
    geometry.handle = 1;
    geometry.vertices = &vertices;
    geometry.triangles = &triangles;
    auto& instance = tracer.instances[1];
    instance.geometry_map_key = instance.material_map_key = 1;
    instance.remove_flag = false;
    instance.global_transform = glm::mat4(1.f);
    tracer.materials[1].remove_flag = false;
    tracer.BuildIas();
  }

  static void TearDownTestSuite() {
    CudaModule::Terminate();
  }

  static std::vector<IlluminationSampler<glm::vec3>> Probes(bool point = false) {
    std::vector<IlluminationSampler<glm::vec3>> probes(64);
    for (auto& p : probes) {
      p.v_0.position = {0, 0, 0};
      p.v_1.position = point ? p.v_0.position : glm::vec3(.1f, 0, 0);
      p.v_2.position = point ? p.v_0.position : glm::vec3(0, 0, .1f);
      p.v_0.normal = p.v_1.normal = p.v_2.normal = {0, 1, 0};
      p.front_face = true;
      p.back_face = false;
    }
    return probes;
  }
};

TEST_F(IlluminationSampling, UniformRgbIntegratesToPiRadianceForPointAndTriangle) {
  EnvironmentProperties environment;
  environment.environmental_lighting_type = EnvironmentalLightingType::Scene;
  environment.use_environmental_map = false;
  environment.color = {.25f, .5f, 1.f};
  RayProperties rays{0, 512};
  EXPECT_EQ(rays.hemisphere_samples, 1);
  for (const bool point : {false, true}) {
    for (const int directions : {1, 4, 64}) {
      rays.hemisphere_samples = directions;
      auto probes = Probes(point);
      CudaModule::EstimateIlluminationRayTracing(environment, rays, probes, 1001, .001f);
      glm::dvec3 mean(0);
      for (const auto& probe : probes)
        mean += glm::dvec3(probe.energy);
      mean /= double(probes.size());
      for (int c = 0; c < 3; ++c)
        EXPECT_NEAR(mean[c], glm::pi<double>() * environment.color[c], .03 * environment.color[c]);
    }
  }
}

TEST_F(IlluminationSampling, DirectionCountPreservesDirectSunAndRepeatability) {
  EnvironmentProperties environment;
  environment.environmental_lighting_type = EnvironmentalLightingType::Skydome;
  environment.sun_direction = glm::normalize(glm::vec3(1, 1, 0));
  environment.sun_intensity = 1;
  environment.skylight_intensity = 0;
  RayProperties rays{0, 128};
  std::vector<glm::vec3> reference;
  for (const int directions : {1, 4, 64, 1}) {
    rays.hemisphere_samples = directions;
    auto probes = Probes();
    std::vector<glm::vec3> direct;
    CudaModule::EstimateIlluminationRayTracing(environment, rays, probes, 91, .001f, {}, &direct);
    if (reference.empty())
      reference = direct;
    for (size_t i = 0; i < probes.size(); ++i) {
      for (int c = 0; c < 3; ++c) {
        EXPECT_FLOAT_EQ(direct[i][c], reference[i][c]);
        EXPECT_FLOAT_EQ(probes[i].energy[c], reference[i][c]);
      }
    }
  }
}

TEST_F(IlluminationSampling, InvalidDirectionCountIsRejectedAndChangesAreDetected) {
  RayProperties rays;
  auto changed = rays;
  changed.hemisphere_samples = 4;
  EXPECT_TRUE(rays.Changed(changed));
  changed = rays;
  changed.hdr_importance_sampling = true;
  EXPECT_TRUE(rays.Changed(changed));
  auto probes = Probes();
  for (const int directions : {0, -1}) {
    rays.hemisphere_samples = directions;
    EXPECT_THROW(CudaModule::EstimateIlluminationRayTracing({}, rays, probes, 1, .001f), std::invalid_argument);
  }
}

TEST_F(IlluminationSampling, HdrImportanceMixtureIntegratesConstantRadianceForRotatedDirectionalProposal) {
  constexpr glm::uvec2 resolution(8, 4);
  std::vector<glm::vec4> radiance(resolution.x * resolution.y, glm::vec4(.01f));
  radiance[1] = glm::vec4(100.f);
  auto cdf = EnvironmentalMap::BuildEnvironmentPdfData(radiance, resolution);
  ASSERT_EQ(cdf.size(), radiance.size());
  CudaBuffer device_cdf;
  device_cdf.Upload(cdf);

  EnvironmentProperties environment;
  environment.environmental_lighting_type = EnvironmentalLightingType::Scene;
  environment.use_environmental_map = true;
  environment.color = {.25f, .5f, 1.f};
  environment.environment_rotation = .7f;
  environment.environment_pdf = static_cast<const glm::vec4*>(device_cdf.d_ptr);
  environment.environment_pdf_width = resolution.x;
  environment.environment_pdf_height = resolution.y;
  RayProperties rays{0, 1024, 4, true};

  for (const bool back_face : {false, true}) {
    auto probes = Probes(true);
    const glm::vec3 normal = glm::normalize(glm::vec3(.3f, .7f, -.4f));
    for (auto& probe : probes) {
      probe.v_0.position = probe.v_1.position = probe.v_2.position = {2000.f, 0.f, 0.f};
      probe.v_0.normal = probe.v_1.normal = probe.v_2.normal = normal;
      probe.front_face = !back_face;
      probe.back_face = back_face;
    }
    CudaModule::EstimateIlluminationRayTracing(environment, rays, probes, 4401, .001f);
    glm::dvec3 mean(0);
    for (const auto& probe : probes)
      mean += glm::dvec3(probe.energy);
    mean /= double(probes.size());
    for (int c = 0; c < 3; ++c)
      EXPECT_NEAR(mean[c], glm::pi<double>() * environment.color[c], .04 * environment.color[c]);
  }
  device_cdf.Free();
}

TEST_F(IlluminationSampling, DisabledHdrImportanceSamplingPreservesLegacyBits) {
  EnvironmentProperties environment;
  environment.environmental_lighting_type = EnvironmentalLightingType::Scene;
  environment.color = {.25f, .5f, 1.f};
  RayProperties legacy{0, 16, 4};
  auto baseline = Probes();
  auto explicit_disabled = baseline;
  CudaModule::EstimateIlluminationRayTracing(environment, legacy, baseline, 73, .001f);
  legacy.hdr_importance_sampling = false;
  CudaModule::EstimateIlluminationRayTracing(environment, legacy, explicit_disabled, 73, .001f);
  for (size_t i = 0; i < baseline.size(); ++i) {
    EXPECT_EQ(baseline[i].energy, explicit_disabled[i].energy);
    EXPECT_EQ(baseline[i].direction, explicit_disabled[i].direction);
  }
}
