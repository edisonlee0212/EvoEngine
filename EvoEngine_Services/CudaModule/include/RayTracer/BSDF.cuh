#pragma once
#include "RayTracerUtilities.cuh"

namespace evo_engine {

static __forceinline__ __device__ void BRDF(float metallic, Random &random, const glm::vec3 &inDirection,
                                            const glm::vec3 &inNormal, float3 &outDirection) {
  const glm::vec3 reflected = Reflect(inDirection, inNormal);
  const glm::vec3 newRayDirection = RandomSampleHemisphere(random, reflected, metallic);
  outDirection = make_float3(newRayDirection.x, newRayDirection.y, newRayDirection.z);
}

// Direct dielectric coating in the skydome's unit-Lambert convention (pi times BRDF).
static __forceinline__ __device__ glm::vec3 DirectCoatedDiffuse(const glm::vec3 &base, const glm::vec3 &normal,
                                                                const glm::vec3 &view, const glm::vec3 &light,
                                                                const float weight, const float roughness) {
  const float nv = glm::dot(normal, view);
  const float nl = glm::dot(normal, light);
  if (weight <= 0.0f || nv <= 0.0f || nl <= 0.0f)
    return base;
  const glm::vec3 halfway = glm::normalize(view + light);
  const float nh = glm::clamp(glm::dot(normal, halfway), 0.0f, 1.0f);
  const float vh = glm::clamp(glm::dot(view, halfway), 0.0f, 1.0f);
  const float alpha = glm::max(0.01f, roughness * roughness);
  const float a2 = alpha * alpha;
  const float d = (1.0f - nh * nh) + nh * nh * a2;
  const float pi_distribution = a2 / (d * d);
  const float visibility =
      0.5f / glm::max(1e-7f, nl * glm::sqrt(a2 + (1.0f - a2) * nv * nv) + nv * glm::sqrt(a2 + (1.0f - a2) * nl * nl));
  const float fresnel = 0.04f + 0.96f * glm::pow(1.0f - vh, 5.0f);
  const float coat = glm::clamp(weight, 0.0f, 1.0f) * fresnel;
  return (1.0f - coat) * base + glm::vec3(coat * pi_distribution * visibility);
}

}  // namespace evo_engine