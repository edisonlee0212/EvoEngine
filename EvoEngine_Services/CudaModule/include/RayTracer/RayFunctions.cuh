#pragma once

#include "BSDF.cuh"
#include "BSSDF.cuh"
#include "Environment.cuh"
namespace evo_engine {
static __forceinline__ __device__ void AnyHitFunc() {
  const float3 rayDirectionInternal = optixGetWorldRayDirection();
  glm::vec3 rayDirection = glm::vec3(rayDirectionInternal.x, rayDirectionInternal.y, rayDirectionInternal.z);
#pragma region Retrive information
  const auto &sbtData = *(const SBT *)optixGetSbtDataPointer();
  auto hit_info = sbtData.GetHitInfo(rayDirection);
#pragma endregion
  const auto *surface = sbtData.material_type == MaterialType::Default
                            ? static_cast<const SurfaceMaterial *>(sbtData.material)
                            : sbtData.cutout_material;
  if (surface) {
    auto &prd = *GetRayDataPointer<PerRayData<glm::vec3>>();
    if (surface->GetAlbedo(hit_info.tex_coord).w <= prd.random())
      optixIgnoreIntersection();
  }
}

static __forceinline__ __device__ glm::vec3 VisibleSkydomeSun(const EnvironmentProperties &environment,
                                                              glm::vec3 origin, glm::vec3 normal, float t_min,
                                                              OptixTraversableHandle traversable,
                                                              PerRayData<glm::vec3> &perRayData, uint32_t u0,
                                                              uint32_t u1, glm::vec3 &sun_direction) {
  sun_direction = glm::vec3(0.f);
  if (environment.environmental_lighting_type != EnvironmentalLightingType::Skydome ||
      environment.sun_intensity <= 0.0f)
    return glm::vec3(0.0f);
  // Uniform solid angle over the sun cone. Half angles avoid subtracting nearly equal floats.
  const bool spectral = environment.sky_model != SkydomeModel::Nishita;
  if (spectral && !environment.hosek_lut)
    return glm::vec3(0.f);
  const float radius = spectral ? environment.hosek_lut->radius : 0.5f * environment.sun_angular_diameter_radians;
  const float h = glm::sin(0.5f * radius);
  const float r = h * glm::sqrt(perRayData.random());
  const float s = 2.f * r * glm::sqrt(1.f - r * r);
  const float phi = 2.f * glm::pi<float>() * perRayData.random();
  sun_direction =
      GetTangentSpace(environment.sun_direction) * glm::vec3(s * glm::cos(phi), s * glm::sin(phi), 1.f - 2.f * r * r);
  const float n_dot_l = glm::dot(normal, sun_direction);
  if (n_dot_l <= 0.0f)
    return glm::vec3(0.0f);
  perRayData.energy = glm::vec3(0.0f);
  perRayData.visibility = 0.0f;
  // Keep any-hit enabled for alpha-masked leaves.
  optixTrace(traversable, make_float3(origin.x, origin.y, origin.z),
             make_float3(sun_direction.x, sun_direction.y, sun_direction.z), t_min, 1e20f, 0.0f,
             static_cast<OptixVisibilityMask>(255),
             OPTIX_RAY_FLAG_TERMINATE_ON_FIRST_HIT | OPTIX_RAY_FLAG_DISABLE_CLOSESTHIT,
             static_cast<int>(RayType::Radiance), static_cast<int>(RayType::RayTypeCount),
             static_cast<int>(RayType::Radiance), u0, u1);
  // Nishita's legacy input is the disk-integrated strength. The spectral models supply radiance per sr.
  glm::vec3 weighted = environment.sun_color * environment.sun_intensity;
  if (spectral) {
    const float inv_pdf = 4.f * glm::pi<float>() * h * h;
    weighted *= environment.hosek_lut->Direct(sun_direction, environment.sun_direction) * inv_pdf;
  }
  return perRayData.visibility * weighted * n_dot_l;
}

static __forceinline__ __device__ void ClosestHitFunc(const RayTracerProperties &rayTracerProperties,
                                                      OptixTraversableHandle optixTraversableHandle) {
  const float3 rayDirectionInternal = optixGetWorldRayDirection();
  glm::vec3 rayDirection = glm::vec3(rayDirectionInternal.x, rayDirectionInternal.y, rayDirectionInternal.z);
#pragma region Retrive information
  const auto &sbtData = *(const SBT *)optixGetSbtDataPointer();
  auto hit_info = sbtData.GetHitInfo(rayDirection);
#pragma endregion
  PerRayData<glm::vec3> &perRayData = *GetRayDataPointer<PerRayData<glm::vec3>>();
  unsigned hitCount = perRayData.hit_count + 1;
  const bool incomingDiffuseIndirectPath = perRayData.diffuse_indirect_path;

  // start with some ambient term
  auto energy = glm::vec3(0.0f);
  uint32_t u0, u1;
  PackRayDataPointer(&perRayData, u0, u1);
  perRayData.hit_count = hitCount;
  perRayData.energy = glm::vec3(0.0f);
  auto &environment = rayTracerProperties.environment;
  if (sbtData.material_type != MaterialType::CompressedBTF) {
    auto *material = static_cast<SurfaceMaterial *>(sbtData.material);
    material->ApplyNormalTexture(hit_info.normal, hit_info.tex_coord, hit_info.tangent);
    float metallic = material->GetMetallic(hit_info.tex_coord);
    float roughness = material->GetRoughness(hit_info.tex_coord);
    glm::vec3 albedoColor;
    if (sbtData.material_type == MaterialType::Default) {
      albedoColor = material->GetAlbedo(hit_info.tex_coord);
    } else {
      albedoColor = hit_info.color;
    }
    energy = glm::vec3(0.0f);
    float f = 1.0f;
    if (metallic >= 0.0f)
      f = (metallic + 2) / (metallic + 1);
    if (environment.environmental_lighting_type == EnvironmentalLightingType::SingleLightSource) {
      glm::vec3 newRayDirection =
          RandomSampleHemisphere(perRayData.random, environment.sun_direction, 1.0f - environment.light_size);
      energy += glm::vec3(environment.color) * environment.ambient_light_intensity *
                (1.0f - glm::clamp(metallic, 0.0f, 1.0f)) * albedoColor;
      const float NdotL = glm::dot(hit_info.normal, newRayDirection);
      if (NdotL > 0.0f) {
        uint32_t u0, u1;
        PackRayDataPointer(&perRayData, u0, u1);
        perRayData.energy = glm::vec3(0.0f);
        perRayData.diffuse_indirect_path = incomingDiffuseIndirectPath;
        optixTrace(
            optixTraversableHandle, make_float3(hit_info.position.x, hit_info.position.y, hit_info.position.z),
            make_float3(newRayDirection.x, newRayDirection.y, newRayDirection.z),
            1e-3f,  // tmin
            1e20f,  // tmax
            0.0f,   // rayTime
            static_cast<OptixVisibilityMask>(255),
            OPTIX_RAY_FLAG_DISABLE_ANYHIT | OPTIX_RAY_FLAG_TERMINATE_ON_FIRST_HIT | OPTIX_RAY_FLAG_DISABLE_CLOSESTHIT,
            static_cast<int>(RayType::Radiance),      // SBT offset
            static_cast<int>(RayType::RayTypeCount),  // SBT stride
            static_cast<int>(RayType::Radiance),      // missSBTIndex
            u0, u1);
        perRayData.diffuse_indirect_path = incomingDiffuseIndirectPath;
        energy += perRayData.energy * NdotL * albedoColor;
      }
    } else if (perRayData.hit_count <= rayTracerProperties.ray_properties.bounces) {
      glm::vec3 sun_direction;
      const bool lambert = environment.environmental_lighting_type == EnvironmentalLightingType::Skydome &&
                           material->material_properties.subsurface_factor == 0.f;
      const auto sun = VisibleSkydomeSun(environment, hit_info.position + hit_info.normal * 1e-3f, hit_info.normal, 0.f,
                                         optixTraversableHandle, perRayData, u0, u1, sun_direction);
      energy += sun * albedoColor * (lambert ? 1.f / glm::pi<float>() : 1.f);
      bool needSample = false;
      if (hitCount <= 1 && material->material_properties.subsurface_factor > 0.0f &&
          material->material_properties.subsurface_radius.x > 0.0f) {
        float3 incidentRayOrigin;
        float3 newRayDirectionInternal;
        glm::vec3 outNormal;
        needSample = BSSRDF(metallic, perRayData.random, material->material_properties.subsurface_radius.x,
                            sbtData.handle, optixTraversableHandle, hit_info.position, rayDirection, hit_info.normal,
                            incidentRayOrigin, newRayDirectionInternal, outNormal);
        if (needSample) {
          perRayData.diffuse_indirect_path = true;
          optixTrace(optixTraversableHandle, incidentRayOrigin, newRayDirectionInternal,
                     1e-3f,  // tmin
                     1e20f,  // tmax
                     0.0f,   // rayTime
                     static_cast<OptixVisibilityMask>(255), OPTIX_RAY_FLAG_NONE,
                     static_cast<int>(RayType::Radiance),      // SBT offset
                     static_cast<int>(RayType::RayTypeCount),  // SBT stride
                     static_cast<int>(RayType::Radiance),      // missSBTIndex
                     u0, u1);
          perRayData.diffuse_indirect_path = incomingDiffuseIndirectPath;
          energy +=
              material->material_properties.subsurface_factor * material->material_properties.subsurface_color *
              glm::clamp(glm::abs(glm::dot(outNormal, glm::vec3(newRayDirectionInternal.x, newRayDirectionInternal.y,
                                                                newRayDirectionInternal.z))) *
                                 roughness +
                             (1.0f - roughness) * f,
                         0.0f, 1.0f) *
              perRayData.energy;
        }
      }
      float3 newRayDirectionInternal;
      if (lambert) {
        const auto d = RandomSampleHemisphere(perRayData.random, hit_info.normal);
        newRayDirectionInternal = make_float3(d.x, d.y, d.z);
      } else {
        BRDF(metallic, perRayData.random, rayDirection, hit_info.normal, newRayDirectionInternal);
      }
      perRayData.energy = glm::vec3(0.0f);
      perRayData.diffuse_indirect_path = incomingDiffuseIndirectPath;
      optixTrace(optixTraversableHandle, make_float3(hit_info.position.x, hit_info.position.y, hit_info.position.z),
                 newRayDirectionInternal,
                 1e-3f,  // tmin
                 1e20f,  // tmax
                 0.0f,   // rayTime
                 static_cast<OptixVisibilityMask>(255), OPTIX_RAY_FLAG_NONE,
                 static_cast<int>(RayType::Radiance),      // SBT offset
                 static_cast<int>(RayType::RayTypeCount),  // SBT stride
                 static_cast<int>(RayType::Radiance),      // missSBTIndex
                 u0, u1);
      perRayData.diffuse_indirect_path = incomingDiffuseIndirectPath;
      const glm::vec3 d(newRayDirectionInternal.x, newRayDirectionInternal.y, newRayDirectionInternal.z);
      const float cosine = glm::dot(hit_info.normal, d);
      const float weight = lambert ? 2.f * glm::max(0.f, cosine)
                                   : glm::clamp(glm::abs(cosine) * roughness + (1.f - roughness) * f, 0.f, 1.f);
      energy += (1.f - material->material_properties.subsurface_factor) * albedoColor * weight * perRayData.energy;
    }
    if (hitCount == 1) {
      perRayData.normal = hit_info.normal;
      perRayData.albedo = albedoColor;
      perRayData.position = hit_info.position;
    }
    const float emissionIndirectScale =
        incomingDiffuseIndirectPath && environment.environmental_lighting_type != EnvironmentalLightingType::Scene
            ? glm::max(environment.ambient_light_intensity, 0.0f)
            : 1.0f;
    perRayData.energy = energy + static_cast<SurfaceMaterial *>(sbtData.material)->material_properties.emission *
                                     albedoColor * emissionIndirectScale;

  } else {
    glm::vec3 btfColor(0.0f);
    if (perRayData.hit_count <= rayTracerProperties.ray_properties.bounces) {
      energy = glm::vec3(0.0f);
      if (environment.environmental_lighting_type == EnvironmentalLightingType::SingleLightSource) {
        glm::vec3 newRayDirection =
            RandomSampleHemisphere(perRayData.random, environment.sun_direction, 1.0f - environment.light_size);
        static_cast<SurfaceCompressedBtf *>(sbtData.material)
            ->GetValue(hit_info.tex_coord, rayDirection, newRayDirection, hit_info.normal, hit_info.tangent, btfColor);
        energy += glm::vec3(environment.color) * environment.ambient_light_intensity * btfColor;
        const float NdotL = glm::dot(hit_info.normal, newRayDirection);
        if (NdotL > 0.0f) {
          auto origin = hit_info.position;
          origin += hit_info.normal * 1e-3f;
          float3 incidentRayOrigin = make_float3(origin.x, origin.y, origin.z);
          float3 newRayDirectionInternal = make_float3(newRayDirection.x, newRayDirection.y, newRayDirection.z);
          perRayData.diffuse_indirect_path = incomingDiffuseIndirectPath;
          optixTrace(
              optixTraversableHandle, incidentRayOrigin, newRayDirectionInternal,
              1e-3f,  // tmin
              1e20f,  // tmax
              0.0f,   // rayTime
              static_cast<OptixVisibilityMask>(255),
              OPTIX_RAY_FLAG_DISABLE_ANYHIT | OPTIX_RAY_FLAG_TERMINATE_ON_FIRST_HIT | OPTIX_RAY_FLAG_DISABLE_CLOSESTHIT,
              static_cast<int>(RayType::Radiance),      // SBT offset
              static_cast<int>(RayType::RayTypeCount),  // SBT stride
              static_cast<int>(RayType::Radiance),      // missSBTIndex
              u0, u1);
          perRayData.diffuse_indirect_path = incomingDiffuseIndirectPath;
          energy += perRayData.energy * NdotL * btfColor;
        }
      } else {
        glm::vec3 sun_direction;
        const auto sun = VisibleSkydomeSun(environment, hit_info.position + hit_info.normal * 1e-3f, hit_info.normal,
                                           0.f, optixTraversableHandle, perRayData, u0, u1, sun_direction);
        if (glm::any(glm::greaterThan(sun, glm::vec3(0.0f)))) {
          static_cast<SurfaceCompressedBtf *>(sbtData.material)
              ->GetValue(hit_info.tex_coord, rayDirection, sun_direction, hit_info.normal, hit_info.tangent, btfColor);
          energy += sun * btfColor;
        }
        const auto newRayDirection = RandomSampleHemisphere(perRayData.random, hit_info.normal);
        static_cast<SurfaceCompressedBtf *>(sbtData.material)
            ->GetValue(hit_info.tex_coord, rayDirection, newRayDirection, hit_info.normal, hit_info.tangent, btfColor);
        auto origin = hit_info.position;
        origin += hit_info.normal * 1e-3f;
        float3 incidentRayOrigin = make_float3(origin.x, origin.y, origin.z);
        float3 newRayDirectionInternal = make_float3(newRayDirection.x, newRayDirection.y, newRayDirection.z);
        perRayData.diffuse_indirect_path = true;
        optixTrace(optixTraversableHandle, incidentRayOrigin, newRayDirectionInternal,
                   1e-3f,  // tmin
                   1e20f,  // tmax
                   0.0f,   // rayTime
                   static_cast<OptixVisibilityMask>(255), OPTIX_RAY_FLAG_NONE,
                   static_cast<int>(RayType::Radiance),      // SBT offset
                   static_cast<int>(RayType::RayTypeCount),  // SBT stride
                   static_cast<int>(RayType::Radiance),      // missSBTIndex
                   u0, u1);
        perRayData.diffuse_indirect_path = incomingDiffuseIndirectPath;
        // BTF is interpreted as f_r. The continuation PDF is 1/(2 pi) about the normal.
        const float cosine = glm::max(0.f, glm::dot(hit_info.normal, newRayDirection));
        energy += btfColor * perRayData.energy * (2.f * glm::pi<float>() * cosine);
      }
    }
    if (hitCount == 1) {
      perRayData.normal = hit_info.normal;
      perRayData.albedo = btfColor;
      perRayData.position = hit_info.position;
    }
    perRayData.energy = energy;
  }
}

static __forceinline__ __device__ void MissFunc(const RayTracerProperties &rayTracerProperties) {
  PerRayData<glm::vec3> &perRayData = *GetRayDataPointer<PerRayData<glm::vec3>>();
  perRayData.visibility = 1.f;
  const float3 rayDir = optixGetWorldRayDirection();
  float3 rayOrigin = optixGetWorldRayOrigin();
  glm::vec3 rayOrig = glm::vec3(rayOrigin.x, rayOrigin.y, rayOrigin.z);
  glm::vec3 rayDirection = glm::vec3(rayDir.x, rayDir.y, rayDir.z);
  auto &environment = rayTracerProperties.environment;
  perRayData.albedo = perRayData.energy = CalculateEnvironmentSourceRadiance(rayOrig, rayDirection, environment);
}
}  // namespace evo_engine
