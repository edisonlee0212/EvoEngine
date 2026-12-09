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
                                                              const HitInfo &hit_info,
                                                              OptixTraversableHandle traversable,
                                                              PerRayData<glm::vec3> &perRayData, uint32_t u0,
                                                              uint32_t u1, glm::vec3 &sun_direction) {
  if (environment.environmental_lighting_type != EnvironmentalLightingType::Skydome ||
      environment.sun_intensity <= 0.0f)
    return glm::vec3(0.0f);
  const float sun_radius = 0.5f * environment.sun_angular_diameter_radians;
  const float sample_alpha = 1.0f - glm::sqrt(glm::max(1.0f - glm::cos(sun_radius), 0.0f));
  sun_direction = RandomSampleHemisphere(perRayData.random, environment.sun_direction, sample_alpha);
  const float n_dot_l = glm::dot(hit_info.normal, sun_direction);
  if (n_dot_l <= 0.0f)
    return glm::vec3(0.0f);
  perRayData.energy = glm::vec3(0.0f);
  perRayData.visibility = 0.0f;
  const auto origin = hit_info.position + hit_info.normal * 1e-3f;
  optixTrace(traversable, make_float3(origin.x, origin.y, origin.z),
             make_float3(sun_direction.x, sun_direction.y, sun_direction.z), 0.0f, 1e20f, 0.0f,
             static_cast<OptixVisibilityMask>(255),
             OPTIX_RAY_FLAG_TERMINATE_ON_FIRST_HIT | OPTIX_RAY_FLAG_DISABLE_CLOSESTHIT,
             static_cast<int>(RayType::Radiance), static_cast<int>(RayType::RayTypeCount),
             static_cast<int>(RayType::Radiance), u0, u1);
  return perRayData.visibility * environment.sun_color * environment.sun_intensity * n_dot_l;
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
      glm::vec3 sun_direction = environment.sun_direction;
      const auto direct =
          VisibleSkydomeSun(environment, hit_info, optixTraversableHandle, perRayData, u0, u1, sun_direction);
      const auto &surface = material->material_properties;
      energy += direct * DirectCoatedDiffuse(albedoColor, hit_info.normal, -rayDirection, sun_direction,
                                             surface.clear_coat, surface.clear_coat_roughness);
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
      // The legacy CUDA BRDF is one reflection-centered lobe, not a diffuse/glossy mixture.
      BRDF(metallic, perRayData.random, rayDirection, hit_info.normal, newRayDirectionInternal);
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
      energy +=
          (1.0f - material->material_properties.subsurface_factor) * albedoColor *
          glm::clamp(glm::abs(glm::dot(hit_info.normal, glm::vec3(newRayDirectionInternal.x, newRayDirectionInternal.y,
                                                                  newRayDirectionInternal.z))) *
                             roughness +
                         (1.0f - roughness) * f,
                     0.0f, 1.0f) *
          perRayData.energy;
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
      float f = 1.0f;
      glm::vec3 reflected = Reflect(rayDirection, hit_info.normal);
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
        const auto sun =
            VisibleSkydomeSun(environment, hit_info, optixTraversableHandle, perRayData, u0, u1, sun_direction);
        if (glm::any(glm::greaterThan(sun, glm::vec3(0.0f)))) {
          static_cast<SurfaceCompressedBtf *>(sbtData.material)
              ->GetValue(hit_info.tex_coord, rayDirection, sun_direction, hit_info.normal, hit_info.tangent, btfColor);
          energy += sun * btfColor;
        }
        glm::vec3 newRayDirection = RandomSampleHemisphere(perRayData.random, reflected, 0.0f);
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
                   static_cast<OptixVisibilityMask>(255),
                   OPTIX_RAY_FLAG_NONE,
                   static_cast<int>(RayType::Radiance),      // SBT offset
                   static_cast<int>(RayType::RayTypeCount),  // SBT stride
                   static_cast<int>(RayType::Radiance),      // missSBTIndex
                   u0, u1);
        perRayData.diffuse_indirect_path = incomingDiffuseIndirectPath;
        energy += btfColor * perRayData.energy;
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
