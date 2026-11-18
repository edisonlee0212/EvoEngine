#include "Platform.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <tuple>
#include "Application.hpp"
#include "ApplicationContext.hpp"
#include "Console.hpp"
#include "GeometryStorage.hpp"
#include "GpuService.hpp"
#include "Mesh.hpp"
#include "Profiler.hpp"
#include "RenderLayer.hpp"
#include "Resources.hpp"
#include "Shader.hpp"
#include "TextureStorage.hpp"
#include "Times.hpp"
#include "Utilities.hpp"
#include "WindowLayer.hpp"
#include "vk_mem_alloc.h"

#ifndef USE_RENDERDOC
#  undef ENABLE_NVIDIA_NSIGHT_AFTERMATH
#endif  // !USE_RENDERDOC

#ifdef ENABLE_NVIDIA_NSIGHT_AFTERMATH
#  include "NsightAftermathGpuCrashTracker.h"
#  include "NsightAftermathHelpers.h"
namespace {
// File-local (not a Platform member) so Platform's layout does not depend on ENABLE_NVIDIA_NSIGHT_AFTERMATH, which
// only the SDK target defines. Created lazily: its shader database reads files on construction.
GpuCrashTracker::MarkerMap aftermath_marker_map;
std::unique_ptr<GpuCrashTracker> aftermath_gpu_crash_tracker;
}  // namespace
#endif

namespace {
// Buffers released while recorded frames may still use them (see Platform::RetireBuffer). File-local so the Platform
// layout is unchanged. Frame numbers mirror Platform::frame_count; the recording frame is atomic because buffers are
// retired from the GPU worker thread.
struct RetiredBuffer {
  VkBuffer vk_buffer;
  VmaAllocation vma_allocation;
  uint64_t frame;
};
std::mutex retired_buffers_mutex;
std::vector<RetiredBuffer> retired_buffers;
bool defer_buffer_destruction = false;  // guarded by retired_buffers_mutex
std::atomic<uint64_t> recording_frame{0};
std::vector<uint64_t> slot_submitted_frame;  // main thread: frame number submitted in each frame slot

void DestroyRetiredBuffers(const uint64_t completed_frame) {
  std::vector<RetiredBuffer> ready;
  {
    std::lock_guard lock(retired_buffers_mutex);
    const auto pending = std::partition(retired_buffers.begin(), retired_buffers.end(), [&](const RetiredBuffer& b) {
      return b.frame > completed_frame;
    });
    ready.assign(pending, retired_buffers.end());
    retired_buffers.erase(pending, retired_buffers.end());
  }
  for (const auto& b : ready) {
    vmaDestroyBuffer(evo_engine::Platform::GetVmaAllocator(), b.vk_buffer, b.vma_allocation);
  }
}
}  // namespace
#ifdef EVOENGINE_WINDOWS
#  define GLFW_EXPOSE_NATIVE_WIN32
#  include <windows.h>
#  include "GLFW/glfw3native.h"
#endif

using namespace evo_engine;

namespace {
constexpr float kBackgroundQueuePriority = 0.0f;
constexpr float kInteractiveQueuePriority = 1.0f;
static_assert(kBackgroundQueuePriority < kInteractiveQueuePriority);

void ResolveFrameSubmissionStates(std::vector<std::weak_ptr<FrameSubmissionState>>& states,
                                  const FrameSubmissionState::Status status) {
  for (const auto& weak_state : states) {
    if (const auto state = weak_state.lock(); state && state->status == FrameSubmissionState::Status::Pending) {
      state->status = status;
    }
  }
  states.clear();
}

void AddDrawStats(RenderPassDrawStats& stats, const RenderDrawCallKind kind, const size_t prim_count,
                  const size_t indirect_draw_commands) {
  stats.prim_count += prim_count;
  if (kind == RenderDrawCallKind::Indirect) {
    stats.indirect_draw_calls++;
    stats.indirect_draw_commands += indirect_draw_commands;
  } else {
    stats.direct_draw_calls++;
  }
}

uint64_t TimestampDelta(const uint64_t begin, const uint64_t end, const uint32_t valid_bits) {
  if (valid_bits == 0) {
    return 0;
  }
  if (valid_bits >= 64) {
    return end - begin;
  }
  const uint64_t mask = (uint64_t{1} << valid_bits) - 1;
  return (end - begin) & mask;
}

GpuTimestampScopeMetadata LegacyGpuTimestampMetadata(const std::string& name) {
  return {name, name, "Ungrouped", GpuTimestampQueue::Graphics, 0, 0};
}
}  // namespace

Platform::~Platform() = default;

const Platform::Capabilities& Platform::GetCapabilities() const {
  return capabilities_;
}

size_t RenderPassDrawStats::TotalDrawCalls() const {
  return direct_draw_calls + indirect_draw_calls;
}

RenderPassDrawStats RenderCameraDrawStats::Total() const {
  RenderPassDrawStats total;
  for (const auto& stats : pass_stats) {
    total.direct_draw_calls += stats.direct_draw_calls;
    total.indirect_draw_calls += stats.indirect_draw_calls;
    total.indirect_draw_commands += stats.indirect_draw_commands;
    total.prim_count += stats.prim_count;
  }
  return total;
}

void GpuTimestampStats::AddSample(const double milliseconds) {
  if (!std::isfinite(milliseconds) || milliseconds < 0.0) {
    return;
  }
  last_milliseconds = milliseconds;
  total_milliseconds += milliseconds;
  if (sample_count == 0) {
    minimum_milliseconds = milliseconds;
    maximum_milliseconds = milliseconds;
  } else {
    minimum_milliseconds = std::min(minimum_milliseconds, milliseconds);
    maximum_milliseconds = std::max(maximum_milliseconds, milliseconds);
  }
  samples_milliseconds.emplace_back(milliseconds);
  ++sample_count;
}

double GpuTimestampStats::AverageMilliseconds() const {
  return sample_count == 0 ? 0.0 : total_milliseconds / static_cast<double>(sample_count);
}

double GpuTimestampStats::MedianMilliseconds() const {
  return PercentileMilliseconds(0.5);
}

double GpuTimestampStats::PercentileMilliseconds(const double percentile) const {
  if (samples_milliseconds.empty()) {
    return 0.0;
  }
  auto sorted_samples = samples_milliseconds;
  std::sort(sorted_samples.begin(), sorted_samples.end());
  const auto rank = std::clamp(percentile, 0.0, 1.0) * static_cast<double>(sorted_samples.size() - 1);
  const auto lower = static_cast<size_t>(std::floor(rank));
  const auto upper = static_cast<size_t>(std::ceil(rank));
  const auto weight = rank - static_cast<double>(lower);
  return sorted_samples[lower] * (1.0 - weight) + sorted_samples[upper] * weight;
}

GpuTimestampFrameSnapshot evo_engine::BuildGpuTimestampFrameSnapshot(
    const uint64_t application_frame_index, const uint64_t capture_session_index, const uint32_t query_capacity,
    const uint32_t query_used, const uint32_t skipped_scope_count,
    const std::vector<GpuTimestampQuerySample>& query_samples, const std::vector<uint64_t>& timestamps,
    const double timestamp_period_nanoseconds, const uint32_t timestamp_valid_bits) {
  GpuTimestampFrameSnapshot frame;
  frame.application_frame_index = application_frame_index;
  frame.capture_session_index = capture_session_index;
  frame.query_capacity = query_capacity;
  frame.query_used = query_used;
  frame.skipped_scope_count = skipped_scope_count;
  frame.results_available = query_used == 0 || timestamps.size() >= query_used;
  frame.samples.reserve(query_samples.size());
  if (!frame.results_available) {
    frame.unresolved_scope_count = static_cast<uint32_t>(query_samples.size());
    return frame;
  }
  for (const auto& query_sample : query_samples) {
    if (query_sample.begin_query >= timestamps.size() || query_sample.end_query >= timestamps.size()) {
      ++frame.unresolved_scope_count;
      continue;
    }
    auto& sample = frame.samples.emplace_back();
    sample.metadata = query_sample.metadata;
    sample.order_index = query_sample.order_index;
    sample.begin_query = query_sample.begin_query;
    sample.end_query = query_sample.end_query;
    sample.duration_milliseconds =
        static_cast<double>(
            TimestampDelta(timestamps[sample.begin_query], timestamps[sample.end_query], timestamp_valid_bits)) *
        timestamp_period_nanoseconds / 1.0e6;
  }
  std::stable_sort(frame.samples.begin(), frame.samples.end(), [](const auto& left, const auto& right) {
    return left.order_index < right.order_index;
  });
  if (!frame.samples.empty()) {
    const auto reference_timestamp = timestamps[frame.samples.front().begin_query];
    for (auto& sample : frame.samples) {
      sample.begin_offset_milliseconds =
          static_cast<double>(
              TimestampDelta(reference_timestamp, timestamps[sample.begin_query], timestamp_valid_bits)) *
          timestamp_period_nanoseconds / 1.0e6;
      sample.end_offset_milliseconds =
          static_cast<double>(TimestampDelta(reference_timestamp, timestamps[sample.end_query], timestamp_valid_bits)) *
          timestamp_period_nanoseconds / 1.0e6;
      frame.span_milliseconds = std::max(frame.span_milliseconds, sample.end_offset_milliseconds);
    }
  }
  return frame;
}

std::vector<GpuTimestampPassAggregate> evo_engine::BuildGpuTimestampPassAggregates(
    const GpuTimestampFrameSnapshot& frame) {
  std::vector<GpuTimestampPassAggregate> aggregates;
  std::unordered_map<std::string, size_t> indices;
  for (const auto& sample : frame.samples) {
    const auto& pass_id =
        sample.metadata.stable_pass_id.empty() ? sample.metadata.display_name : sample.metadata.stable_pass_id;
    const auto key = sample.metadata.group + "\x1f" + pass_id;
    auto search = indices.find(key);
    if (search == indices.end()) {
      search = indices.emplace(key, aggregates.size()).first;
      auto& aggregate = aggregates.emplace_back();
      aggregate.metadata = sample.metadata;
      aggregate.first_order_index = sample.order_index;
    }
    auto& aggregate = aggregates[search->second];
    ++aggregate.call_count;
    aggregate.total_milliseconds += sample.duration_milliseconds;
    aggregate.instances.emplace_back(sample);
  }
  std::stable_sort(aggregates.begin(), aggregates.end(), [](const auto& left, const auto& right) {
    return left.first_order_index < right.first_order_index;
  });
  return aggregates;
}

GpuTimestampHistoryStats evo_engine::BuildGpuTimestampHistoryStats(const std::vector<GpuTimestampFrameSnapshot>& frames,
                                                                   const size_t expected_frame_count,
                                                                   const size_t selected_frame_index) {
  GpuTimestampHistoryStats result;
  result.frame_count = std::max(expected_frame_count, frames.size());
  result.span.frame_count = result.frame_count;
  result.span.stats.name = "GPU span";
  result.summed_work.frame_count = result.frame_count;
  result.summed_work.stats.name = "Summed GPU work";
  for (const auto& frame : frames) {
    if (!frame.results_available)
      continue;
    result.available_frame_count++;
    for (const auto& aggregate : BuildGpuTimestampPassAggregates(frame)) {
      auto group_search = std::find_if(result.groups.begin(), result.groups.end(), [&](const auto& group) {
        return group.name == aggregate.metadata.group;
      });
      if (group_search == result.groups.end()) {
        group_search = result.groups.emplace(result.groups.end());
        group_search->name = aggregate.metadata.group;
        group_search->duration.stats.name = aggregate.metadata.group;
        group_search->duration.frame_count = result.frame_count;
      }
      const auto& pass_id = aggregate.metadata.stable_pass_id.empty() ? aggregate.metadata.display_name
                                                                      : aggregate.metadata.stable_pass_id;
      auto pass_search = std::find_if(group_search->passes.begin(), group_search->passes.end(), [&](const auto& pass) {
        const auto& existing_id =
            pass.metadata.stable_pass_id.empty() ? pass.metadata.display_name : pass.metadata.stable_pass_id;
        return existing_id == pass_id;
      });
      if (pass_search == group_search->passes.end()) {
        pass_search = group_search->passes.emplace(group_search->passes.end());
        pass_search->metadata = aggregate.metadata;
        pass_search->duration.stats.name = aggregate.metadata.display_name;
        pass_search->duration.frame_count = result.frame_count;
      }
    }
  }
  for (size_t frame_index = 0; frame_index < result.frame_count; frame_index++) {
    const auto* frame =
        frame_index < frames.size() && frames[frame_index].results_available ? &frames[frame_index] : nullptr;
    result.span.stats.AddSample(frame ? frame->span_milliseconds : 0.0);
    if (frame)
      result.span.observed_frame_count++;
    std::vector<std::vector<double>> pass_values;
    std::vector<std::vector<bool>> pass_observed;
    pass_values.reserve(result.groups.size());
    pass_observed.reserve(result.groups.size());
    for (const auto& group : result.groups) {
      pass_values.emplace_back(group.passes.size(), 0.0);
      pass_observed.emplace_back(group.passes.size(), false);
    }
    if (frame) {
      for (const auto& aggregate : BuildGpuTimestampPassAggregates(*frame)) {
        const auto group_index = static_cast<size_t>(std::distance(
            result.groups.begin(), std::find_if(result.groups.begin(), result.groups.end(), [&](const auto& group) {
              return group.name == aggregate.metadata.group;
            })));
        const auto& pass_id = aggregate.metadata.stable_pass_id.empty() ? aggregate.metadata.display_name
                                                                        : aggregate.metadata.stable_pass_id;
        const auto pass_index = static_cast<size_t>(
            std::distance(result.groups[group_index].passes.begin(),
                          std::find_if(result.groups[group_index].passes.begin(),
                                       result.groups[group_index].passes.end(), [&](const auto& pass) {
                                         const auto& existing_id = pass.metadata.stable_pass_id.empty()
                                                                       ? pass.metadata.display_name
                                                                       : pass.metadata.stable_pass_id;
                                         return existing_id == pass_id;
                                       })));
        pass_values[group_index][pass_index] = aggregate.total_milliseconds;
        pass_observed[group_index][pass_index] = true;
      }
    }
    double frame_summed_work = 0.0;
    for (size_t group_index = 0; group_index < result.groups.size(); group_index++) {
      auto& group = result.groups[group_index];
      double group_work = 0.0;
      bool group_observed = false;
      for (size_t pass_index = 0; pass_index < group.passes.size(); pass_index++) {
        auto& pass = group.passes[pass_index];
        const auto value = pass_values[group_index][pass_index];
        pass.duration.stats.AddSample(value);
        if (pass_observed[group_index][pass_index]) {
          pass.duration.observed_frame_count++;
          group_observed = true;
        }
        if (pass.metadata.contributes_to_frame_total)
          group_work += value;
      }
      group.duration.stats.AddSample(group_work);
      if (group_observed)
        group.duration.observed_frame_count++;
      frame_summed_work += group_work;
    }
    result.summed_work.stats.AddSample(frame_summed_work);
    if (frame_summed_work > 0.0)
      result.summed_work.observed_frame_count++;
  }
  const auto set_duty_cycle = [&](GpuTimestampHistorySummary& summary) {
    summary.duty_cycle =
        summary.frame_count == 0 ? 0.0 : static_cast<double>(summary.observed_frame_count) / summary.frame_count;
    if (!summary.stats.samples_milliseconds.empty()) {
      summary.selected_milliseconds =
          summary.stats.samples_milliseconds[std::min(selected_frame_index, summary.frame_count - 1)];
    }
  };
  set_duty_cycle(result.span);
  set_duty_cycle(result.summed_work);
  for (auto& group : result.groups) {
    set_duty_cycle(group.duration);
    for (auto& pass : group.passes)
      set_duty_cycle(pass.duration);
  }
  return result;
}

const char* Platform::GetRenderPassDrawBucketName(const RenderPassDrawBucket bucket) {
  switch (bucket) {
    case RenderPassDrawBucket::FrameExternal:
      return "Frame external";
    case RenderPassDrawBucket::PointLightShadow:
      return "Point shadow";
    case RenderPassDrawBucket::SpotLightShadow:
      return "Spot shadow";
    case RenderPassDrawBucket::DirectionalLightShadow:
      return "Directional shadow";
    case RenderPassDrawBucket::DeferredGeometry:
      return "Deferred geometry";
    case RenderPassDrawBucket::DeferredLighting:
      return "Deferred lighting";
    case RenderPassDrawBucket::TransparentGeometry:
      return "Transparent geometry";
    case RenderPassDrawBucket::ForwardExternal:
      return "Forward external";
    case RenderPassDrawBucket::CameraExternal:
      return "Camera external";
    case RenderPassDrawBucket::DdgiProbeVisualization:
      return "DDGI probes";
    case RenderPassDrawBucket::DdgiProbeRayVisualization:
      return "DDGI probe rays";
    case RenderPassDrawBucket::EditorGizmos:
      return "Editor gizmos";
    case RenderPassDrawBucket::Count:
      break;
  }
  return "Unknown";
}

void Platform::ResetRenderPassDrawStats(const uint32_t frame_index) {
  auto& graphics = GetInstance();
  if (frame_index < graphics.draw_call.size()) {
    graphics.draw_call[frame_index] = 0;
  }
  if (frame_index < graphics.prim_count.size()) {
    graphics.prim_count[frame_index] = 0;
  }
  if (graphics.active_render_camera_draw_scope_ &&
      graphics.active_render_camera_draw_scope_->frame_index == frame_index) {
    graphics.active_render_camera_draw_scope_.reset();
  }
  if (frame_index < graphics.render_camera_draw_stats.size()) {
    graphics.render_camera_draw_stats[frame_index].clear();
  }
  if (frame_index >= graphics.render_pass_draw_stats.size()) {
    return;
  }
  for (auto& stats : graphics.render_pass_draw_stats[frame_index]) {
    stats = {};
  }
}

void Platform::BeginRenderCameraDrawScope(const uint32_t frame_index, const uint64_t camera_handle,
                                          const uint32_t entity_index, const bool scene_camera) {
  auto& graphics = GetInstance();
  graphics.active_render_camera_draw_scope_ = {frame_index, camera_handle, entity_index, scene_camera};
}

void Platform::EndRenderCameraDrawScope() {
  GetInstance().active_render_camera_draw_scope_.reset();
}

void Platform::CountRenderPassDraw(const RenderPassDrawBucket bucket, const RenderDrawCallKind kind,
                                   const uint32_t frame_index, const size_t prim_count,
                                   const size_t indirect_draw_commands) {
  CountRenderPassDrawInternal(bucket, kind, frame_index, prim_count, indirect_draw_commands);
}

void Platform::CountRenderPassDrawInternal(const RenderPassDrawBucket bucket, const RenderDrawCallKind kind,
                                           const uint32_t frame_index, const size_t prim_count,
                                           const size_t indirect_draw_commands) {
  auto& graphics = GetInstance();
  if (frame_index < graphics.draw_call.size()) {
    graphics.draw_call[frame_index]++;
  }
  if (frame_index < graphics.prim_count.size()) {
    graphics.prim_count[frame_index] += prim_count;
  }
  const auto bucket_index = static_cast<size_t>(bucket);
  if (frame_index >= graphics.render_pass_draw_stats.size() || bucket_index >= kRenderPassDrawBucketCount) {
    return;
  }
  auto& stats = graphics.render_pass_draw_stats[frame_index][bucket_index];
  AddDrawStats(stats, kind, prim_count, indirect_draw_commands);
  if (!graphics.active_render_camera_draw_scope_ ||
      graphics.active_render_camera_draw_scope_->frame_index != frame_index ||
      frame_index >= graphics.render_camera_draw_stats.size()) {
    return;
  }
  const auto& scope = *graphics.active_render_camera_draw_scope_;
  auto& camera_stats_list = graphics.render_camera_draw_stats[frame_index];
  auto camera_stats =
      std::find_if(camera_stats_list.begin(), camera_stats_list.end(), [&](const RenderCameraDrawStats& candidate) {
        return candidate.camera_handle == scope.camera_handle && candidate.scene_camera == scope.scene_camera;
      });
  if (camera_stats == camera_stats_list.end()) {
    RenderCameraDrawStats stats_entry;
    stats_entry.camera_handle = scope.camera_handle;
    stats_entry.entity_index = scope.entity_index;
    stats_entry.scene_camera = scope.scene_camera;
    camera_stats = camera_stats_list.emplace(camera_stats_list.end(), stats_entry);
  } else {
    camera_stats->entity_index = scope.entity_index;
  }
  AddDrawStats(camera_stats->pass_stats[bucket_index], kind, prim_count, indirect_draw_commands);
}

void Platform::RegisterShaderIncludePath(const std::filesystem::path& path) {
  const std::lock_guard lock(shader_include_paths_mutex_);
  shader_include_paths_.emplace(path);
}

std::set<std::filesystem::path> Platform::GetRegisteredShaderIncludePaths() const {
  const std::lock_guard lock(shader_include_paths_mutex_);
  return shader_include_paths_;
}

bool Platform::QueueFamilySelection::HasDedicatedComputeFamily() const {
  return graphics_and_compute_family.has_value() && compute_family.has_value() &&
         graphics_and_compute_family.value() != compute_family.value();
}

bool Platform::QueueFamilySelection::IsComplete(const bool require_present) const {
  return graphics_and_compute_family.has_value() && compute_family.has_value() &&
         (!require_present || present_family.has_value());
}

Platform::QueueFamilySelection Platform::SelectQueueFamilies(const std::vector<QueueFamilySupport>& queue_families) {
  QueueFamilySelection selection;
  for (uint32_t i = 0; i < queue_families.size(); i++) {
    const auto& queue_family = queue_families[i];
    if (queue_family.queue_count == 0) {
      continue;
    }
    const bool supports_graphics = (queue_family.queue_flags & VK_QUEUE_GRAPHICS_BIT) != 0;
    const bool supports_compute = (queue_family.queue_flags & VK_QUEUE_COMPUTE_BIT) != 0;
    if (!selection.graphics_and_compute_family.has_value() && supports_graphics && supports_compute) {
      selection.graphics_and_compute_family = i;
    }
    if (!selection.compute_family.has_value() && supports_compute && !supports_graphics) {
      selection.compute_family = i;
    }
    if (!selection.present_family.has_value() && queue_family.present_support) {
      selection.present_family = i;
    }
  }
  if (!selection.compute_family.has_value()) {
    selection.compute_family = selection.graphics_and_compute_family;
  }
  return selection;
}

void Platform::Initialize(const ApplicationInitializationSettings& application_initialization_settings) {
  auto& graphics = GetInstance();
#pragma region volk
  if (volkInitialize() != VK_SUCCESS) {
    throw std::runtime_error("Volk failed to initialize!");
  }
  graphics.initialized = true;
#pragma endregion
#pragma region Vulkan
  graphics.CreateInstance();
  graphics.CreateSurface();
  graphics.CreateDebugMessenger();
  graphics.SelectPhysicalDevice();
#ifdef ENABLE_NVIDIA_NSIGHT_AFTERMATH
  aftermath_gpu_crash_tracker = std::make_unique<GpuCrashTracker>(aftermath_marker_map);
  aftermath_gpu_crash_tracker->Initialize();
#endif
  graphics.CreateLogicalDevice();
  {
    std::lock_guard lock(retired_buffers_mutex);
    defer_buffer_destruction = true;
  }
  graphics.pipeline_cache_ = std::make_unique<VulkanPipelineCache>();
  graphics.pipeline_cache_->Initialize(graphics.vk_device_, graphics.selected_physical_device->properties,
                                       graphics.capabilities_.support_pipeline_creation_feedback,
                                       graphics.capabilities_.support_ray_tracing && vkCreateDeferredOperationKHR &&
                                           vkCreateRayTracingPipelinesKHR && vkGetDeferredOperationMaxConcurrencyKHR &&
                                           vkDeferredOperationJoinKHR && vkGetDeferredOperationResultKHR &&
                                           vkDestroyDeferredOperationKHR);
  graphics.SetupVmaAllocator();
  graphics.RegisterShaderIncludePath(Resources::GetDefaultResourcePath("Shaders/Modules"));
  const auto& selected_physical_device = graphics.selected_physical_device;

  if (graphics.selected_physical_device->queue_family_indices.graphics_and_compute_family.has_value()) {
#pragma region Command pool
    VkCommandPoolCreateInfo pool_info{};
    pool_info.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    pool_info.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    pool_info.queueFamilyIndex =
        graphics.selected_physical_device->queue_family_indices.graphics_and_compute_family.value();
    graphics.command_pool_ = std::make_unique<CommandPool>(pool_info);
    if (graphics.selected_physical_device->queue_family_indices.HasDedicatedComputeFamily()) {
      pool_info.queueFamilyIndex = graphics.selected_physical_device->queue_family_indices.compute_family.value();
      graphics.compute_command_pool_ = std::make_unique<CommandPool>(pool_info);
    } else {
      graphics.compute_command_pool_.reset();
    }
#pragma endregion
    graphics.used_command_buffer_size_ = 0;
    graphics.command_buffer_pool_.resize(graphics.max_frame_in_flight_);
    graphics.used_compute_command_buffer_size_ = 0;
    graphics.compute_command_buffer_pool_.resize(graphics.max_frame_in_flight_);
    graphics.CreateSwapChainSyncObjects();

    constexpr VkDescriptorPoolSize render_layer_descriptor_pool_sizes[] = {
        {VK_DESCRIPTOR_TYPE_SAMPLER, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_UNIFORM_TEXEL_BUFFER, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT, Constants::initial_descriptor_pool_max_size},
        {VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, Constants::initial_descriptor_pool_max_size}};

    VkDescriptorPoolCreateInfo render_layer_descriptor_pool_info{};
    render_layer_descriptor_pool_info.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
    render_layer_descriptor_pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    render_layer_descriptor_pool_info.poolSizeCount = std::size(render_layer_descriptor_pool_sizes);
    render_layer_descriptor_pool_info.pPoolSizes = render_layer_descriptor_pool_sizes;
    render_layer_descriptor_pool_info.maxSets = Constants::initial_descriptor_pool_max_sets;
    graphics.descriptor_pool_ = std::make_unique<DescriptorPool>(render_layer_descriptor_pool_info);
  }

  graphics.gpu_service_ = std::make_unique<GpuService>();
  graphics.gpu_service_->Initialize();
  const auto render_layer = ApplicationContext::Get().GetLayer<RenderLayer>();
  if (!render_layer) {
    throw std::runtime_error("Platform initialization requires a RenderLayer.");
  }
  render_layer->InitializeCommonDescriptorSetLayouts(application_initialization_settings);
#pragma endregion
  if (const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>()) {
    if (selected_physical_device->queue_family_indices.present_family.has_value()) {
      graphics.CreateSwapChain();
      graphics.recreate_swap_chain_ = false;
      graphics.vk_surface_format_ = selected_physical_device->swap_chain_support_details.formats[0];
      for (const auto& available_format : selected_physical_device->swap_chain_support_details.formats) {
        if (available_format.format == VK_FORMAT_B8G8R8A8_SRGB &&
            available_format.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
          graphics.vk_surface_format_ = available_format;
          break;
        }
      }
    }
    if (!graphics.render_texture_present_pipeline) {
      graphics.render_texture_present_pipeline = std::make_shared<GraphicsPipeline>();
      graphics.render_texture_present_pipeline->vertex_shader =
          Shader::CreateTemporary(ShaderType::Vertex, Resources::GetDefaultResourcesPath() /
                                                          "Shaders/Graphics/Vertex/TexturePassThrough.slang");
      graphics.render_texture_present_pipeline->fragment_shader =
          Shader::CreateTemporary(ShaderType::Fragment, Resources::GetDefaultResourcesPath() /
                                                            "Shaders/Graphics/Fragment/TexturePassThrough.slang");
      graphics.render_texture_present_pipeline->geometry_type = GeometryType::Mesh;
      graphics.render_texture_present_pipeline->vertex_input_attribute_set = VertexInputAttributeSet::PositionTexCoord;
      graphics.render_texture_present_pipeline->descriptor_set_layouts.emplace_back(
          render_layer->GetRenderTexturePresentDescriptorSetLayout());

      graphics.render_texture_present_pipeline->depth_attachment_format = VK_FORMAT_UNDEFINED;
      graphics.render_texture_present_pipeline->stencil_attachment_format = VK_FORMAT_UNDEFINED;
      graphics.render_texture_present_pipeline->color_attachment_formats = {1, graphics.swapchain_->GetImageFormat()};
      graphics.render_texture_present_pipeline->Initialize();
    }
    for (const auto& layer : ApplicationContext::Get().GetLayers()) {
      layer->OnWindowGraphicsInitialized();
    }
  }

  GeometryStorage::Initialize();
  TextureStorage::Initialize();
  graphics.draw_call.resize(graphics.max_frame_in_flight_);
  graphics.prim_count.resize(graphics.max_frame_in_flight_);
  graphics.render_pass_draw_stats.resize(graphics.max_frame_in_flight_);
  graphics.render_camera_draw_stats.resize(graphics.max_frame_in_flight_);
  auto& capabilities = graphics.capabilities_;

  const uint32_t subgroup_size = selected_physical_device->vulkan11_properties.subgroupSize;

  const uint32_t mesh_work_group_invocations =
      selected_physical_device->mesh_shader_properties_ext.maxPreferredMeshWorkGroupInvocations;
  capabilities.task_work_group_invocations =
      selected_physical_device->mesh_shader_properties_ext.maxPreferredTaskWorkGroupInvocations;
  capabilities.compute_work_group_invocations = glm::max(capabilities.task_work_group_invocations, subgroup_size);
  capabilities.max_compute_work_group_invocations =
      selected_physical_device->properties.limits.maxComputeWorkGroupInvocations;

  const uint32_t mesh_subgroup_count =
      (std::min(std::max(Constants::meshlet_max_vertices_size, Constants::meshlet_max_triangles_size),
                mesh_work_group_invocations) +
       subgroup_size - 1) /
      subgroup_size;
  const uint32_t task_subgroup_count = (capabilities.task_work_group_invocations + subgroup_size - 1) / subgroup_size;
  const uint32_t compute_subgroup_count =
      (capabilities.compute_work_group_invocations + subgroup_size - 1) / subgroup_size;

  capabilities.max_shared_memory_size = selected_physical_device->properties.limits.maxComputeSharedMemorySize;

  capabilities.subgroup_size = glm::max(subgroup_size, 1u);
  capabilities.task_subgroup_count = glm::max(task_subgroup_count, 1u);
  capabilities.mesh_subgroup_count = glm::max(mesh_subgroup_count, 1u);
  capabilities.compute_subgroup_count = glm::max(compute_subgroup_count, 1u);
  graphics.shader_global_defines =
      "\n#define MAX_DIRECTIONAL_LIGHT_SIZE " +
      std::to_string(application_initialization_settings.graphics_settings.max_directional_light_size) +
      "\n#define MAX_KERNEL_AMOUNT " + std::to_string(Constants::max_kernel_amount) +
      "\n#define MESHLET_MAX_VERTICES_SIZE " + std::to_string(Constants::meshlet_max_vertices_size) +
      "\n#define MESHLET_MAX_TRIANGLES_SIZE " + std::to_string(Constants::meshlet_max_triangles_size) +
      "\n#define MESHLET_MAX_INDICES_SIZE " + std::to_string(Constants::meshlet_max_triangles_size * 3) +
      "\n#define SUBGROUP_SIZE " + std::to_string(capabilities.subgroup_size) + "\n#define COMPUTE_SUBGROUP_COUNT " +
      std::to_string(capabilities.compute_subgroup_count) + "\n#define COMPUTE_WORK_GROUP_INVOCATIONS " +
      std::to_string(capabilities.compute_work_group_invocations) + "\n#define MAX_COMPUTE_WORK_GROUP_INVOCATIONS " +
      std::to_string(capabilities.max_compute_work_group_invocations) + "\n#define EXT_TASK_SUBGROUP_COUNT " +
      std::to_string(capabilities.task_subgroup_count) + "\n#define EXT_MESH_SUBGROUP_COUNT " +
      std::to_string(capabilities.mesh_subgroup_count) + "\n#define EXT_TASK_WORK_GROUP_INVOCATIONS " +
      std::to_string(capabilities.task_work_group_invocations) + "\n#define EE_SHADER_EXECUTION_REORDERING_SUPPORTED " +
      std::to_string(capabilities.support_shader_execution_reordering &&
                     application_initialization_settings.graphics_settings.use_ray_tracing) +
      "\n#define EE_RAY_TRACING_LINEAR_SWEPT_SPHERES_SUPPORTED " +
      std::to_string(capabilities.support_ray_tracing_linear_swept_spheres &&
                     application_initialization_settings.graphics_settings.use_ray_tracing) +
      "\n#define EE_SHADER_FLOAT16_SUPPORTED " + std::to_string(capabilities.support_shader_float16) + "\n";
}

VkBool32 DebugCallback(const VkDebugUtilsMessageSeverityFlagBitsEXT message_severity,
                       const VkDebugUtilsMessageTypeFlagsEXT message_type,
                       const VkDebugUtilsMessengerCallbackDataEXT* p_callback_data, void* p_user_data) {
  if (message_severity < VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT)
    return VK_FALSE;
  std::string msg = "Vulkan";
  switch (message_type) {
    case VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT: {
      msg += " [General]";
    } break;
    case VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT: {
      msg += " [Validation]";
    } break;
    case VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT: {
      msg += " [Performance]";
    } break;
    default:
      break;
  }
  switch (message_severity) {
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_VERBOSE_BIT_EXT: {
      msg += "-[Diagnostic]: ";
    } break;
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_INFO_BIT_EXT: {
      msg += "-[Info]: ";
    } break;
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT: {
      msg += "-[Warning]: ";
    } break;
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT: {
      msg += "-[Error]: ";
    } break;
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_FLAG_BITS_MAX_ENUM_EXT:
      break;
  }
  msg += std::string(p_callback_data->pMessage);
  switch (message_severity) {
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_VERBOSE_BIT_EXT: {
    } break;
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_INFO_BIT_EXT: {
      EVOENGINE_WARNING(msg);
    } break;
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT: {
      EVOENGINE_WARNING(msg);
    } break;
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT: {
      EVOENGINE_ERROR(msg);
    } break;
    case VK_DEBUG_UTILS_MESSAGE_SEVERITY_FLAG_BITS_MAX_ENUM_EXT:
      break;
  }

  return VK_FALSE;
}

void SelectStageFlagsAccessMask(const VkImageLayout image_layout, const VkImageAspectFlags image_aspect,
                                VkAccessFlags& mask, VkPipelineStageFlags& stage_flags) {
  switch (image_layout) {
    case VK_IMAGE_LAYOUT_UNDEFINED: {
      mask = 0;
      stage_flags = VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT;
    } break;
    case VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL: {
      mask = VK_ACCESS_TRANSFER_WRITE_BIT;
      stage_flags = VK_PIPELINE_STAGE_TRANSFER_BIT;
    } break;
    case VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL: {
      mask = VK_ACCESS_TRANSFER_READ_BIT;
      stage_flags = VK_PIPELINE_STAGE_TRANSFER_BIT;
    } break;
    case VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL: {
      mask = VK_ACCESS_SHADER_READ_BIT;
      stage_flags = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
    } break;
    case VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL: {
      mask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
      stage_flags = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    } break;
    case VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL: {
      mask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
      stage_flags = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    } break;
    case VK_IMAGE_LAYOUT_ATTACHMENT_OPTIMAL: {
      if ((image_aspect & VK_IMAGE_ASPECT_DEPTH_BIT) != 0) {
        mask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        stage_flags = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
      } else {
        mask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        stage_flags = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
      }
    } break;
    case VK_IMAGE_LAYOUT_GENERAL: {
      mask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
      stage_flags = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
    } break;
    case VK_IMAGE_LAYOUT_PRESENT_SRC_KHR: {
      mask = 0;
      stage_flags = VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT;
    } break;
    default: {
      mask = 0;
      stage_flags = VK_PIPELINE_STAGE_ALL_GRAPHICS_BIT;
    } break;
  }
}

void Platform::AddTemporaryBufferSyncAction(std::function<void()>&& action) {
  auto& graphics = GetInstance();
  graphics.temporary_buffer_sync_actions.emplace_back(action);
}

void Platform::AddBufferSyncAction(const std::string& action_name, std::function<void()>&& action) {
  auto& graphics = GetInstance();
  graphics.buffer_sync_actions[action_name] = action;
}

void Platform::RemoveBufferSyncAction(const std::string& action_name) {
  if (auto& graphics = GetInstance();
      graphics.buffer_sync_actions.find(action_name) != graphics.buffer_sync_actions.end()) {
    graphics.buffer_sync_actions.erase(action_name);
  }
}

void Platform::RecordCommandsMainQueue(const std::function<void(VkCommandBuffer vk_command_buffer)>& action) {
  auto& graphics = GetInstance();
  const unsigned vk_command_buffer_index = graphics.used_command_buffer_size_;
  const auto current_frame_index = graphics.current_frame_index_;
  if (vk_command_buffer_index >= graphics.command_buffer_pool_[current_frame_index].size()) {
    graphics.command_buffer_pool_[current_frame_index].emplace_back(std::make_shared<CommandBuffer>());
  }
  const auto& vk_command_buffer = graphics.command_buffer_pool_[current_frame_index][vk_command_buffer_index];
  if (vk_command_buffer->Record(action)) {
    graphics.used_command_buffer_size_++;
  }
}

void Platform::RecordCommandsComputeQueue(const std::function<void(VkCommandBuffer vk_command_buffer)>& action) {
  auto& graphics = GetInstance();
  if (!graphics.compute_queue_ || !graphics.compute_command_pool_) {
    RecordCommandsMainQueue(action);
    return;
  }
  const unsigned vk_command_buffer_index = graphics.used_compute_command_buffer_size_;
  const auto current_frame_index = graphics.current_frame_index_;
  if (vk_command_buffer_index >= graphics.compute_command_buffer_pool_[current_frame_index].size()) {
    graphics.compute_command_buffer_pool_[current_frame_index].emplace_back(
        std::make_shared<CommandBuffer>(graphics.compute_command_pool_->GetVkCommandPool()));
  }
  const auto& vk_command_buffer = graphics.compute_command_buffer_pool_[current_frame_index][vk_command_buffer_index];
  if (vk_command_buffer->Record(action)) {
    graphics.used_compute_command_buffer_size_++;
  }
}

void Platform::RecordRenderCommands(const VkRenderingInfo& rendering_info, const VkCommandBuffer vk_command_buffer,
                                    const std::function<void()>& action) {
  BeginRendering(vk_command_buffer, rendering_info);
  action();
  EndRendering(vk_command_buffer);
}

void Platform::BeginRendering(const VkCommandBuffer vk_command_buffer, const VkRenderingInfo& rendering_info) {
  GetInstance().PrepareGpuTimestampCommands(vk_command_buffer);
  vkCmdBeginRendering(vk_command_buffer, &rendering_info);
}

void Platform::EndRendering(const VkCommandBuffer vk_command_buffer) {
  vkCmdEndRendering(vk_command_buffer);
}

void Platform::DrawIndexed(const VkCommandBuffer vk_command_buffer, const uint32_t index_count,
                           const uint32_t instance_count, const uint32_t first_index, const int32_t vertex_offset,
                           const uint32_t first_instance) {
  vkCmdDrawIndexed(vk_command_buffer, index_count, instance_count, first_index, vertex_offset, first_instance);
}

void Platform::Draw(const VkCommandBuffer vk_command_buffer, const uint32_t vertex_count, const uint32_t instance_count,
                    const uint32_t first_vertex, const uint32_t first_instance) {
  vkCmdDraw(vk_command_buffer, vertex_count, instance_count, first_vertex, first_instance);
}

void Platform::CopyBuffer(const VkCommandBuffer vk_command_buffer, const Buffer& source, const Buffer& destination,
                          const VkDeviceSize size, const VkDeviceSize source_offset,
                          const VkDeviceSize destination_offset) {
  const VkBufferCopy region{source_offset, destination_offset, size};
  vkCmdCopyBuffer(vk_command_buffer, source.GetVkBuffer(), destination.GetVkBuffer(), 1, &region);
}

void Platform::DrawIndexedIndirect(const VkCommandBuffer vk_command_buffer, const Buffer& buffer,
                                   const VkDeviceSize offset, const uint32_t draw_count, const uint32_t stride) {
  vkCmdDrawIndexedIndirect(vk_command_buffer, buffer.GetVkBuffer(), offset, draw_count, stride);
}

void Platform::DrawMeshTasksIndirect(const VkCommandBuffer vk_command_buffer, const Buffer& buffer,
                                     const VkDeviceSize offset, const uint32_t draw_count, const uint32_t stride) {
  vkCmdDrawMeshTasksIndirectEXT(vk_command_buffer, buffer.GetVkBuffer(), offset, draw_count, stride);
}

void Platform::ClearColorImage(const VkCommandBuffer vk_command_buffer, const Image& image,
                               const VkClearColorValue& value, const uint32_t range_count,
                               const VkImageSubresourceRange* ranges) {
  vkCmdClearColorImage(vk_command_buffer, image.GetVkImage(), image.GetLayout(), &value, range_count, ranges);
}

void Platform::ClearDepthStencilImage(const VkCommandBuffer vk_command_buffer, const Image& image,
                                      const VkClearDepthStencilValue& value, const uint32_t range_count,
                                      const VkImageSubresourceRange* ranges) {
  vkCmdClearDepthStencilImage(vk_command_buffer, image.GetVkImage(), image.GetLayout(), &value, range_count, ranges);
}

void Platform::WaitForDeviceIdle() {
  const auto& graphics = GetInstance();
  const std::lock_guard queue_lock(GetQueueHostMutex());
  CheckVk(vkDeviceWaitIdle(graphics.vk_device_));
}

void Platform::DrainGpuResourceWork() {
  if (!Initialized()) {
    return;
  }
  WaitForFrameSubmissions("GPU Resource Drain Fence Wait");
  GeometryStorage::WaitForPendingUploads();
  BottomLevelAccelerationStructure::WaitForStaticBuilds();
  TextureStorage::DeviceSync();
  if (const auto gpu_service = TryGetGpuService();
      gpu_service && gpu_service->GetLifecycleState() == GpuService::LifecycleState::Running) {
    gpu_service->WaitIdle();
  }
  WaitForDeviceIdle();
}

void Platform::WaitForFrameSubmissions(const std::string& wait_name) {
  auto& graphics = GetInstance();
  if (!graphics.initialized || graphics.vk_device_ == VK_NULL_HANDLE) {
    return;
  }
  for (uint32_t frame_index = 0; frame_index < graphics.frame_slot_submitted_.size(); ++frame_index) {
    if (graphics.frame_slot_submitted_[frame_index]) {
      graphics.WaitForFrameSlotSubmission(frame_index, wait_name);
    }
  }
}

void Platform::WaitForFrameSubmission(const uint32_t frame_index, const std::string& wait_name) {
  auto& graphics = GetInstance();
  if (!graphics.initialized || graphics.vk_device_ == VK_NULL_HANDLE) {
    return;
  }
  graphics.WaitForFrameSlotSubmission(frame_index, wait_name);
}

void Platform::TransitImageLayout(VkCommandBuffer vk_command_buffer, const VkImage target_image,
                                  const VkFormat image_format, const uint32_t layer_count,
                                  const VkImageLayout old_layout, const VkImageLayout new_layout,
                                  const uint32_t mip_levels, const uint32_t src_queue_family_index,
                                  const uint32_t dst_queue_family_index, const bool release_barrier) {
  VkImageMemoryBarrier barrier{};
  barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
  barrier.oldLayout = old_layout;
  barrier.newLayout = new_layout;
  barrier.srcQueueFamilyIndex = src_queue_family_index;
  barrier.dstQueueFamilyIndex = dst_queue_family_index;
  barrier.image = target_image;
  if (image_format == Constants::texture_2d || image_format == Constants::render_texture_color ||
      image_format == Constants::g_buffer_attribute || image_format == Constants::g_buffer_utility) {
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
  } else if (image_format == Constants::render_texture_depth || image_format == Constants::shadow_map) {
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
  } else if (const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>();
             window_layer && image_format == GetSwapchain()->GetImageFormat()) {
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
  } else {
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
  }

  barrier.subresourceRange.baseMipLevel = 0;
  barrier.subresourceRange.levelCount = mip_levels;
  barrier.subresourceRange.baseArrayLayer = 0;
  barrier.subresourceRange.layerCount = layer_count;

  VkPipelineStageFlags source_stage;
  VkPipelineStageFlags destination_stage;

  SelectStageFlagsAccessMask(old_layout, barrier.subresourceRange.aspectMask, barrier.srcAccessMask, source_stage);
  SelectStageFlagsAccessMask(new_layout, barrier.subresourceRange.aspectMask, barrier.dstAccessMask, destination_stage);
  if (const auto& swapchain = GetSwapchain();
      swapchain && target_image == swapchain->GetVkImage() && old_layout == VK_IMAGE_LAYOUT_UNDEFINED &&
      (new_layout == VK_IMAGE_LAYOUT_GENERAL || new_layout == VK_IMAGE_LAYOUT_ATTACHMENT_OPTIMAL)) {
    source_stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
  }
  if (src_queue_family_index != VK_QUEUE_FAMILY_IGNORED || dst_queue_family_index != VK_QUEUE_FAMILY_IGNORED) {
    if (release_barrier) {
      barrier.dstAccessMask = 0;
      destination_stage = VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT;
    } else {
      barrier.srcAccessMask = 0;
      source_stage = VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT;
    }
  }

  vkCmdPipelineBarrier(vk_command_buffer, source_stage, destination_stage, 0, 0, nullptr, 0, nullptr, 1, &barrier);
}
const std::string& Platform::GetShaderGlobalDefines() {
  const auto& graphics = GetInstance();
  return graphics.shader_global_defines;
}

size_t Platform::GetMaxBoneAmount() {
  const auto& graphics = GetInstance();
  return graphics.max_bone_amount_;
}

size_t Platform::GetMaxShadowCascadeAmount() {
  const auto& graphics = GetInstance();
  return graphics.max_shadow_cascade_amount_;
}

void Platform::ImmediateSubmit(const std::function<void(VkCommandBuffer vk_command_buffer)>& action) {
  GetGpuService().SubmitImmediate(action);
}

void Platform::ImmediateSubmitWithGpuTimestamp(const std::string& name,
                                               const std::function<void(VkCommandBuffer vk_command_buffer)>& action) {
  ImmediateSubmitWithGpuTimestamp(LegacyGpuTimestampMetadata(name), action);
}

void Platform::ImmediateSubmitWithGpuTimestamp(const GpuTimestampScopeMetadata& metadata,
                                               const std::function<void(VkCommandBuffer vk_command_buffer)>& action) {
  auto& graphics = GetInstance();
  const std::scoped_lock timestamp_lock(graphics.immediate_gpu_timestamp_mutex_);
  if (!graphics.gpu_timestamp_capture_enabled_ || !graphics.gpu_timestamp_capture_available_ ||
      graphics.immediate_gpu_timestamp_query_pool_ == VK_NULL_HANDLE) {
    ImmediateSubmit(action);
    return;
  }
  ImmediateSubmit([&](const VkCommandBuffer vk_command_buffer) {
    vkCmdResetQueryPool(vk_command_buffer, graphics.immediate_gpu_timestamp_query_pool_, 0, 2);
    vkCmdWriteTimestamp(vk_command_buffer, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                        graphics.immediate_gpu_timestamp_query_pool_, 0);
    action(vk_command_buffer);
    vkCmdWriteTimestamp(vk_command_buffer, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
                        graphics.immediate_gpu_timestamp_query_pool_, 1);
  });
  uint64_t timestamps[2]{};
  if (vkGetQueryPoolResults(graphics.vk_device_, graphics.immediate_gpu_timestamp_query_pool_, 0, 2, sizeof(timestamps),
                            timestamps, sizeof(uint64_t), VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) {
    const auto ticks = TimestampDelta(timestamps[0], timestamps[1], graphics.gpu_timestamp_valid_bits_);
    graphics.AccumulateImmediateGpuTimestamp(
        metadata, static_cast<double>(ticks) * graphics.gpu_timestamp_period_nanoseconds_ / 1.0e6);
  }
}

void Platform::ImmediateSubmitWithGpuTimestamps(const std::string& total_name,
                                                const std::vector<ImmediateGpuTimestampAction>& actions) {
  auto& graphics = GetInstance();
  const std::scoped_lock timestamp_lock(graphics.immediate_gpu_timestamp_mutex_);
  const uint32_t query_count = static_cast<uint32_t>(actions.size() * 2u + 2u);
  if (!graphics.gpu_timestamp_capture_enabled_ || !graphics.gpu_timestamp_capture_available_ ||
      graphics.immediate_gpu_timestamp_query_pool_ == VK_NULL_HANDLE || query_count > kGpuTimestampQueriesPerFrame) {
    ImmediateSubmit([&](const VkCommandBuffer command_buffer) {
      for (const auto& entry : actions) {
        entry.action(command_buffer);
      }
    });
    return;
  }
  ImmediateSubmit([&](const VkCommandBuffer command_buffer) {
    vkCmdResetQueryPool(command_buffer, graphics.immediate_gpu_timestamp_query_pool_, 0, query_count);
    vkCmdWriteTimestamp(command_buffer, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, graphics.immediate_gpu_timestamp_query_pool_,
                        0);
    uint32_t query = 1;
    for (const auto& entry : actions) {
      vkCmdWriteTimestamp2(command_buffer, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                           graphics.immediate_gpu_timestamp_query_pool_, query++);
      entry.action(command_buffer);
      vkCmdWriteTimestamp2(command_buffer, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                           graphics.immediate_gpu_timestamp_query_pool_, query++);
    }
    vkCmdWriteTimestamp(command_buffer, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
                        graphics.immediate_gpu_timestamp_query_pool_, query);
  });
  std::vector<uint64_t> timestamps(query_count);
  if (vkGetQueryPoolResults(graphics.vk_device_, graphics.immediate_gpu_timestamp_query_pool_, 0, query_count,
                            timestamps.size() * sizeof(uint64_t), timestamps.data(), sizeof(uint64_t),
                            VK_QUERY_RESULT_64_BIT) != VK_SUCCESS) {
    return;
  }
  const auto milliseconds = [&](const uint32_t begin, const uint32_t end) {
    return static_cast<double>(TimestampDelta(timestamps[begin], timestamps[end], graphics.gpu_timestamp_valid_bits_)) *
           graphics.gpu_timestamp_period_nanoseconds_ / 1.0e6;
  };
  graphics.AccumulateImmediateGpuTimestamp(LegacyGpuTimestampMetadata(total_name), milliseconds(0, query_count - 1u));
  for (uint32_t index = 0; index < actions.size(); ++index) {
    graphics.AccumulateImmediateGpuTimestamp(LegacyGpuTimestampMetadata(actions[index].name),
                                             milliseconds(index * 2u + 1u, index * 2u + 2u));
  }
}

void Platform::SetGpuTimestampCaptureEnabled(const bool enabled) {
  auto& graphics = GetInstance();
  if (!enabled && graphics.gpu_timestamp_capture_enabled_) {
    WaitForFrameSubmissions("Profiler Capture Stop Fence Wait");
  }
  const std::scoped_lock timestamp_lock(graphics.immediate_gpu_timestamp_mutex_);
  if (enabled && graphics.gpu_timestamp_frames_.empty()) {
    graphics.InitializeGpuTimestampResources();
  }
  const bool next_enabled = enabled && graphics.gpu_timestamp_capture_available_;
  if (next_enabled == graphics.gpu_timestamp_capture_enabled_) {
    return;
  }
  graphics.gpu_timestamp_capture_enabled_ = next_enabled;
  if (next_enabled) {
    ++graphics.gpu_timestamp_capture_session_index_;
    graphics.PrepareGpuTimestampFrame(graphics.current_frame_index_);
  } else if (graphics.current_frame_index_ < graphics.gpu_timestamp_frames_.size()) {
    auto& frame = graphics.gpu_timestamp_frames_[graphics.current_frame_index_];
    frame.next_query = 0;
    frame.next_scope_order = 0;
    frame.skipped_scope_count = 0;
    frame.application_frame_index = 0;
    frame.capture_session_index = 0;
    frame.reset_recorded = false;
    frame.capacity_warning_reported = false;
    frame.scopes.clear();
  }
}

bool Platform::GpuTimestampCaptureEnabled() {
  const auto& graphics = GetInstance();
  return graphics.gpu_timestamp_capture_enabled_;
}

bool Platform::GpuTimestampCaptureAvailable() {
  auto& graphics = GetInstance();
  const std::scoped_lock timestamp_lock(graphics.immediate_gpu_timestamp_mutex_);
  return graphics.gpu_timestamp_capture_available_;
}

void Platform::ResetGpuTimestampStats() {
  WaitForFrameSubmissions("Timing Reset Fence Wait");
  auto& graphics = GetInstance();
  {
    const std::scoped_lock stats_lock(graphics.gpu_timestamp_stats_mutex_);
    graphics.gpu_timestamp_stats_.clear();
    graphics.gpu_timestamp_frame_history_.clear();
  }
  {
    const std::scoped_lock stats_lock(graphics.cpu_timing_stats_mutex_);
    graphics.cpu_timing_stats_.clear();
  }
  for (uint32_t frame_index = 0; frame_index < graphics.gpu_timestamp_frames_.size(); ++frame_index) {
    graphics.PrepareGpuTimestampFrame(frame_index);
  }
}

void Platform::RemoveGpuTimestampOwnerHistory(const std::string& owner_name) {
  if (owner_name.empty())
    return;
  WaitForFrameSubmissions("Package Profiler Cleanup Fence Wait");
  auto& graphics = GetInstance();
  for (auto& frame : graphics.gpu_timestamp_frames_) {
    frame.scopes.erase(std::remove_if(frame.scopes.begin(), frame.scopes.end(),
                                      [&](const auto& scope) {
                                        return scope.query_sample.metadata.owner_name == owner_name;
                                      }),
                       frame.scopes.end());
  }
  const std::scoped_lock stats_lock(graphics.gpu_timestamp_stats_mutex_);
  for (auto& frame : graphics.gpu_timestamp_frame_history_) {
    frame.samples.erase(std::remove_if(frame.samples.begin(), frame.samples.end(),
                                       [&](const auto& sample) {
                                         return sample.metadata.owner_name == owner_name;
                                       }),
                        frame.samples.end());
    if (frame.samples.empty()) {
      frame.span_milliseconds = 0.0;
      continue;
    }
    double first = frame.samples.front().begin_offset_milliseconds;
    double last = frame.samples.front().end_offset_milliseconds;
    for (const auto& sample : frame.samples) {
      first = std::min(first, sample.begin_offset_milliseconds);
      last = std::max(last, sample.end_offset_milliseconds);
    }
    frame.span_milliseconds = std::max(0.0, last - first);
  }
  graphics.gpu_timestamp_stats_.clear();
  for (const auto& frame : graphics.gpu_timestamp_frame_history_) {
    for (const auto& sample : frame.samples) {
      auto& stats = graphics.gpu_timestamp_stats_[sample.metadata.display_name];
      stats.name = sample.metadata.display_name;
      stats.AddSample(sample.duration_milliseconds);
    }
  }
}

std::vector<GpuTimestampStats> Platform::GetGpuTimestampStats() {
  auto& graphics = GetInstance();
  std::vector<GpuTimestampStats> result;
  {
    const std::scoped_lock stats_lock(graphics.gpu_timestamp_stats_mutex_);
    result.reserve(graphics.gpu_timestamp_stats_.size());
    for (const auto& [name, stats] : graphics.gpu_timestamp_stats_) {
      result.emplace_back(stats);
    }
  }
  std::sort(result.begin(), result.end(), [](const auto& left, const auto& right) {
    return left.name < right.name;
  });
  return result;
}

std::vector<GpuTimestampFrameSnapshot> Platform::GetGpuTimestampFrameHistory() {
  auto& graphics = GetInstance();
  const std::scoped_lock stats_lock(graphics.gpu_timestamp_stats_mutex_);
  auto history = graphics.gpu_timestamp_frame_history_;
  std::stable_sort(history.begin(), history.end(), [](const auto& left, const auto& right) {
    return std::tie(left.capture_session_index, left.application_frame_index) <
           std::tie(right.capture_session_index, right.application_frame_index);
  });
  return history;
}

std::vector<GpuTimestampStats> Platform::GetCpuTimingStats() {
  auto& graphics = GetInstance();
  std::vector<GpuTimestampStats> result;
  {
    const std::scoped_lock stats_lock(graphics.cpu_timing_stats_mutex_);
    result.reserve(graphics.cpu_timing_stats_.size());
    for (const auto& [name, stats] : graphics.cpu_timing_stats_) {
      result.emplace_back(stats);
    }
  }
  std::sort(result.begin(), result.end(), [](const auto& left, const auto& right) {
    return left.name < right.name;
  });
  return result;
}

void Platform::RecordCpuTimingSample(const std::string& name, const double milliseconds) {
  auto& graphics = GetInstance();
  if (graphics.gpu_timestamp_capture_enabled_) {
    graphics.AccumulateCpuTiming(name, milliseconds);
  }
}

GpuMemorySnapshot Platform::GetGpuMemorySnapshot() {
  auto& graphics = GetInstance();
  GpuMemorySnapshot result;
  if (graphics.vma_allocator_ == VK_NULL_HANDLE || !graphics.selected_physical_device) {
    return result;
  }
  VmaTotalStatistics statistics{};
  vmaCalculateStatistics(graphics.vma_allocator_, &statistics);
  std::array<VmaBudget, VK_MAX_MEMORY_HEAPS> budgets{};
  vmaGetHeapBudgets(graphics.vma_allocator_, budgets.data());
  const auto& memory_properties = graphics.selected_physical_device->vk_physical_device_memory_properties;
  const auto& total = statistics.total.statistics;
  result.block_count = total.blockCount;
  result.allocation_count = total.allocationCount;
  result.block_bytes = total.blockBytes;
  result.allocation_bytes = total.allocationBytes;
  result.heaps.reserve(memory_properties.memoryHeapCount);
  for (uint32_t heap_index = 0; heap_index < memory_properties.memoryHeapCount; ++heap_index) {
    const auto& heap = memory_properties.memoryHeaps[heap_index];
    const auto& heap_statistics = statistics.memoryHeap[heap_index].statistics;
    const auto& budget = budgets[heap_index];
    result.heaps.emplace_back(GpuMemoryHeapStats{heap_index, (heap.flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0,
                                                 heap.size, heap_statistics.blockCount, heap_statistics.allocationCount,
                                                 heap_statistics.blockBytes, heap_statistics.allocationBytes,
                                                 budget.usage, budget.budget});
  }
  return result;
}

GpuDeviceFingerprint Platform::GetGpuDeviceFingerprint() {
  GpuDeviceFingerprint fingerprint;
  const auto& physical_device = GetSelectedPhysicalDevice();
  if (!physical_device) {
    return fingerprint;
  }
  const auto& properties = physical_device->properties;
  const auto& vulkan11 = physical_device->vulkan11_properties;
  const auto& vulkan12 = physical_device->vulkan12_properties;
  fingerprint.device_name = properties.deviceName;
  fingerprint.vendor_id = properties.vendorID;
  fingerprint.device_id = properties.deviceID;
  fingerprint.device_type = static_cast<uint32_t>(properties.deviceType);
  fingerprint.driver_version = properties.driverVersion;
  fingerprint.api_version = properties.apiVersion;
  fingerprint.driver_id = static_cast<uint32_t>(vulkan12.driverID);
  fingerprint.driver_name = vulkan12.driverName;
  fingerprint.driver_info = vulkan12.driverInfo;
  std::copy_n(properties.pipelineCacheUUID, VK_UUID_SIZE, fingerprint.pipeline_cache_uuid.begin());
  std::copy_n(vulkan11.deviceUUID, VK_UUID_SIZE, fingerprint.device_uuid.begin());
  std::copy_n(vulkan11.driverUUID, VK_UUID_SIZE, fingerprint.driver_uuid.begin());
  fingerprint.conformance_version = {vulkan12.conformanceVersion.major, vulkan12.conformanceVersion.minor,
                                     vulkan12.conformanceVersion.subminor, vulkan12.conformanceVersion.patch};
  return fingerprint;
}

bool Platform::GraphicsValidationEnabled() {
#ifdef GRAPHICS_VALIDATION
  return true;
#else
  return false;
#endif
}

GpuTimestampScopeToken Platform::BeginGpuTimestampScope(const VkCommandBuffer vk_command_buffer,
                                                        const std::string& name) {
  return BeginGpuTimestampScope(vk_command_buffer, LegacyGpuTimestampMetadata(name));
}

GpuTimestampScopeToken Platform::BeginGpuTimestampScope(const VkCommandBuffer vk_command_buffer,
                                                        const GpuTimestampScopeMetadata& metadata) {
  auto& graphics = GetInstance();
  GpuTimestampScopeToken token;
  if (!graphics.gpu_timestamp_capture_enabled_ || !graphics.gpu_timestamp_capture_available_ ||
      graphics.current_frame_index_ >= graphics.gpu_timestamp_frames_.size()) {
    return token;
  }
  auto& frame = graphics.gpu_timestamp_frames_[graphics.current_frame_index_];
  if (frame.query_pool == VK_NULL_HANDLE || frame.next_query + 2 > kGpuTimestampQueriesPerFrame) {
    ++frame.skipped_scope_count;
    if (!frame.capacity_warning_reported) {
      EVOENGINE_WARNING("GPU timestamp capacity exhausted for the current frame; remaining scopes were skipped.")
      frame.capacity_warning_reported = true;
    }
    return token;
  }
  graphics.PrepareGpuTimestampCommands(vk_command_buffer);
  token.metadata = metadata;
  if (token.metadata.stable_pass_id.empty())
    token.metadata.stable_pass_id = token.metadata.display_name;
  if (token.metadata.display_name.empty())
    token.metadata.display_name = token.metadata.stable_pass_id;
  token.frame_index = graphics.current_frame_index_;
  token.application_frame_index = frame.application_frame_index;
  token.capture_session_index = frame.capture_session_index;
  token.order_index = frame.next_scope_order++;
  token.begin_query = frame.next_query++;
  token.end_query = frame.next_query++;
  token.valid = true;
  vkCmdWriteTimestamp2(vk_command_buffer, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, frame.query_pool, token.begin_query);
  return token;
}

void Platform::EndGpuTimestampScope(const VkCommandBuffer vk_command_buffer, const GpuTimestampScopeToken& token) {
  auto& graphics = GetInstance();
  if (!token.valid || token.frame_index >= graphics.gpu_timestamp_frames_.size()) {
    return;
  }
  auto& frame = graphics.gpu_timestamp_frames_[token.frame_index];
  if (token.application_frame_index != frame.application_frame_index ||
      token.capture_session_index != frame.capture_session_index) {
    return;
  }
  vkCmdWriteTimestamp2(vk_command_buffer, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, frame.query_pool, token.end_query);
  frame.scopes.push_back({{token.metadata, token.order_index, token.begin_query, token.end_query}});
}

GpuService& Platform::GetGpuService() {
  const auto gpu_service = TryGetGpuService();
  if (!gpu_service) {
    throw std::runtime_error("GpuService has not been created.");
  }
  return *gpu_service;
}

std::mutex& Platform::GetQueueHostMutex() {
  static std::mutex mutex;
  return mutex;
}

GpuService* Platform::TryGetGpuService() {
  const auto application = ApplicationContext::TryGet();
  if (!application) {
    return nullptr;
  }
  return application->GetPlatform().gpu_service_.get();
}

int Platform::GetMaxFramesInFlight() {
  return kMaxFramesInFlight;
}

void Platform::NotifyRecreateSwapChain() {
  auto& graphics = GetInstance();
  graphics.recreate_swap_chain_ = true;
}

PFN_vkVoidFunction Platform::GetVulkanInstanceFunction(const char* name) {
  return vkGetInstanceProcAddr(GetVkInstance(), name);
}

VkInstance Platform::GetVkInstance() {
  const auto& graphics = GetInstance();
  return graphics.vk_instance_;
}

const std::shared_ptr<Platform::PhysicalDevice>& Platform::GetSelectedPhysicalDevice() {
  const auto& graphics = GetInstance();
  return graphics.selected_physical_device;
}

VkFormatProperties3 Platform::GetPhysicalDeviceFormatProperties(const VkFormat format) {
  const auto& physical_device = GetSelectedPhysicalDevice();
  if (!physical_device) {
    throw std::runtime_error("Physical device is unavailable.");
  }
  VkFormatProperties3 format_properties{};
  format_properties.sType = VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_3;
  VkFormatProperties2 format_properties_2{};
  format_properties_2.sType = VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_2;
  format_properties_2.pNext = &format_properties;
  vkGetPhysicalDeviceFormatProperties2(physical_device->vk_physical_device, format, &format_properties_2);
  return format_properties;
}

bool Platform::SupportsCubemapFormat(const VkFormat format, const uint32_t resolution, const uint32_t mip_levels) {
  const auto& physical_device = GetSelectedPhysicalDevice();
  if (!physical_device || resolution == 0 || mip_levels == 0) {
    return false;
  }
  constexpr VkFormatFeatureFlags2 required_features =
      VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_FILTER_LINEAR_BIT |
      VK_FORMAT_FEATURE_2_COLOR_ATTACHMENT_BIT | VK_FORMAT_FEATURE_2_TRANSFER_SRC_BIT |
      VK_FORMAT_FEATURE_2_TRANSFER_DST_BIT;
  if ((GetPhysicalDeviceFormatProperties(format).optimalTilingFeatures & required_features) != required_features) {
    return false;
  }

  VkPhysicalDeviceImageFormatInfo2 image_info{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_IMAGE_FORMAT_INFO_2};
  image_info.format = format;
  image_info.type = VK_IMAGE_TYPE_2D;
  image_info.tiling = VK_IMAGE_TILING_OPTIMAL;
  image_info.usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                     VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
  image_info.flags = VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT;

  VkImageFormatProperties2 image_properties{VK_STRUCTURE_TYPE_IMAGE_FORMAT_PROPERTIES_2};
  if (vkGetPhysicalDeviceImageFormatProperties2(physical_device->vk_physical_device, &image_info, &image_properties) !=
      VK_SUCCESS) {
    return false;
  }
  const auto& properties = image_properties.imageFormatProperties;
  if (properties.maxExtent.width < resolution || properties.maxExtent.height < resolution ||
      properties.maxMipLevels < mip_levels || properties.maxArrayLayers < 6 ||
      (properties.sampleCounts & VK_SAMPLE_COUNT_1_BIT) == 0) {
    return false;
  }
  return true;
}

VkDevice Platform::GetVkDevice() {
  const auto& graphics = GetInstance();
  return graphics.vk_device_;
}

uint32_t Platform::GetGraphicsAndComputeQueueFamilyIndex() {
  const auto& graphics = GetInstance();
  if (!graphics.selected_physical_device ||
      !graphics.selected_physical_device->queue_family_indices.graphics_and_compute_family.has_value()) {
    throw std::runtime_error("Graphics/compute queue family is unavailable.");
  }
  return graphics.selected_physical_device->queue_family_indices.graphics_and_compute_family.value();
}

uint32_t Platform::GetComputeQueueFamilyIndex() {
  const auto& graphics = GetInstance();
  if (!graphics.selected_physical_device ||
      !graphics.selected_physical_device->queue_family_indices.compute_family.has_value()) {
    throw std::runtime_error("Compute queue family is unavailable.");
  }
  return graphics.selected_physical_device->queue_family_indices.compute_family.value();
}

bool Platform::HasDedicatedComputeQueue() {
  const auto& graphics = GetInstance();
  return graphics.selected_physical_device &&
         graphics.selected_physical_device->queue_family_indices.HasDedicatedComputeFamily();
}

std::vector<uint32_t> Platform::GetGraphicsComputeQueueFamilyIndices() {
  std::vector<uint32_t> queue_family_indices{GetGraphicsAndComputeQueueFamilyIndex()};
  const auto compute_queue_family_index = GetComputeQueueFamilyIndex();
  if (compute_queue_family_index != queue_family_indices.front()) {
    queue_family_indices.emplace_back(compute_queue_family_index);
  }
  return queue_family_indices;
}

uint32_t Platform::GetCurrentFrameIndex() {
  const auto& graphics = GetInstance();
  return graphics.current_frame_index_;
}

uint32_t Platform::GetNextImageIndex() {
  const auto& graphics = GetInstance();
  return graphics.next_image_index_;
}

VkCommandPool Platform::GetVkCommandPool() {
  const auto& graphics = GetInstance();
  return graphics.command_pool_->GetVkCommandPool();
}

VkCommandPool Platform::GetComputeVkCommandPool() {
  const auto& graphics = GetInstance();
  if (graphics.compute_command_pool_) {
    return graphics.compute_command_pool_->GetVkCommandPool();
  }
  return graphics.command_pool_->GetVkCommandPool();
}

const std::unique_ptr<CommandQueue>& Platform::GetMainQueue() {
  const auto& graphics = GetInstance();
  return graphics.main_queue_;
}

CommandQueue* Platform::TryGetDedicatedComputeQueue() {
  const auto& graphics = GetInstance();
  return graphics.compute_queue_.get();
}

const std::unique_ptr<CommandQueue>& Platform::GetImmediateSubmitQueue() {
  const auto& graphics = GetInstance();
  return graphics.immediate_submit_queue_;
}

const std::unique_ptr<CommandQueue>& Platform::GetPresentQueue() {
  const auto& graphics = GetInstance();
  return graphics.present_queue_;
}

VmaAllocator Platform::GetVmaAllocator() {
  const auto& graphics = GetInstance();
  return graphics.vma_allocator_;
}

const std::shared_ptr<Swapchain>& Platform::GetSwapchain() {
  const auto& graphics = GetInstance();
  return graphics.swapchain_;
}

const std::unique_ptr<DescriptorPool>& Platform::GetDescriptorPool() {
  const auto& graphics = GetInstance();
  return graphics.descriptor_pool_;
}

unsigned Platform::GetSwapchainVersion() {
  const auto& graphics = GetInstance();
  return graphics.swapchain_version_;
}

VkSurfaceFormatKHR Platform::GetVkSurfaceFormat() {
  const auto& graphics = GetInstance();
  return graphics.vk_surface_format_;
}

VkResult CreateDebugUtilsMessengerExt(VkInstance instance, const VkDebugUtilsMessengerCreateInfoEXT* p_create_info,
                                      const VkAllocationCallbacks* p_allocator,
                                      VkDebugUtilsMessengerEXT* p_debug_messenger) {
  if (const auto func = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
          vkGetInstanceProcAddr(instance, "vkCreateDebugUtilsMessengerEXT"));
      func != nullptr) {
    return func(instance, p_create_info, p_allocator, p_debug_messenger);
  } else {
    return VK_ERROR_EXTENSION_NOT_PRESENT;
  }
}

void DestroyDebugUtilsMessengerExt(const VkInstance instance, const VkDebugUtilsMessengerEXT debug_messenger,
                                   const VkAllocationCallbacks* p_allocator) {
  if (const auto func = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
          vkGetInstanceProcAddr(instance, "vkDestroyDebugUtilsMessengerEXT"));
      func != nullptr) {
    func(instance, debug_messenger, p_allocator);
  }
}

void PopulateDebugMessengerCreateInfo(VkDebugUtilsMessengerCreateInfoEXT& debug_utils_messenger_create_info) {
  debug_utils_messenger_create_info = {};
  debug_utils_messenger_create_info.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
  debug_utils_messenger_create_info.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_VERBOSE_BIT_EXT |
                                                      VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                                                      VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
  debug_utils_messenger_create_info.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                                                  VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                                                  VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
  debug_utils_messenger_create_info.pfnUserCallback = DebugCallback;
  debug_utils_messenger_create_info.pUserData = nullptr;
}

bool Platform::PhysicalDevice::CheckExtensionSupport(const std::string& required_extension_name) const {
  return supported_vk_extensions.find(required_extension_name) != supported_vk_extensions.end();
}

uint32_t Platform::PhysicalDevice::FindMemoryType(uint32_t type_filter, VkMemoryPropertyFlags properties) const {
  for (uint32_t i = 0; i < vk_physical_device_memory_properties.memoryTypeCount; i++) {
    if ((type_filter & (1 << i)) &&
        (vk_physical_device_memory_properties.memoryTypes[i].propertyFlags & properties) == properties) {
      return i;
    }
  }
  throw std::runtime_error("failed to find suitable memory type!");
}

bool Platform::PhysicalDevice::Suitable(const std::vector<std::string>& required_extension_names) const {
  if (!queue_family_indices.graphics_and_compute_family.has_value())
    return false;
  if (!queue_family_indices.compute_family.has_value())
    return false;
  bool support_check = true;
  for (const auto& i : required_extension_names) {
    if (!CheckExtensionSupport(i)) {
      EVOENGINE_WARNING("Current device doesn't support " + i + " extension!")
      support_check = false;
    }
  }
  if (!support_check)
    return false;
  const auto& graphics_settings = ApplicationContext::Get().GetApplicationInfo().graphics_settings;
  const auto reject_descriptor_indexing_feature = [&](const char* feature) {
    EVOENGINE_WARNING(
        std::string("Current device is missing required standard-renderer descriptor-indexing feature: ") + feature)
    return false;
  };
  if (vulkan12_features.runtimeDescriptorArray != VK_TRUE)
    return reject_descriptor_indexing_feature("runtimeDescriptorArray");
  if (vulkan12_features.descriptorBindingPartiallyBound != VK_TRUE)
    return reject_descriptor_indexing_feature("descriptorBindingPartiallyBound");
  if (vulkan12_features.shaderSampledImageArrayNonUniformIndexing != VK_TRUE)
    return reject_descriptor_indexing_feature("shaderSampledImageArrayNonUniformIndexing");

  const auto sampled_descriptor_limit =
      std::min({properties.limits.maxPerStageDescriptorSamplers, properties.limits.maxDescriptorSetSamplers,
                properties.limits.maxPerStageDescriptorSampledImages, properties.limits.maxDescriptorSetSampledImages,
                properties.limits.maxPerStageResources});
  const auto reject_capacity = [&](const char* resource_type, const uint64_t capacity, const uint64_t requested_slot) {
    EVOENGINE_WARNING(resource_type << " descriptor array rejected: requested slot " << requested_slot
                                    << ", configured capacity " << capacity << ", current occupancy 0, device limit "
                                    << sampled_descriptor_limit << ".")
    return false;
  };
  const uint64_t texture_2d_capacity = graphics_settings.max_texture_2d_resource_size;
  const uint64_t cubemap_capacity = graphics_settings.max_cubemap_resource_size;
  if (texture_2d_capacity == 0 || texture_2d_capacity > sampled_descriptor_limit)
    return reject_capacity("2D sampled texture", texture_2d_capacity,
                           texture_2d_capacity ? texture_2d_capacity - 1 : 0);
  if (cubemap_capacity == 0 || cubemap_capacity > sampled_descriptor_limit)
    return reject_capacity("Cubemap sampled texture", cubemap_capacity, cubemap_capacity ? cubemap_capacity - 1 : 0);
  const uint64_t combined_capacity = texture_2d_capacity + cubemap_capacity;
  if (combined_capacity > sampled_descriptor_limit)
    return reject_capacity("Combined 2D and cubemap sampled texture", combined_capacity, combined_capacity - 1);

  const auto effective_api_version = std::min(volkGetInstanceVersion(), properties.apiVersion);
  if (effective_api_version < VK_API_VERSION_1_3 &&
      !CheckExtensionSupport(VK_KHR_FORMAT_FEATURE_FLAGS_2_EXTENSION_NAME)) {
    EVOENGINE_WARNING("Current device cannot report depth-comparison format support.")
    return false;
  }
  VkFormatProperties3 shadow_format_properties{};
  shadow_format_properties.sType = VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_3;
  VkFormatProperties2 shadow_format_properties_2{};
  shadow_format_properties_2.sType = VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_2;
  shadow_format_properties_2.pNext = &shadow_format_properties;
  vkGetPhysicalDeviceFormatProperties2(vk_physical_device, Constants::shadow_map, &shadow_format_properties_2);
  constexpr VkFormatFeatureFlags2 required_shadow_features =
      VK_FORMAT_FEATURE_2_DEPTH_STENCIL_ATTACHMENT_BIT | VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_BIT |
      VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_FILTER_LINEAR_BIT | VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_DEPTH_COMPARISON_BIT;
  if ((shadow_format_properties.optimalTilingFeatures & required_shadow_features) != required_shadow_features) {
    EVOENGINE_WARNING("Current device does not support linear depth-comparison sampling for the shadow-map format.")
    return false;
  }
  const auto directional_shadow_resolution =
      ApplicationContext::Get().GetApplicationInfo().graphics_settings.directional_light_shadow_map_resolution;
  VkImageFormatProperties shadow_image_properties{};
  const auto shadow_image_result = vkGetPhysicalDeviceImageFormatProperties(
      vk_physical_device, Constants::shadow_map, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
      VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, 0, &shadow_image_properties);
  if (shadow_image_result != VK_SUCCESS || shadow_image_properties.maxExtent.width < directional_shadow_resolution ||
      shadow_image_properties.maxExtent.height < directional_shadow_resolution ||
      shadow_image_properties.maxArrayLayers < 4 || !(shadow_image_properties.sampleCounts & VK_SAMPLE_COUNT_1_BIT)) {
    EVOENGINE_WARNING("Current device cannot allocate the configured directional shadow map.")
    return false;
  }
  if (const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>()) {
    if (!queue_family_indices.present_family.has_value())
      return false;
    if (swap_chain_support_details.formats.empty() || swap_chain_support_details.present_modes.empty())
      return false;
  }
  return true;
}

void Platform::CreateInstance() {
  const auto& application_info = ApplicationContext::Get().GetApplicationInfo();
  const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>();
  if (window_layer) {
#pragma region Windows
    if (!glfwInit()) {
      throw std::runtime_error("Cannot initialize the native window system.");
    }
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
#ifdef EVOENGINE_WINDOWS
    window_layer->custom_title_bar_ = application_info.use_custom_title_bar;
#else
    window_layer->custom_title_bar_ = false;
#endif
    int size;
    const auto monitors = glfwGetMonitors(&size);
    for (auto i = 0; i < size; i++) {
      window_layer->monitors_.push_back(monitors[i]);
    }
    window_layer->primary_monitor_ = glfwGetPrimaryMonitor();
    glfwSetMonitorCallback(window_layer->SetMonitorCallback);

    window_layer->window_size_ = application_info.default_window_size;
    window_layer->window_resizable_ = application_info.window_resizable;
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    glfwWindowHint(GLFW_RESIZABLE, application_info.window_resizable ? GLFW_TRUE : GLFW_FALSE);
#ifdef EVOENGINE_WINDOWS
    if (application_info.use_custom_title_bar) {
      glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
    }
#endif
    window_layer->window_ = glfwCreateWindow(window_layer->window_size_.x, window_layer->window_size_.y,
                                             application_info.application_name.c_str(), nullptr, nullptr);
    if (!window_layer->window_) {
      throw std::runtime_error("Cannot create the application window.");
    }
    glfwWindowHint(GLFW_VISIBLE, GLFW_TRUE);
    glfwWindowHint(GLFW_RESIZABLE, GLFW_TRUE);
#ifdef EVOENGINE_WINDOWS
    if (application_info.use_custom_title_bar) {
      glfwWindowHint(GLFW_DECORATED, GLFW_TRUE);
    }
#endif

    if (application_info.full_screen)
      glfwMaximizeWindow(window_layer->window_);
    window_layer->InstallCustomTitleBar();
    if (application_info.window_mode) {
      window_layer->InitializeDisplayPolicy(*application_info.window_mode, application_info.default_window_size,
                                            application_info.window_resizable,
                                            application_info.allow_resolution_change);
    }

    glfwSetFramebufferSizeCallback(window_layer->window_, window_layer->FramebufferSizeCallback);
    glfwSetWindowFocusCallback(window_layer->window_, window_layer->WindowFocusCallback);
    glfwSetKeyCallback(window_layer->window_, Input::KeyCallBack);
    glfwSetMouseButtonCallback(window_layer->window_, Input::MouseButtonCallBack);
  }

  required_layers_ = {"VK_LAYER_KHRONOS_validation"};
  std::vector<const char*> c_required_layers;
  c_required_layers.reserve(required_layers_.size());
  for (const auto& i : required_layers_)
    c_required_layers.emplace_back(i.c_str());

  VkApplicationInfo vk_application_info{};
  vk_application_info.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
  vk_application_info.pApplicationName = ApplicationContext::Get().GetApplicationInfo().application_name.c_str();
  vk_application_info.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
  vk_application_info.pEngineName = "evo_engine";
  vk_application_info.engineVersion = VK_MAKE_VERSION(1, 0, 0);
  vk_application_info.apiVersion = volkGetInstanceVersion();

#pragma region Instance
  VkInstanceCreateInfo instance_create_info{};
  instance_create_info.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
  instance_create_info.pApplicationInfo = &vk_application_info;
  instance_create_info.enabledLayerCount = 0;
  instance_create_info.pNext = nullptr;
#pragma region Extensions
  uint32_t extension_count = 0;
  CheckVk(vkEnumerateInstanceExtensionProperties(nullptr, &extension_count, nullptr));
  std::vector<VkExtensionProperties> supported_extension_list(extension_count);
  CheckVk(vkEnumerateInstanceExtensionProperties(nullptr, &extension_count, supported_extension_list.data()));
  for (const auto& i : supported_extension_list) {
    vk_supported_instance_extensions_.insert({i.extensionName, i});
  }

  std::vector<const char*> required_extensions;
#ifdef EVOENGINE_WINDOWS
  const bool surface_capabilities2_supported =
      application_info.window_mode.has_value() &&
      (vk_supported_instance_extensions_.count(VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME) != 0);
  if (surface_capabilities2_supported) {
    required_extensions.emplace_back(VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME);
    required_instance_extension_names_.emplace_back(VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME);
  }
#endif
  if (window_layer) {
    uint32_t glfw_extension_count = 0;
    const char** glfw_extensions = glfwGetRequiredInstanceExtensions(&glfw_extension_count);

    for (uint32_t i = 0; i < glfw_extension_count; i++) {
      required_extensions.emplace_back(glfw_extensions[i]);
      required_instance_extension_names_.emplace_back(glfw_extensions[i]);
    }
  }

#ifdef __APPLE__
  required_extensions.emplace_back(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME);
#endif

#ifdef GRAPHICS_VALIDATION
  required_extensions.emplace_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
  required_instance_extension_names_.emplace_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
  required_extensions.emplace_back(VK_EXT_VALIDATION_FEATURES_EXTENSION_NAME);
  required_instance_extension_names_.emplace_back(VK_EXT_VALIDATION_FEATURES_EXTENSION_NAME);
#endif
  instance_create_info.enabledExtensionCount = static_cast<uint32_t>(required_extensions.size());
  instance_create_info.ppEnabledExtensionNames = required_extensions.data();

#pragma endregion
#pragma region Layer
  uint32_t layer_count;
  CheckVk(vkEnumerateInstanceLayerProperties(&layer_count, nullptr));
  vk_supported_layers_.resize(layer_count);
  CheckVk(vkEnumerateInstanceLayerProperties(&layer_count, vk_supported_layers_.data()));
#ifdef GRAPHICS_VALIDATION
  if (!CheckLayerSupport("VK_LAYER_KHRONOS_validation")) {
    throw std::runtime_error("Validation layers requested, but not available!");
  }

  instance_create_info.enabledLayerCount = static_cast<uint32_t>(required_layers_.size());
  instance_create_info.ppEnabledLayerNames = c_required_layers.data();
#  ifdef __APPLE__
  instance_create_info.flags |= VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;
#  endif
  VkDebugUtilsMessengerCreateInfoEXT debug_create_info{};
  PopulateDebugMessengerCreateInfo(debug_create_info);
  const VkValidationFeatureEnableEXT enabled_validation_feature =
      VK_VALIDATION_FEATURE_ENABLE_SYNCHRONIZATION_VALIDATION_EXT;
  VkValidationFeaturesEXT validation_features{VK_STRUCTURE_TYPE_VALIDATION_FEATURES_EXT};
  validation_features.pNext = &debug_create_info;
  validation_features.enabledValidationFeatureCount = 1u;
  validation_features.pEnabledValidationFeatures = &enabled_validation_feature;
  instance_create_info.pNext = &validation_features;
#endif

#pragma endregion
  if (vkCreateInstance(&instance_create_info, nullptr, &vk_instance_) != VK_SUCCESS) {
    throw std::runtime_error("Failed to create instance!");
  }

  // Let volk connect with vulkan
  volkLoadInstance(vk_instance_);
#pragma endregion
}

void Platform::CreateSurface() {
  const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>();
#pragma region Surface
  if (window_layer) {
    if (glfwCreateWindowSurface(vk_instance_, window_layer->window_, nullptr, &vk_surface_) != VK_SUCCESS) {
      throw std::runtime_error("failed to create window surface!");
    }
  }
#pragma endregion
}

void Platform::CreateDebugMessenger() {
#pragma region Debug Messenger
#ifdef GRAPHICS_VALIDATION
  VkDebugUtilsMessengerCreateInfoEXT debug_utils_messenger_create_info{};
  PopulateDebugMessengerCreateInfo(debug_utils_messenger_create_info);
  if (CreateDebugUtilsMessengerExt(vk_instance_, &debug_utils_messenger_create_info, nullptr, &vk_debug_messenger_) !=
      VK_SUCCESS) {
    throw std::runtime_error("Failed to set up debug messenger!");
  }
  EVOENGINE_WARNING("EVOENGINE_VULKAN_VALIDATION enabled")
  EVOENGINE_WARNING("EVOENGINE_VULKAN_SYNCHRONIZATION_VALIDATION enabled")
#endif

#pragma endregion
}
int RateDeviceSuitability(const VkPhysicalDevice physical_device) {
  int score = 0;

  VkPhysicalDeviceProperties device_properties;
  VkPhysicalDeviceFeatures device_features;
  vkGetPhysicalDeviceProperties(physical_device, &device_properties);
  vkGetPhysicalDeviceFeatures(physical_device, &device_features);
  // Discrete GPUs have a significant performance advantage
  if (device_properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
    score += 1000;
  }

  // Maximum possible size of textures affects graphics quality
  score += device_properties.limits.maxImageDimension2D;

  if (!device_features.samplerAnisotropy)
    return 0;

  return score;
}
void Platform::SelectPhysicalDevice() {
  if (const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>()) {
    required_device_extension_names_.emplace_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
  }
  required_device_extension_names_.emplace_back(VK_KHR_SHADER_DRAW_PARAMETERS_EXTENSION_NAME);
#ifdef ENABLE_NVIDIA_NSIGHT_AFTERMATH
  required_device_extension_names_.emplace_back(VK_NV_DEVICE_DIAGNOSTIC_CHECKPOINTS_EXTENSION_NAME);
  required_device_extension_names_.emplace_back(VK_NV_DEVICE_DIAGNOSTICS_CONFIG_EXTENSION_NAME);
#endif
  required_device_extension_names_.emplace_back(VK_KHR_SYNCHRONIZATION_2_EXTENSION_NAME);
  required_device_extension_names_.emplace_back(VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME);
#ifdef __APPLE__
  required_device_extension_names_.emplace_back("VK_KHR_portability_subset");
#endif
  required_device_extension_names_.emplace_back(VK_EXT_SHADER_ATOMIC_FLOAT_EXTENSION_NAME);

  required_device_extension_names_.emplace_back(VK_EXT_EXTENDED_DYNAMIC_STATE_EXTENSION_NAME);
  required_device_extension_names_.emplace_back(VK_EXT_EXTENDED_DYNAMIC_STATE_2_EXTENSION_NAME);
  required_device_extension_names_.emplace_back(VK_EXT_EXTENDED_DYNAMIC_STATE_3_EXTENSION_NAME);
#pragma region Physical Device
  uint32_t device_count = 0;
  vkEnumeratePhysicalDevices(vk_instance_, &device_count, nullptr);
  if (device_count == 0) {
    throw std::runtime_error("Failed to find GPUs with Vulkan support!");
  }
  std::vector<VkPhysicalDevice> vk_physical_devices(device_count);
  CheckVk(vkEnumeratePhysicalDevices(vk_instance_, &device_count, vk_physical_devices.data()));

  for (const auto& vk_physical_device : vk_physical_devices) {
    physical_devices_.emplace_back(std::make_shared<PhysicalDevice>());
    const auto& physical_device = physical_devices_.back();
    physical_device->vk_physical_device = vk_physical_device;
    physical_device->QueryInformation();
  }

  std::map<uint32_t, std::shared_ptr<PhysicalDevice>> candidates;
  for (const auto& i : physical_devices_) {
    if (i->Suitable(required_device_extension_names_)) {
      candidates.insert({i->score, i});
    }
  }
  // Check if the best candidate is suitable at all
  if (!candidates.empty() && candidates.rbegin()->first > 0) {
    selected_physical_device = candidates.rbegin()->second;
  } else {
    throw std::runtime_error("Failed to find a suitable GPU!");
  }
#pragma endregion
  capabilities_.support_async_compute = selected_physical_device->queue_family_indices.HasDedicatedComputeFamily();
#ifdef EVOENGINE_WINDOWS
  full_screen_exclusive_supported_ =
      ApplicationContext::Get().GetApplicationInfo().window_mode.has_value() &&
      (vk_supported_instance_extensions_.count(VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME) != 0) &&
      selected_physical_device->CheckExtensionSupport(VK_EXT_FULL_SCREEN_EXCLUSIVE_EXTENSION_NAME);
  if (full_screen_exclusive_supported_) {
    required_device_extension_names_.emplace_back(VK_EXT_FULL_SCREEN_EXCLUSIVE_EXTENSION_NAME);
  }
#endif

  if (capabilities_.support_mesh_shader &&
      selected_physical_device->CheckExtensionSupport(VK_EXT_MESH_SHADER_EXTENSION_NAME) &&
      selected_physical_device->CheckExtensionSupport(VK_KHR_FRAGMENT_SHADING_RATE_EXTENSION_NAME)) {
    required_device_extension_names_.emplace_back(VK_EXT_MESH_SHADER_EXTENSION_NAME);
    required_device_extension_names_.emplace_back(VK_KHR_FRAGMENT_SHADING_RATE_EXTENSION_NAME);
    capabilities_.support_mesh_shader = true;
    EVOENGINE_WARNING("Target device supports mesh shader!")
  } else {
    capabilities_.support_mesh_shader = false;
    EVOENGINE_WARNING("Target device doesn't support mesh shader!")
  }

  const auto require_device_extension = [&](const char* extension_name) {
    if (std::find(required_device_extension_names_.begin(), required_device_extension_names_.end(), extension_name) ==
        required_device_extension_names_.end()) {
      required_device_extension_names_.emplace_back(extension_name);
    }
  };
  const auto effective_api_version =
      std::min(volkGetInstanceVersion(), selected_physical_device->properties.apiVersion);
  if (effective_api_version < VK_API_VERSION_1_3) {
    require_device_extension(VK_KHR_FORMAT_FEATURE_FLAGS_2_EXTENSION_NAME);
  }
  if (effective_api_version >= VK_API_VERSION_1_3) {
    capabilities_.support_pipeline_creation_feedback = true;
  } else if (selected_physical_device->CheckExtensionSupport(VK_EXT_PIPELINE_CREATION_FEEDBACK_EXTENSION_NAME)) {
    require_device_extension(VK_EXT_PIPELINE_CREATION_FEEDBACK_EXTENSION_NAME);
    capabilities_.support_pipeline_creation_feedback = true;
  } else {
    capabilities_.support_pipeline_creation_feedback = false;
  }
  const bool ray_acceleration_structure_supported =
      capabilities_.support_acceleration_structure &&
      selected_physical_device->CheckExtensionSupport(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME) &&
      selected_physical_device->CheckExtensionSupport(VK_KHR_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME) &&
      selected_physical_device->CheckExtensionSupport(VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME) &&
      selected_physical_device->CheckExtensionSupport(VK_EXT_DESCRIPTOR_INDEXING_EXTENSION_NAME) &&
      selected_physical_device->CheckExtensionSupport(VK_KHR_SPIRV_1_4_EXTENSION_NAME) &&
      selected_physical_device->CheckExtensionSupport(VK_KHR_SHADER_FLOAT_CONTROLS_EXTENSION_NAME) &&
      selected_physical_device->acceleration_structure_features.accelerationStructure == VK_TRUE;
  const auto require_ray_acceleration_structure_extensions = [&]() {
    require_device_extension(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
    require_device_extension(VK_KHR_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME);
    require_device_extension(VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
    require_device_extension(VK_EXT_DESCRIPTOR_INDEXING_EXTENSION_NAME);
    require_device_extension(VK_KHR_SPIRV_1_4_EXTENSION_NAME);
    require_device_extension(VK_KHR_SHADER_FLOAT_CONTROLS_EXTENSION_NAME);
  };
  if (capabilities_.support_ray_tracing && ray_acceleration_structure_supported &&
      selected_physical_device->CheckExtensionSupport(VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME) &&
      selected_physical_device->ray_tracing_pipeline_features.rayTracingPipeline == VK_TRUE) {
    require_ray_acceleration_structure_extensions();
    require_device_extension(VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME);
    capabilities_.support_ray_tracing = true;
    EVOENGINE_WARNING("Target device supports ray tracing!")
  } else {
    capabilities_.support_ray_tracing = false;
    EVOENGINE_WARNING("Target device doesn't support ray tracing!")
  }
  if (capabilities_.support_ray_query && ray_acceleration_structure_supported &&
      selected_physical_device->CheckExtensionSupport(VK_KHR_RAY_QUERY_EXTENSION_NAME) &&
      selected_physical_device->ray_query_features.rayQuery == VK_TRUE) {
    require_ray_acceleration_structure_extensions();
    require_device_extension(VK_KHR_RAY_QUERY_EXTENSION_NAME);
    capabilities_.support_ray_query = true;
    EVOENGINE_WARNING("Target device supports ray query!")
  } else {
    capabilities_.support_ray_query = false;
    EVOENGINE_WARNING("Target device doesn't support ray query!")
  }
  capabilities_.support_acceleration_structure =
      ray_acceleration_structure_supported && (capabilities_.support_ray_tracing || capabilities_.support_ray_query);
#ifdef VK_NV_ray_tracing_linear_swept_spheres
  if (capabilities_.support_ray_tracing &&
      selected_physical_device->CheckExtensionSupport(VK_NV_RAY_TRACING_LINEAR_SWEPT_SPHERES_EXTENSION_NAME) &&
      selected_physical_device->ray_tracing_linear_swept_spheres_features_nv.linearSweptSpheres == VK_TRUE) {
    require_device_extension(VK_NV_RAY_TRACING_LINEAR_SWEPT_SPHERES_EXTENSION_NAME);
    capabilities_.support_ray_tracing_linear_swept_spheres = true;
    EVOENGINE_WARNING("Target device supports ray tracing linear swept spheres!")
  } else {
    capabilities_.support_ray_tracing_linear_swept_spheres = false;
    EVOENGINE_WARNING("Target device doesn't support ray tracing linear swept spheres; ray cameras ignore strands.")
  }
#else
  capabilities_.support_ray_tracing_linear_swept_spheres = false;
  EVOENGINE_WARNING("Linear swept sphere Vulkan headers are unavailable; ray cameras ignore strands.")
#endif
#ifdef VK_EXT_ray_tracing_invocation_reorder
  if (capabilities_.support_ray_tracing &&
      selected_physical_device->CheckExtensionSupport(VK_EXT_RAY_TRACING_INVOCATION_REORDER_EXTENSION_NAME) &&
      selected_physical_device->ray_tracing_invocation_reorder_features_ext.rayTracingInvocationReorder == VK_TRUE) {
    require_device_extension(VK_EXT_RAY_TRACING_INVOCATION_REORDER_EXTENSION_NAME);
    capabilities_.support_shader_execution_reordering = true;
    EVOENGINE_WARNING("Target device supports EXT shader execution reordering!")
  } else {
    capabilities_.support_shader_execution_reordering = false;
#  ifdef VK_NV_ray_tracing_invocation_reorder
    if (capabilities_.support_ray_tracing &&
        selected_physical_device->CheckExtensionSupport(VK_NV_RAY_TRACING_INVOCATION_REORDER_EXTENSION_NAME) &&
        selected_physical_device->ray_tracing_invocation_reorder_features_nv.rayTracingInvocationReorder == VK_TRUE) {
      EVOENGINE_WARNING(
          "Target device supports legacy NV shader execution reordering, but Slang SER requires the EXT "
          "path; SER settings use fallback.");
    } else
#  endif
    {
      EVOENGINE_WARNING("Target device doesn't support EXT shader execution reordering; SER settings use fallback.")
    }
  }
#else
  capabilities_.support_shader_execution_reordering = false;
  EVOENGINE_WARNING("EXT shader execution reordering headers are unavailable; SER settings use fallback.")
#endif
#if ENABLE_NV_RAY_TRACING_VALIDATION
  if (selected_physical_device->CheckExtensionSupport(VK_NV_RAY_TRACING_VALIDATION_EXTENSION_NAME)) {
    required_device_extension_names_.emplace_back(VK_NV_RAY_TRACING_VALIDATION_EXTENSION_NAME);
    capabilities_.support_ray_tracing_validation = true;
  } else {
    capabilities_.support_ray_tracing_validation = false;
  }
#else
  capabilities_.support_ray_tracing_validation = false;
#endif
}

bool Platform::PhysicalDevice::QueueFamilyIndices::IsComplete() const {
  return graphics_and_compute_family.has_value() && compute_family.has_value() && present_family.has_value();
}

bool Platform::PhysicalDevice::QueueFamilyIndices::HasDedicatedComputeFamily() const {
  return graphics_and_compute_family.has_value() && compute_family.has_value() &&
         graphics_and_compute_family.value() != compute_family.value();
}

void Platform::PhysicalDevice::QueryInformation() {
  uint32_t extension_count = 0;
  supported_vk_extensions.clear();
  CheckVk(vkEnumerateDeviceExtensionProperties(vk_physical_device, nullptr, &extension_count, nullptr));
  std::vector<VkExtensionProperties> supported_extension_list(extension_count);
  CheckVk(vkEnumerateDeviceExtensionProperties(vk_physical_device, nullptr, &extension_count,
                                               supported_extension_list.data()));
  for (const auto& i : supported_extension_list) {
    supported_vk_extensions.insert({i.extensionName, i});
  }

  vkGetPhysicalDeviceProperties(vk_physical_device, &properties);
  vkGetPhysicalDeviceFeatures(vk_physical_device, &features);
  VkPhysicalDeviceFeatures2 device_features{};
  device_features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
  void* feature_chain_tail = nullptr;
#if ENABLE_NV_RAY_TRACING_VALIDATION
  feature_chain_tail = &ray_tracing_validation_features_nv;
#endif
#ifdef VK_EXT_ray_tracing_invocation_reorder
  if (CheckExtensionSupport(VK_EXT_RAY_TRACING_INVOCATION_REORDER_EXTENSION_NAME)) {
    ray_tracing_invocation_reorder_features_ext.pNext = feature_chain_tail;
    feature_chain_tail = &ray_tracing_invocation_reorder_features_ext;
  }
#endif
#ifdef VK_NV_ray_tracing_invocation_reorder
  if (CheckExtensionSupport(VK_NV_RAY_TRACING_INVOCATION_REORDER_EXTENSION_NAME)) {
    ray_tracing_invocation_reorder_features_nv.pNext = feature_chain_tail;
    feature_chain_tail = &ray_tracing_invocation_reorder_features_nv;
  }
#endif
  if (CheckExtensionSupport(VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME)) {
    ray_tracing_pipeline_features.pNext = feature_chain_tail;
    feature_chain_tail = &ray_tracing_pipeline_features;
  }
  if (CheckExtensionSupport(VK_KHR_RAY_QUERY_EXTENSION_NAME)) {
    ray_query_features.pNext = feature_chain_tail;
    feature_chain_tail = &ray_query_features;
  }
#ifdef VK_NV_ray_tracing_linear_swept_spheres
  if (CheckExtensionSupport(VK_NV_RAY_TRACING_LINEAR_SWEPT_SPHERES_EXTENSION_NAME)) {
    ray_tracing_linear_swept_spheres_features_nv.pNext = feature_chain_tail;
    feature_chain_tail = &ray_tracing_linear_swept_spheres_features_nv;
  }
#endif
  if (CheckExtensionSupport(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME)) {
    acceleration_structure_features.pNext = feature_chain_tail;
    feature_chain_tail = &acceleration_structure_features;
  }
  vulkan12_features.pNext = feature_chain_tail;
  feature_chain_tail = &vulkan12_features;
  device_features.pNext = feature_chain_tail;

  vkGetPhysicalDeviceFeatures2(vk_physical_device, &device_features);

  properties2.pNext = &vulkan11_properties;
  vulkan11_properties.pNext = &vulkan12_properties;
  vulkan12_properties.pNext = &mesh_shader_properties_ext;
  mesh_shader_properties_ext.pNext = &subgroup_size_control_properties;
  void* ray_properties_tail = nullptr;
#ifdef VK_EXT_ray_tracing_invocation_reorder
  if (CheckExtensionSupport(VK_EXT_RAY_TRACING_INVOCATION_REORDER_EXTENSION_NAME)) {
    ray_tracing_invocation_reorder_properties_ext.pNext = ray_properties_tail;
    ray_properties_tail = &ray_tracing_invocation_reorder_properties_ext;
  }
#endif
#ifdef VK_NV_ray_tracing_invocation_reorder
  if (CheckExtensionSupport(VK_NV_RAY_TRACING_INVOCATION_REORDER_EXTENSION_NAME)) {
    ray_tracing_invocation_reorder_properties_nv.pNext = ray_properties_tail;
    ray_properties_tail = &ray_tracing_invocation_reorder_properties_nv;
  }
#endif
  if (CheckExtensionSupport(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME)) {
    acceleration_structure_properties_khr.pNext = ray_properties_tail;
    ray_properties_tail = &acceleration_structure_properties_khr;
  }
  if (CheckExtensionSupport(VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME)) {
    ray_tracing_properties_ext.pNext = ray_properties_tail;
    ray_properties_tail = &ray_tracing_properties_ext;
  }
  subgroup_size_control_properties.pNext = ray_properties_tail;

  vkGetPhysicalDeviceProperties2(vk_physical_device, &properties2);
  vkGetPhysicalDeviceMemoryProperties(vk_physical_device, &vk_physical_device_memory_properties);

  const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>();

  uint32_t queue_family_count = 0;
  vkGetPhysicalDeviceQueueFamilyProperties(vk_physical_device, &queue_family_count, nullptr);

  std::vector<VkQueueFamilyProperties> queue_families(queue_family_count);
  vkGetPhysicalDeviceQueueFamilyProperties(vk_physical_device, &queue_family_count, queue_families.data());
  std::vector<QueueFamilySupport> queue_family_supports;
  queue_family_supports.reserve(queue_families.size());
  const auto& graphics = GetInstance();
  uint32_t i = 0;
  for (const auto& queue_family : queue_families) {
    VkBool32 present_support = false;
    if (window_layer) {
      vkGetPhysicalDeviceSurfaceSupportKHR(vk_physical_device, i, graphics.vk_surface_, &present_support);
    }
    queue_family_supports.push_back({queue_family.queueFlags, present_support == VK_TRUE, queue_family.queueCount});
    i++;
  }
  const auto selected_queue_families = SelectQueueFamilies(queue_family_supports);
  queue_family_indices.graphics_and_compute_family = selected_queue_families.graphics_and_compute_family;
  queue_family_indices.compute_family = selected_queue_families.compute_family;
  queue_family_indices.present_family = selected_queue_families.present_family;

  if (window_layer)
    QuerySwapChainSupport();

  score = 0;
  // Discrete GPUs have a significant performance advantage
  if (properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
    score += 1000;
  }
  // Maximum possible size of textures affects graphics quality
  score += properties.limits.maxImageDimension2D;
  if (!features.samplerAnisotropy)
    score = 0;
}

void Platform::PhysicalDevice::QuerySwapChainSupport() {
  const auto& graphics = GetInstance();
  swap_chain_support_details.full_screen_exclusive = false;
#ifdef EVOENGINE_WINDOWS
  const auto window = ApplicationContext::Get().GetLayer<WindowLayer>();
  if (graphics.full_screen_exclusive_supported_ && graphics.frame_count > 0 && window &&
      window->GetRequestedDisplayMode() == WindowDisplayMode::ExclusiveFullscreen) {
    VkSurfaceFullScreenExclusiveWin32InfoEXT monitor{VK_STRUCTURE_TYPE_SURFACE_FULL_SCREEN_EXCLUSIVE_WIN32_INFO_EXT};
    monitor.hmonitor = MonitorFromWindow(glfwGetWin32Window(window->GetGlfwWindow()), MONITOR_DEFAULTTOPRIMARY);
    VkSurfaceFullScreenExclusiveInfoEXT exclusive{VK_STRUCTURE_TYPE_SURFACE_FULL_SCREEN_EXCLUSIVE_INFO_EXT};
    exclusive.fullScreenExclusive = VK_FULL_SCREEN_EXCLUSIVE_APPLICATION_CONTROLLED_EXT;
    exclusive.pNext = &monitor;
    VkPhysicalDeviceSurfaceInfo2KHR surface{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SURFACE_INFO_2_KHR};
    surface.surface = graphics.vk_surface_;
    surface.pNext = &exclusive;
    VkSurfaceCapabilitiesFullScreenExclusiveEXT support{
        VK_STRUCTURE_TYPE_SURFACE_CAPABILITIES_FULL_SCREEN_EXCLUSIVE_EXT};
    VkSurfaceCapabilities2KHR capabilities{VK_STRUCTURE_TYPE_SURFACE_CAPABILITIES_2_KHR};
    capabilities.pNext = &support;
    if (vkGetPhysicalDeviceSurfaceCapabilities2KHR(vk_physical_device, &surface, &capabilities) == VK_SUCCESS) {
      swap_chain_support_details.capabilities = capabilities.surfaceCapabilities;
      swap_chain_support_details.full_screen_exclusive = support.fullScreenExclusiveSupported == VK_TRUE;
    }
    uint32_t count = 0;
    if (swap_chain_support_details.full_screen_exclusive &&
        vkGetPhysicalDeviceSurfacePresentModes2EXT(vk_physical_device, &surface, &count, nullptr) == VK_SUCCESS &&
        count) {
      swap_chain_support_details.present_modes.resize(count);
      swap_chain_support_details.full_screen_exclusive =
          vkGetPhysicalDeviceSurfacePresentModes2EXT(vk_physical_device, &surface, &count,
                                                     swap_chain_support_details.present_modes.data()) == VK_SUCCESS;
      swap_chain_support_details.present_modes.resize(count);
    } else {
      swap_chain_support_details.full_screen_exclusive = false;
    }
  }
#endif
  if (!swap_chain_support_details.full_screen_exclusive) {
    CheckVk(vkGetPhysicalDeviceSurfaceCapabilitiesKHR(vk_physical_device, graphics.vk_surface_,
                                                      &swap_chain_support_details.capabilities));
  }

  uint32_t format_count;
  vkGetPhysicalDeviceSurfaceFormatsKHR(vk_physical_device, graphics.vk_surface_, &format_count, nullptr);

  if (format_count != 0) {
    swap_chain_support_details.formats.resize(format_count);
    vkGetPhysicalDeviceSurfaceFormatsKHR(vk_physical_device, graphics.vk_surface_, &format_count,
                                         swap_chain_support_details.formats.data());
  }

  if (swap_chain_support_details.full_screen_exclusive)
    return;
  uint32_t present_mode_count;
  vkGetPhysicalDeviceSurfacePresentModesKHR(vk_physical_device, graphics.vk_surface_, &present_mode_count, nullptr);

  if (present_mode_count != 0) {
    swap_chain_support_details.present_modes.resize(present_mode_count);
    vkGetPhysicalDeviceSurfacePresentModesKHR(vk_physical_device, graphics.vk_surface_, &present_mode_count,
                                              swap_chain_support_details.present_modes.data());
  }
}

void Platform::CreateLogicalDevice() {
  std::vector<const char*> c_required_device_extensions;
  c_required_device_extensions.reserve(required_device_extension_names_.size());
  for (const auto& i : required_device_extension_names_)
    c_required_device_extensions.emplace_back(i.c_str());
  std::vector<const char*> c_required_layers;
  c_required_layers.reserve(required_layers_.size());
  for (const auto& i : required_layers_)
    c_required_layers.emplace_back(i.c_str());

#pragma region Logical Device

  VkPhysicalDeviceShaderAtomicFloatFeaturesEXT vk_physical_device_shader_atomic_float_features{};
  vk_physical_device_shader_atomic_float_features.sType =
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_ATOMIC_FLOAT_FEATURES_EXT;
  vk_physical_device_shader_atomic_float_features.pNext = nullptr;
  vk_physical_device_shader_atomic_float_features.shaderBufferFloat32Atomics = VK_TRUE;
  vk_physical_device_shader_atomic_float_features.shaderBufferFloat32AtomicAdd = VK_TRUE;
  vk_physical_device_shader_atomic_float_features.shaderSharedFloat32Atomics = VK_TRUE;
  vk_physical_device_shader_atomic_float_features.shaderSharedFloat32AtomicAdd = VK_TRUE;
  vk_physical_device_shader_atomic_float_features.shaderImageFloat32Atomics = VK_TRUE;
  vk_physical_device_shader_atomic_float_features.shaderImageFloat32AtomicAdd = VK_TRUE;
#ifdef ENABLE_NVIDIA_NSIGHT_AFTERMATH
  VkDeviceDiagnosticsConfigCreateInfoNV vk_device_diagnostics_config_create_info_nv{};
  vk_device_diagnostics_config_create_info_nv.pNext = &vk_physical_device_shader_atomic_float_features;
  vk_device_diagnostics_config_create_info_nv.sType = VK_STRUCTURE_TYPE_DEVICE_DIAGNOSTICS_CONFIG_CREATE_INFO_NV;
  vk_device_diagnostics_config_create_info_nv.flags = VK_DEVICE_DIAGNOSTICS_CONFIG_ENABLE_RESOURCE_TRACKING_BIT_NV |
                                                      VK_DEVICE_DIAGNOSTICS_CONFIG_ENABLE_AUTOMATIC_CHECKPOINTS_BIT_NV |
                                                      VK_DEVICE_DIAGNOSTICS_CONFIG_ENABLE_SHADER_ERROR_REPORTING_BIT_NV;
#endif

  VkPhysicalDeviceRayTracingPipelineFeaturesKHR vk_physical_device_ray_tracing_pipeline_features_khr{};
  vk_physical_device_ray_tracing_pipeline_features_khr.sType =
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_PIPELINE_FEATURES_KHR;
  void* ray_feature_chain_tail = &vk_physical_device_shader_atomic_float_features;
#ifdef ENABLE_NVIDIA_NSIGHT_AFTERMATH
  ray_feature_chain_tail = &vk_device_diagnostics_config_create_info_nv;
#endif

  vk_physical_device_ray_tracing_pipeline_features_khr.rayTracingPipeline = VK_TRUE;
  if (capabilities_.support_ray_tracing) {
    vk_physical_device_ray_tracing_pipeline_features_khr.pNext = ray_feature_chain_tail;
    ray_feature_chain_tail = &vk_physical_device_ray_tracing_pipeline_features_khr;
  }

#ifdef VK_EXT_ray_tracing_invocation_reorder
  VkPhysicalDeviceRayTracingInvocationReorderFeaturesEXT
      vk_physical_device_ray_tracing_invocation_reorder_features_ext{};
  vk_physical_device_ray_tracing_invocation_reorder_features_ext.sType =
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_INVOCATION_REORDER_FEATURES_EXT;
  vk_physical_device_ray_tracing_invocation_reorder_features_ext.rayTracingInvocationReorder = VK_TRUE;
  if (capabilities_.support_shader_execution_reordering) {
    vk_physical_device_ray_tracing_invocation_reorder_features_ext.pNext = ray_feature_chain_tail;
    ray_feature_chain_tail = &vk_physical_device_ray_tracing_invocation_reorder_features_ext;
  }
#endif

  VkPhysicalDeviceRayQueryFeaturesKHR vk_physical_device_ray_query_features_khr{};
  vk_physical_device_ray_query_features_khr.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR;
  vk_physical_device_ray_query_features_khr.rayQuery = VK_TRUE;
  if (capabilities_.support_ray_query) {
    vk_physical_device_ray_query_features_khr.pNext = ray_feature_chain_tail;
    ray_feature_chain_tail = &vk_physical_device_ray_query_features_khr;
  }

#ifdef VK_NV_ray_tracing_linear_swept_spheres
  VkPhysicalDeviceRayTracingLinearSweptSpheresFeaturesNV
      vk_physical_device_ray_tracing_linear_swept_spheres_features_nv{
          VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_LINEAR_SWEPT_SPHERES_FEATURES_NV};
  vk_physical_device_ray_tracing_linear_swept_spheres_features_nv.linearSweptSpheres = VK_TRUE;
  if (capabilities_.support_ray_tracing_linear_swept_spheres) {
    vk_physical_device_ray_tracing_linear_swept_spheres_features_nv.pNext = ray_feature_chain_tail;
    ray_feature_chain_tail = &vk_physical_device_ray_tracing_linear_swept_spheres_features_nv;
  }
#endif

  VkPhysicalDeviceAccelerationStructureFeaturesKHR vk_physical_device_acceleration_structure_features_khr{};
  vk_physical_device_acceleration_structure_features_khr.sType =
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR;
  vk_physical_device_acceleration_structure_features_khr.pNext = ray_feature_chain_tail;
  vk_physical_device_acceleration_structure_features_khr.accelerationStructure = VK_TRUE;
  vk_physical_device_acceleration_structure_features_khr.accelerationStructureCaptureReplay = VK_FALSE;
  vk_physical_device_acceleration_structure_features_khr.accelerationStructureIndirectBuild = VK_FALSE;
  vk_physical_device_acceleration_structure_features_khr.accelerationStructureHostCommands = VK_FALSE;
  vk_physical_device_acceleration_structure_features_khr.descriptorBindingAccelerationStructureUpdateAfterBind =
      VK_FALSE;

  VkPhysicalDeviceVulkan12Features vk_physical_device_vulkan12_features{};
  vk_physical_device_vulkan12_features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
  vk_physical_device_vulkan12_features.shaderFloat16 = VK_TRUE;
  vk_physical_device_vulkan12_features.shaderInt8 = VK_TRUE;
  vk_physical_device_vulkan12_features.storageBuffer8BitAccess = VK_TRUE;
  vk_physical_device_vulkan12_features.uniformAndStorageBuffer8BitAccess = VK_TRUE;
  vk_physical_device_vulkan12_features.storagePushConstant8 = VK_TRUE;
  vk_physical_device_vulkan12_features.descriptorBindingPartiallyBound = VK_TRUE;
  vk_physical_device_vulkan12_features.runtimeDescriptorArray = VK_TRUE;
  vk_physical_device_vulkan12_features.shaderSampledImageArrayNonUniformIndexing = VK_TRUE;
  vk_physical_device_vulkan12_features.bufferDeviceAddress = VK_TRUE;

  VkPhysicalDeviceVulkan11Features vk_physical_device_vulkan11_features{};
  vk_physical_device_vulkan11_features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES;
  vk_physical_device_vulkan11_features.storageBuffer16BitAccess = VK_TRUE;
  vk_physical_device_vulkan11_features.uniformAndStorageBuffer16BitAccess = VK_TRUE;
  vk_physical_device_vulkan11_features.shaderDrawParameters = VK_TRUE;

  if (capabilities_.support_acceleration_structure) {
    vk_physical_device_vulkan11_features.pNext = &vk_physical_device_acceleration_structure_features_khr;
  } else {
    vk_physical_device_vulkan11_features.pNext = nullptr;
  }
  vk_physical_device_vulkan12_features.pNext = &vk_physical_device_vulkan11_features;

#if ENABLE_NV_RAY_TRACING_VALIDATION
  VkPhysicalDeviceRayTracingValidationFeaturesNV vk_physical_device_ray_tracing_validation_features_nv = {
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_VALIDATION_FEATURES_NV};
  vk_physical_device_ray_tracing_validation_features_nv.rayTracingValidation = VK_TRUE;
  vk_physical_device_ray_tracing_validation_features_nv.pNext = &vk_physical_device_vulkan12_features;
#endif

  VkPhysicalDeviceDynamicRenderingFeaturesKHR dynamic_rendering_features{};
  dynamic_rendering_features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DYNAMIC_RENDERING_FEATURES_KHR;
  dynamic_rendering_features.dynamicRendering = VK_TRUE;
#if ENABLE_NV_RAY_TRACING_VALIDATION
  if (capabilities_.support_ray_tracing_validation) {
    dynamic_rendering_features.pNext = &vk_physical_device_ray_tracing_validation_features_nv;
  } else {
    dynamic_rendering_features.pNext = &vk_physical_device_vulkan12_features;
  }
#else
  dynamic_rendering_features.pNext = &vk_physical_device_vulkan12_features;
#endif

  VkPhysicalDeviceFragmentShadingRateFeaturesKHR physical_device_fragment_shading_rate_features{};
  physical_device_fragment_shading_rate_features.sType =
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_SHADING_RATE_FEATURES_KHR;
  physical_device_fragment_shading_rate_features.pNext = &dynamic_rendering_features;
  physical_device_fragment_shading_rate_features.attachmentFragmentShadingRate = VK_FALSE;
  physical_device_fragment_shading_rate_features.pipelineFragmentShadingRate = VK_FALSE;
  physical_device_fragment_shading_rate_features.primitiveFragmentShadingRate = VK_FALSE;

  VkPhysicalDeviceMeshShaderFeaturesEXT mesh_shader_features_ext{};
  mesh_shader_features_ext.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MESH_SHADER_FEATURES_EXT;
  mesh_shader_features_ext.pNext = &physical_device_fragment_shading_rate_features;
  mesh_shader_features_ext.meshShader = VK_TRUE;
  mesh_shader_features_ext.taskShader = VK_TRUE;
  mesh_shader_features_ext.multiviewMeshShader = VK_FALSE;
  mesh_shader_features_ext.primitiveFragmentShadingRateMeshShader = VK_FALSE;
  mesh_shader_features_ext.meshShaderQueries = VK_FALSE;

  VkPhysicalDeviceSynchronization2Features physical_device_synchronization2_features{};
  physical_device_synchronization2_features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SYNCHRONIZATION_2_FEATURES;
  physical_device_synchronization2_features.synchronization2 = VK_TRUE;

  if (capabilities_.support_mesh_shader) {
    physical_device_synchronization2_features.pNext = &mesh_shader_features_ext;
  } else {
    physical_device_synchronization2_features.pNext = &dynamic_rendering_features;
  }

  VkPhysicalDeviceExtendedDynamicState3FeaturesEXT extended_dynamic_state3_features{};
  extended_dynamic_state3_features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTENDED_DYNAMIC_STATE_3_FEATURES_EXT;
  extended_dynamic_state3_features.extendedDynamicState3PolygonMode = VK_TRUE;
  extended_dynamic_state3_features.extendedDynamicState3DepthClampEnable = VK_TRUE;
  extended_dynamic_state3_features.extendedDynamicState3ColorBlendEnable = VK_TRUE;
  extended_dynamic_state3_features.extendedDynamicState3LogicOpEnable = VK_TRUE;
  extended_dynamic_state3_features.extendedDynamicState3ColorBlendEquation = VK_TRUE;
  extended_dynamic_state3_features.extendedDynamicState3ColorWriteMask = VK_TRUE;
  extended_dynamic_state3_features.pNext = &physical_device_synchronization2_features;

  VkPhysicalDeviceExtendedDynamicState2FeaturesEXT extended_dynamic_state2_features{};
  extended_dynamic_state2_features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTENDED_DYNAMIC_STATE_2_FEATURES_EXT;
  extended_dynamic_state2_features.extendedDynamicState2 = VK_TRUE;
  extended_dynamic_state2_features.extendedDynamicState2PatchControlPoints = VK_TRUE;
  extended_dynamic_state2_features.extendedDynamicState2LogicOp = VK_TRUE;
  extended_dynamic_state2_features.pNext = &extended_dynamic_state3_features;

  VkPhysicalDeviceExtendedDynamicStateFeaturesEXT extended_dynamic_state_features{};
  extended_dynamic_state_features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTENDED_DYNAMIC_STATE_FEATURES_EXT;
  extended_dynamic_state_features.extendedDynamicState = VK_TRUE;
  extended_dynamic_state_features.pNext = &extended_dynamic_state2_features;

  VkPhysicalDeviceFeatures2 device_features2{};
  device_features2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
  device_features2.pNext = &extended_dynamic_state_features;
  vkGetPhysicalDeviceFeatures2(selected_physical_device->vk_physical_device, &device_features2);
  capabilities_.support_shader_float16 = vk_physical_device_vulkan12_features.shaderFloat16 == VK_TRUE;

  VkDeviceCreateInfo device_create_info{};
  device_create_info.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
#pragma region Queues requirement
  std::vector<VkDeviceQueueCreateInfo> queue_create_infos;
  std::map<uint32_t, std::vector<float>> unique_queue_families;
  const auto add_queue_request = [&](const uint32_t queue_family_index, const float priority) {
    unique_queue_families[queue_family_index].emplace_back(priority);
  };
  if (selected_physical_device->queue_family_indices.graphics_and_compute_family.has_value()) {
    const auto graphics_family = selected_physical_device->queue_family_indices.graphics_and_compute_family.value();
#if defined(WIN32) || defined(_WIN32) || defined(__WIN32__) || defined(__NT__)
    add_queue_request(graphics_family, kBackgroundQueuePriority);
    add_queue_request(graphics_family, kInteractiveQueuePriority);
#else
    add_queue_request(graphics_family, kInteractiveQueuePriority);
#endif
  }
  if (selected_physical_device->queue_family_indices.compute_family.has_value() &&
      selected_physical_device->queue_family_indices.compute_family !=
          selected_physical_device->queue_family_indices.graphics_and_compute_family) {
    add_queue_request(selected_physical_device->queue_family_indices.compute_family.value(), kBackgroundQueuePriority);
  }
  if (selected_physical_device->queue_family_indices.present_family.has_value()) {
    const auto present_family = selected_physical_device->queue_family_indices.present_family.value();
#if defined(WIN32) || defined(_WIN32) || defined(__WIN32__) || defined(__NT__)
    if (present_family == selected_physical_device->queue_family_indices.graphics_and_compute_family.value()) {
      add_queue_request(present_family, kInteractiveQueuePriority);
    } else if (present_family != selected_physical_device->queue_family_indices.compute_family.value()) {
      add_queue_request(present_family, kInteractiveQueuePriority);
    }
#else
    if (present_family != selected_physical_device->queue_family_indices.graphics_and_compute_family.value() &&
        present_family != selected_physical_device->queue_family_indices.compute_family.value()) {
      add_queue_request(present_family, kInteractiveQueuePriority);
    }
#endif
  }

  for (auto& queue_family : unique_queue_families) {
    VkDeviceQueueCreateInfo queue_create_info{};
    queue_create_info.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    queue_create_info.queueFamilyIndex = queue_family.first;
    queue_create_info.queueCount = static_cast<uint32_t>(queue_family.second.size());
    queue_create_info.pQueuePriorities = queue_family.second.data();
    queue_create_infos.push_back(queue_create_info);
  }

  device_create_info.queueCreateInfoCount = static_cast<uint32_t>(queue_create_infos.size());
  device_create_info.pQueueCreateInfos = queue_create_infos.data();
#pragma endregion

  device_create_info.pEnabledFeatures = nullptr;
  device_create_info.pNext = &device_features2;

  device_create_info.enabledExtensionCount = static_cast<uint32_t>(required_device_extension_names_.size());
  device_create_info.ppEnabledExtensionNames = c_required_device_extensions.data();

  device_create_info.enabledLayerCount = static_cast<uint32_t>(required_layers_.size());
  device_create_info.ppEnabledLayerNames = c_required_layers.data();

  if (CheckVk(vkCreateDevice(selected_physical_device->vk_physical_device, &device_create_info, nullptr,
                             &vk_device_)) != VK_SUCCESS) {
    throw std::runtime_error("Failed to create logical device!");
  }

#ifdef EVOENGINE_WINDOWS
  if (selected_physical_device->queue_family_indices.graphics_and_compute_family.has_value()) {
    main_queue_ = std::make_unique<CommandQueue>();
    immediate_submit_queue_ = std::make_unique<CommandQueue>();
    vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.graphics_and_compute_family.value(), 0,
                     &immediate_submit_queue_->vk_queue_);
    vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.graphics_and_compute_family.value(), 1,
                     &main_queue_->vk_queue_);
  }
  if (selected_physical_device->queue_family_indices.HasDedicatedComputeFamily()) {
    compute_queue_ = std::make_unique<CommandQueue>();
    vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.compute_family.value(), 0,
                     &compute_queue_->vk_queue_);
  } else {
    compute_queue_.reset();
  }
  if (selected_physical_device->queue_family_indices.present_family.has_value()) {
    present_queue_ = std::make_unique<CommandQueue>();
    if (selected_physical_device->queue_family_indices.graphics_and_compute_family.value() !=
        selected_physical_device->queue_family_indices.present_family.value()) {
      vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.present_family.value(), 0,
                       &present_queue_->vk_queue_);
    } else {
      vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.present_family.value(), 2,
                       &present_queue_->vk_queue_);
    }
  }
#else
  if (selected_physical_device->queue_family_indices.graphics_and_compute_family.has_value()) {
    main_queue_ = std::make_unique<CommandQueue>();
    immediate_submit_queue_ = std::make_unique<CommandQueue>();
    vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.graphics_and_compute_family.value(), 0,
                     &immediate_submit_queue_->vk_queue_);
    vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.graphics_and_compute_family.value(), 0,
                     &main_queue_->vk_queue_);
  }
  if (selected_physical_device->queue_family_indices.HasDedicatedComputeFamily()) {
    compute_queue_ = std::make_unique<CommandQueue>();
    vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.compute_family.value(), 0,
                     &compute_queue_->vk_queue_);
  } else {
    compute_queue_.reset();
  }
  if (selected_physical_device->queue_family_indices.present_family.has_value()) {
    present_queue_ = std::make_unique<CommandQueue>();
    if (selected_physical_device->queue_family_indices.graphics_and_compute_family.value() !=
        selected_physical_device->queue_family_indices.present_family.value()) {
      vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.present_family.value(), 0,
                       &present_queue_->vk_queue_);
    } else {
      vkGetDeviceQueue(vk_device_, selected_physical_device->queue_family_indices.present_family.value(), 0,
                       &present_queue_->vk_queue_);
    }
  }
#endif
#pragma endregion
}

void Platform::InitializeGpuTimestampResources() {
  const std::scoped_lock timestamp_lock(immediate_gpu_timestamp_mutex_);
  DestroyGpuTimestampResources();
  gpu_timestamp_capture_available_ = false;
  if (!initialized || vk_device_ == VK_NULL_HANDLE || !selected_physical_device ||
      !selected_physical_device->queue_family_indices.graphics_and_compute_family) {
    return;
  }

  uint32_t queue_family_count = 0;
  vkGetPhysicalDeviceQueueFamilyProperties(selected_physical_device->vk_physical_device, &queue_family_count, nullptr);
  std::vector<VkQueueFamilyProperties> queue_family_properties(queue_family_count);
  vkGetPhysicalDeviceQueueFamilyProperties(selected_physical_device->vk_physical_device, &queue_family_count,
                                           queue_family_properties.data());
  const uint32_t queue_family_index =
      selected_physical_device->queue_family_indices.graphics_and_compute_family.value();
  if (queue_family_index >= queue_family_properties.size() ||
      selected_physical_device->properties.limits.timestampComputeAndGraphics != VK_TRUE) {
    return;
  }
  gpu_timestamp_valid_bits_ = queue_family_properties[queue_family_index].timestampValidBits;
  if (gpu_timestamp_valid_bits_ == 0) {
    return;
  }
  gpu_timestamp_period_nanoseconds_ = selected_physical_device->properties.limits.timestampPeriod;

  VkQueryPoolCreateInfo query_pool_create_info{};
  query_pool_create_info.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
  query_pool_create_info.queryType = VK_QUERY_TYPE_TIMESTAMP;
  query_pool_create_info.queryCount = kGpuTimestampQueriesPerFrame;
  gpu_timestamp_frames_.resize(max_frame_in_flight_);
  for (auto& frame : gpu_timestamp_frames_) {
    CheckVk(vkCreateQueryPool(vk_device_, &query_pool_create_info, nullptr, &frame.query_pool));
  }
  query_pool_create_info.queryCount = kGpuTimestampQueriesPerFrame;
  CheckVk(vkCreateQueryPool(vk_device_, &query_pool_create_info, nullptr, &immediate_gpu_timestamp_query_pool_));
  gpu_timestamp_capture_available_ = true;
}

void Platform::DestroyGpuTimestampResources() {
  const std::scoped_lock timestamp_lock(immediate_gpu_timestamp_mutex_);
  if (vk_device_ != VK_NULL_HANDLE) {
    for (auto& frame : gpu_timestamp_frames_) {
      if (frame.query_pool != VK_NULL_HANDLE) {
        vkDestroyQueryPool(vk_device_, frame.query_pool, nullptr);
      }
    }
    if (immediate_gpu_timestamp_query_pool_ != VK_NULL_HANDLE) {
      vkDestroyQueryPool(vk_device_, immediate_gpu_timestamp_query_pool_, nullptr);
    }
  }
  gpu_timestamp_frames_.clear();
  immediate_gpu_timestamp_query_pool_ = VK_NULL_HANDLE;
  gpu_timestamp_capture_available_ = false;
  gpu_timestamp_capture_enabled_ = false;
  gpu_timestamp_capture_session_index_ = 0;
  gpu_timestamp_valid_bits_ = 0;
  gpu_timestamp_period_nanoseconds_ = 0.0;
  {
    const std::scoped_lock stats_lock(gpu_timestamp_stats_mutex_);
    gpu_timestamp_stats_.clear();
    gpu_timestamp_frame_history_.clear();
  }
  {
    const std::scoped_lock stats_lock(cpu_timing_stats_mutex_);
    cpu_timing_stats_.clear();
  }
}

void Platform::PrepareGpuTimestampCommands(const VkCommandBuffer command_buffer) {
  if (!gpu_timestamp_capture_enabled_ || !gpu_timestamp_capture_available_ ||
      current_frame_index_ >= gpu_timestamp_frames_.size())
    return;
  auto& frame = gpu_timestamp_frames_[current_frame_index_];
  if (!frame.reset_recorded && frame.query_pool != VK_NULL_HANDLE) {
    // The first timed scope may be inside rendering, where query resets are forbidden.
    vkCmdResetQueryPool(command_buffer, frame.query_pool, 0, kGpuTimestampQueriesPerFrame);
    frame.reset_recorded = true;
  }
}

void Platform::PrepareGpuTimestampFrame(const uint32_t frame_index) {
  if (frame_index >= gpu_timestamp_frames_.size()) {
    return;
  }
  auto& frame = gpu_timestamp_frames_[frame_index];
  frame.next_query = 0;
  frame.next_scope_order = 0;
  frame.skipped_scope_count = 0;
  frame.application_frame_index = gpu_timestamp_capture_enabled_ ? frame_count : 0;
  frame.capture_session_index = gpu_timestamp_capture_enabled_ ? gpu_timestamp_capture_session_index_ : 0;
  frame.reset_recorded = false;
  frame.capacity_warning_reported = false;
  frame.scopes.clear();
}

void Platform::ResolveGpuTimestampFrame(const uint32_t frame_index) {
  if (frame_index >= gpu_timestamp_frames_.size()) {
    return;
  }
  const auto& frame = gpu_timestamp_frames_[frame_index];
  if (frame.capture_session_index == 0) {
    return;
  }
  std::vector<uint64_t> timestamps;
  if (frame.next_query > 0) {
    timestamps.resize(frame.next_query);
    if (vkGetQueryPoolResults(vk_device_, frame.query_pool, 0, frame.next_query, timestamps.size() * sizeof(uint64_t),
                              timestamps.data(), sizeof(uint64_t), VK_QUERY_RESULT_64_BIT) != VK_SUCCESS) {
      timestamps.clear();
    }
  }
  std::vector<GpuTimestampQuerySample> query_samples;
  query_samples.reserve(frame.scopes.size());
  for (const auto& scope : frame.scopes) {
    query_samples.emplace_back(scope.query_sample);
  }
  auto snapshot = BuildGpuTimestampFrameSnapshot(frame.application_frame_index, frame.capture_session_index,
                                                 kGpuTimestampQueriesPerFrame, frame.next_query,
                                                 frame.skipped_scope_count, query_samples, timestamps,
                                                 gpu_timestamp_period_nanoseconds_, gpu_timestamp_valid_bits_);
  for (const auto& aggregate : BuildGpuTimestampPassAggregates(snapshot)) {
    AccumulateGpuTimestamp(aggregate.metadata.display_name, aggregate.total_milliseconds);
  }
  {
    const std::scoped_lock stats_lock(gpu_timestamp_stats_mutex_);
    const auto existing = std::find_if(gpu_timestamp_frame_history_.begin(), gpu_timestamp_frame_history_.end(),
                                       [&](const auto& candidate) {
                                         return candidate.application_frame_index == snapshot.application_frame_index &&
                                                candidate.capture_session_index == snapshot.capture_session_index;
                                       });
    if (existing == gpu_timestamp_frame_history_.end()) {
      gpu_timestamp_frame_history_.emplace_back(std::move(snapshot));
    } else {
      for (auto& sample : existing->samples) {
        sample.order_index = static_cast<uint32_t>(snapshot.samples.size());
        snapshot.samples.emplace_back(std::move(sample));
      }
      *existing = std::move(snapshot);
    }
    if (gpu_timestamp_frame_history_.size() > max_gpu_timestamp_frame_history_) {
      gpu_timestamp_frame_history_.erase(gpu_timestamp_frame_history_.begin());
    }
  }
}

void Platform::AccumulateGpuTimestamp(const std::string& name, const double milliseconds) {
  const std::scoped_lock stats_lock(gpu_timestamp_stats_mutex_);
  auto& stats = gpu_timestamp_stats_[name];
  stats.name = name;
  stats.AddSample(milliseconds);
}

void Platform::AccumulateImmediateGpuTimestamp(const GpuTimestampScopeMetadata& metadata, const double milliseconds) {
  AccumulateGpuTimestamp(metadata.display_name, milliseconds);
  GpuTimestampSample sample;
  sample.metadata = metadata;
  sample.metadata.queue = GpuTimestampQueue::Immediate;
  sample.duration_milliseconds = milliseconds;
  const std::scoped_lock stats_lock(gpu_timestamp_stats_mutex_);
  const auto frame_search =
      std::find_if(gpu_timestamp_frame_history_.rbegin(), gpu_timestamp_frame_history_.rend(), [&](const auto& frame) {
        return frame.application_frame_index == frame_count &&
               frame.capture_session_index == gpu_timestamp_capture_session_index_;
      });
  if (frame_search == gpu_timestamp_frame_history_.rend()) {
    auto& frame = gpu_timestamp_frame_history_.emplace_back();
    frame.application_frame_index = frame_count;
    frame.capture_session_index = gpu_timestamp_capture_session_index_;
    frame.results_available = true;
    frame.samples.emplace_back(std::move(sample));
  } else {
    sample.order_index = static_cast<uint32_t>(frame_search->samples.size());
    frame_search->samples.emplace_back(std::move(sample));
  }
  if (gpu_timestamp_frame_history_.size() > max_gpu_timestamp_frame_history_) {
    gpu_timestamp_frame_history_.erase(gpu_timestamp_frame_history_.begin());
  }
}

void Platform::AccumulateCpuTiming(const std::string& name, const double milliseconds) {
  const std::scoped_lock stats_lock(cpu_timing_stats_mutex_);
  auto& stats = cpu_timing_stats_[name];
  stats.name = name;
  stats.AddSample(milliseconds);
}

auto Platform::DivUp(const uint32_t a, uint32_t b) -> uint32_t {
  return (a + b - 1) / b;
}

void Platform::EverythingBarrier(const VkCommandBuffer vk_command_buffer) {
  VkMemoryBarrier2 memory_barrier{};
  memory_barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
  memory_barrier.srcStageMask = memory_barrier.dstStageMask = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
  memory_barrier.srcAccessMask = memory_barrier.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
  VkDependencyInfo dependency_info{};
  dependency_info.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
  dependency_info.memoryBarrierCount = 1;
  dependency_info.pMemoryBarriers = &memory_barrier;

  vkCmdPipelineBarrier2(vk_command_buffer, &dependency_info);
}

void Platform::BufferMemoryBarrier(const VkCommandBuffer vk_command_buffer, const Buffer& buffer,
                                   const uint32_t src_queue_family_index, const uint32_t dst_queue_family_index,
                                   const bool release_barrier) {
  VkBufferMemoryBarrier2 buffer_barrier{};
  buffer_barrier.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2;
  buffer_barrier.srcStageMask = buffer_barrier.dstStageMask = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
  buffer_barrier.srcAccessMask = buffer_barrier.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
  buffer_barrier.srcQueueFamilyIndex = src_queue_family_index;
  buffer_barrier.dstQueueFamilyIndex = dst_queue_family_index;
  buffer_barrier.buffer = buffer.GetVkBuffer();
  buffer_barrier.offset = 0;
  buffer_barrier.size = VK_WHOLE_SIZE;
  if (src_queue_family_index != VK_QUEUE_FAMILY_IGNORED || dst_queue_family_index != VK_QUEUE_FAMILY_IGNORED) {
    if (release_barrier) {
      buffer_barrier.dstStageMask = 0;
      buffer_barrier.dstAccessMask = 0;
    } else {
      buffer_barrier.srcStageMask = 0;
      buffer_barrier.srcAccessMask = 0;
    }
  }

  VkDependencyInfo dependency_info{};
  dependency_info.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
  dependency_info.bufferMemoryBarrierCount = 1;
  dependency_info.pBufferMemoryBarriers = &buffer_barrier;

  vkCmdPipelineBarrier2(vk_command_buffer, &dependency_info);
}

void Platform::BufferMemoryBarrier(const VkCommandBuffer vk_command_buffer, const Buffer& buffer,
                                   const VkPipelineStageFlags2 source_stages, const VkAccessFlags2 source_access,
                                   const VkPipelineStageFlags2 destination_stages,
                                   const VkAccessFlags2 destination_access) {
  VkBufferMemoryBarrier2 buffer_barrier{};
  buffer_barrier.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2;
  buffer_barrier.srcStageMask = source_stages;
  buffer_barrier.srcAccessMask = source_access;
  buffer_barrier.dstStageMask = destination_stages;
  buffer_barrier.dstAccessMask = destination_access;
  buffer_barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  buffer_barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  buffer_barrier.buffer = buffer.GetVkBuffer();
  buffer_barrier.offset = 0;
  buffer_barrier.size = VK_WHOLE_SIZE;

  VkDependencyInfo dependency_info{};
  dependency_info.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
  dependency_info.bufferMemoryBarrierCount = 1;
  dependency_info.pBufferMemoryBarriers = &buffer_barrier;
  vkCmdPipelineBarrier2(vk_command_buffer, &dependency_info);
}

void Platform::SetupVmaAllocator() {
#pragma region VMA
  VmaVulkanFunctions vulkan_functions{};
  vulkan_functions.vkGetInstanceProcAddr = vkGetInstanceProcAddr;
  vulkan_functions.vkGetDeviceProcAddr = vkGetDeviceProcAddr;
  const auto& graphics = GetInstance();

  VmaAllocatorCreateInfo vma_allocator_create_info{};
  vma_allocator_create_info.flags = VMA_ALLOCATOR_CREATE_BUFFER_DEVICE_ADDRESS_BIT;
  vma_allocator_create_info.physicalDevice = graphics.selected_physical_device->vk_physical_device;
  vma_allocator_create_info.device = vk_device_;
  vma_allocator_create_info.instance = vk_instance_;
  vma_allocator_create_info.vulkanApiVersion = volkGetInstanceVersion();
  vma_allocator_create_info.pVulkanFunctions = &vulkan_functions;
  CheckVk(vmaCreateAllocator(&vma_allocator_create_info, &vma_allocator_));
#pragma endregion
}

std::string Platform::StringifyResultVk(const VkResult& result) {
  switch (result) {
    case VK_SUCCESS:
      return "Success";
    case VK_NOT_READY:
      return "A fence or query has not yet completed";
    case VK_TIMEOUT:
      return "A wait operation has not completed in the specified time";
    case VK_EVENT_SET:
      return "An event is signaled";
    case VK_EVENT_RESET:
      return "An event is not signaled";
    case VK_INCOMPLETE:
      return "A return array was too small for the result";
    case VK_ERROR_OUT_OF_HOST_MEMORY:
      return "A host memory allocation has failed";
    case VK_ERROR_OUT_OF_DEVICE_MEMORY:
      return "A device memory allocation has failed";
    case VK_ERROR_INITIALIZATION_FAILED:
      return "Initialization of an object could not be completed for implementation-specific reasons";
    case VK_ERROR_DEVICE_LOST:
      return "The logical or physical device has been lost";
    case VK_ERROR_MEMORY_MAP_FAILED:
      return "Mapping of a memory object has failed";
    case VK_ERROR_LAYER_NOT_PRESENT:
      return "A requested layer is not present or could not be loaded";
    case VK_ERROR_EXTENSION_NOT_PRESENT:
      return "A requested extension is not supported";
    case VK_ERROR_FEATURE_NOT_PRESENT:
      return "A requested feature is not supported";
    case VK_ERROR_INCOMPATIBLE_DRIVER:
      return "The requested version of Vulkan is not supported by the driver or is otherwise incompatible";
    case VK_ERROR_TOO_MANY_OBJECTS:
      return "Too many objects of the type have already been created";
    case VK_ERROR_FORMAT_NOT_SUPPORTED:
      return "A requested format is not supported on this device";
    case VK_ERROR_SURFACE_LOST_KHR:
      return "A surface is no longer available";
    case VK_ERROR_OUT_OF_POOL_MEMORY:
      return "A allocation failed due to having no more space in the descriptor pool";
    case VK_SUBOPTIMAL_KHR:
      return "A swapchain no longer matches the surface properties exactly, but can still be used";
    case VK_ERROR_OUT_OF_DATE_KHR:
      return "A surface has changed in such a way that it is no longer compatible with the swapchain";
    case VK_ERROR_INCOMPATIBLE_DISPLAY_KHR:
      return "The display used by a swapchain does not use the same presentable image layout";
    case VK_ERROR_NATIVE_WINDOW_IN_USE_KHR:
      return "The requested window is already connected to a VkSurfaceKHR, or to some other non-Vulkan API";
    case VK_ERROR_VALIDATION_FAILED_EXT:
      return "A validation layer found an error";
    default:
      return "Unknown Vulkan error";
  }
}

VkResult Platform::CheckVk(const VkResult& result) {
  if (result >= 0) {
    return result;
  }
#ifdef ENABLE_NVIDIA_NSIGHT_AFTERMATH
  if (result == VK_ERROR_DEVICE_LOST) {
    // Device lost notification is asynchronous to the NVIDIA display
    // driver's GPU crash handling. Give the Nsight Aftermath GPU crash dump
    // thread some time to do its work before terminating the process.
    constexpr auto tdr_termination_timeout = std::chrono::seconds(3);
    const auto t_start = std::chrono::steady_clock::now();
    auto t_elapsed = std::chrono::milliseconds::zero();

    GFSDK_Aftermath_CrashDump_Status status = GFSDK_Aftermath_CrashDump_Status_Unknown;
    AFTERMATH_CHECK_ERROR(GFSDK_Aftermath_GetCrashDumpStatus(&status));

    while (status != GFSDK_Aftermath_CrashDump_Status_CollectingDataFailed &&
           status != GFSDK_Aftermath_CrashDump_Status_Finished && t_elapsed < tdr_termination_timeout) {
      // Sleep 50ms and poll the status again until timeout or Aftermath finished processing the crash dump.
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      AFTERMATH_CHECK_ERROR(GFSDK_Aftermath_GetCrashDumpStatus(&status));

      auto t_end = std::chrono::steady_clock::now();
      t_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(t_end - t_start);
    }

    if (status != GFSDK_Aftermath_CrashDump_Status_Finished) {
      std::stringstream err_msg;
      err_msg << "Unexpected crash dump status: " << status;
      EVOENGINE_ERROR(err_msg.str().c_str());
    }

    // Terminate on failure
    EVOENGINE_ERROR("Vulkan error : Device Lost, GPU dump file saved to application folder.");
  }
#endif

  const std::string failure = std::to_string(result) + "] - " + StringifyResultVk(result);
  EVOENGINE_ERROR("Vulkan-[Error]: [" + failure);
  return result;
}

void Platform::CreateSwapChain() {
  const auto application_info = ApplicationContext::Get().GetApplicationInfo();
  const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>();

  auto& graphics = GetInstance();
  ReleaseFullScreenExclusive();
  full_screen_exclusive_swapchain_ = false;
  graphics.selected_physical_device->QuerySwapChainSupport();
  if (graphics.frame_count > 0 && window_layer &&
      window_layer->requested_display_mode_ == WindowDisplayMode::ExclusiveFullscreen &&
      !graphics.selected_physical_device->swap_chain_support_details.full_screen_exclusive) {
    window_layer->FallBackFromExclusive("exclusive presentation is unsupported for this surface");
    graphics.selected_physical_device->QuerySwapChainSupport();
  }

  const auto& swap_chain_support_details = graphics.selected_physical_device->swap_chain_support_details;
  VkSurfaceFormatKHR surface_format = swap_chain_support_details.formats[0];
  for (const auto& available_format : swap_chain_support_details.formats) {
    if (available_format.format == Constants::swap_chain_image_format &&
        available_format.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
      surface_format = available_format;
      break;
    }
  }
  VkPresentModeKHR present_mode = VK_PRESENT_MODE_FIFO_KHR;
  for (const auto& available_present_mode : swap_chain_support_details.present_modes) {
    if (available_present_mode == VK_PRESENT_MODE_MAILBOX_KHR) {
      present_mode = available_present_mode;
      break;
    }
  }

  VkExtent2D extent = {};
  if (swapchain_)
    extent = swapchain_->GetImageExtent();
  if (swap_chain_support_details.capabilities.currentExtent.width != 0 &&
      swap_chain_support_details.capabilities.currentExtent.height != 0 &&
      swap_chain_support_details.capabilities.currentExtent.width != std::numeric_limits<uint32_t>::max()) {
    extent = swap_chain_support_details.capabilities.currentExtent;
  } else {
    int width, height;
    if (window_layer)
      glfwGetFramebufferSize(window_layer->window_, &width, &height);
    else {
      width = application_info.default_window_size.x;
      height = application_info.default_window_size.y;
    }
    if (width > 0 && height > 0) {
      VkExtent2D actual_extent = {static_cast<uint32_t>(width), static_cast<uint32_t>(height)};

      actual_extent.width =
          std::clamp(actual_extent.width, swap_chain_support_details.capabilities.minImageExtent.width,
                     swap_chain_support_details.capabilities.maxImageExtent.width);
      actual_extent.height =
          std::clamp(actual_extent.height, swap_chain_support_details.capabilities.minImageExtent.height,
                     swap_chain_support_details.capabilities.maxImageExtent.height);
      extent = actual_extent;
    }
  }

  uint32_t image_count = swap_chain_support_details.capabilities.minImageCount + 1;
  if (swap_chain_support_details.capabilities.maxImageCount > 0 &&
      image_count > swap_chain_support_details.capabilities.maxImageCount) {
    image_count = swap_chain_support_details.capabilities.maxImageCount;
  }

  VkSwapchainCreateInfoKHR swapchain_create_info{};
  swapchain_create_info.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
  swapchain_create_info.surface = vk_surface_;

  swapchain_create_info.minImageCount = image_count;
  swapchain_create_info.imageFormat = surface_format.format;
  swapchain_create_info.imageColorSpace = surface_format.colorSpace;
  swapchain_create_info.imageExtent = extent;
  swapchain_create_info.imageArrayLayers = 1;
  /*
   * It is also possible that you'll render images to a separate image first to perform operations like post-processing.
   * In that case you may use a value like VK_IMAGE_USAGE_TRANSFER_DST_BIT instead and use a memory operation to
   * transfer the rendered image to a swap chain image.
   */
  swapchain_create_info.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;

  uint32_t queue_family_indices[] = {
      graphics.selected_physical_device->queue_family_indices.graphics_and_compute_family.value(),
      graphics.selected_physical_device->queue_family_indices.present_family.value()};

  if (graphics.selected_physical_device->queue_family_indices.graphics_and_compute_family !=
      graphics.selected_physical_device->queue_family_indices.present_family) {
    swapchain_create_info.imageSharingMode = VK_SHARING_MODE_CONCURRENT;
    swapchain_create_info.queueFamilyIndexCount = 2;
    swapchain_create_info.pQueueFamilyIndices = queue_family_indices;
  } else {
    swapchain_create_info.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
  }

  swapchain_create_info.preTransform = swap_chain_support_details.capabilities.currentTransform;
  swapchain_create_info.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
  swapchain_create_info.presentMode = present_mode;
  swapchain_create_info.clipped = VK_TRUE;
#ifdef EVOENGINE_WINDOWS
  VkSurfaceFullScreenExclusiveInfoEXT exclusive_info{VK_STRUCTURE_TYPE_SURFACE_FULL_SCREEN_EXCLUSIVE_INFO_EXT};
  VkSurfaceFullScreenExclusiveWin32InfoEXT monitor_info{VK_STRUCTURE_TYPE_SURFACE_FULL_SCREEN_EXCLUSIVE_WIN32_INFO_EXT};
  // Establish the surface with one borderless presentation before taking exclusive ownership.
  const bool request_exclusive = graphics.frame_count > 0 && window_layer &&
                                 window_layer->requested_display_mode_ == WindowDisplayMode::ExclusiveFullscreen &&
                                 full_screen_exclusive_supported_;
  if (full_screen_exclusive_supported_) {
    exclusive_info.fullScreenExclusive = request_exclusive ? VK_FULL_SCREEN_EXCLUSIVE_APPLICATION_CONTROLLED_EXT
                                                           : VK_FULL_SCREEN_EXCLUSIVE_DISALLOWED_EXT;
    if (request_exclusive) {
      monitor_info.hmonitor = MonitorFromWindow(glfwGetWin32Window(window_layer->window_), MONITOR_DEFAULTTOPRIMARY);
      exclusive_info.pNext = &monitor_info;
    }
    swapchain_create_info.pNext = &exclusive_info;
  }
#endif

  if (swapchain_) {
    swapchain_create_info.oldSwapchain = swapchain_->GetVkSwapchain();
  } else {
    swapchain_create_info.oldSwapchain = VK_NULL_HANDLE;
  }

  if (extent.width == 0) {
    EVOENGINE_ERROR("WRONG")
  }
  try {
    swapchain_ = std::make_shared<Swapchain>(swapchain_create_info);
  } catch (const std::exception& error) {
#ifdef EVOENGINE_WINDOWS
    if (request_exclusive) {
      swapchain_.reset();
      window_layer->FallBackFromExclusive(error.what());
      CreateSwapChain();
      return;
    }
#endif
    throw;
  }
#ifdef EVOENGINE_WINDOWS
  full_screen_exclusive_swapchain_ = request_exclusive;
#endif

  VkSemaphoreCreateInfo semaphore_create_info{};
  semaphore_create_info.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
  image_available_semaphores_.clear();
  for (int i = 0; i < max_frame_in_flight_; i++) {
    image_available_semaphores_.emplace_back(std::make_unique<Semaphore>(semaphore_create_info));
  }
  render_finished_semaphores_.clear();
  render_finished_semaphores_.reserve(swapchain_->GetAllVkImages().size());
  for (size_t i = 0; i < swapchain_->GetAllVkImages().size(); i++) {
    render_finished_semaphores_.emplace_back(std::make_unique<Semaphore>(semaphore_create_info));
  }

  swapchain_version_++;
}

void Platform::CreateSwapChainSyncObjects() {
  VkSemaphoreCreateInfo semaphore_create_info{};
  semaphore_create_info.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
  VkFenceCreateInfo fence_create_info{};
  fence_create_info.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
  fence_create_info.flags = VK_FENCE_CREATE_SIGNALED_BIT;
  compute_finished_semaphores_.clear();
  in_flight_fences_.clear();
  for (auto& states : frame_submission_states_) {
    ResolveFrameSubmissionStates(states, FrameSubmissionState::Status::Discarded);
  }
  frame_submission_states_.clear();
  frame_submission_states_.resize(max_frame_in_flight_);
  frame_slot_submitted_.assign(max_frame_in_flight_, false);
  for (int i = 0; i < max_frame_in_flight_; i++) {
    compute_finished_semaphores_.emplace_back(std::make_unique<Semaphore>(semaphore_create_info));
    in_flight_fences_.emplace_back(std::make_unique<Fence>(fence_create_info));
  }
}

void Platform::WaitForFrameSlotSubmission(const uint32_t frame_index, const std::string& wait_name) {
  if (frame_index >= frame_slot_submitted_.size()) {
    return;
  }
  if (!frame_slot_submitted_[frame_index]) {
    if (gpu_timestamp_capture_enabled_ && !wait_name.empty()) {
      AccumulateCpuTiming("Redundant Fence Wait", 0.0);
    }
    return;
  }
  const VkFence fence = in_flight_fences_[frame_index]->GetVkFence();
  const auto wait_start = std::chrono::steady_clock::now();
  {
    const ProfilerScope synchronization_scope(wait_name.empty() ? "Frame Fence Wait" : wait_name, "Synchronization");
    CheckVk(vkWaitForFences(vk_device_, 1, &fence, VK_TRUE, UINT64_MAX));
  }
  if (gpu_timestamp_capture_enabled_ && !wait_name.empty()) {
    AccumulateCpuTiming(
        wait_name, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - wait_start).count());
  }
  ResolveFrameSubmissionStates(frame_submission_states_[frame_index], FrameSubmissionState::Status::Submitted);
  ResolveGpuTimestampFrame(frame_index);
  frame_slot_submitted_[frame_index] = false;

  // A fence only covers its own submission: free buffers retired before the oldest frame still pending, or up to the
  // newest submitted frame when none is pending (the frame being recorded is never submitted yet, so never freed).
  uint64_t completed_frame = 0;
  bool any_pending = false;
  for (uint32_t slot = 0; slot < frame_slot_submitted_.size() && slot < slot_submitted_frame.size(); ++slot) {
    if (frame_slot_submitted_[slot]) {
      completed_frame =
          any_pending ? std::min(completed_frame, slot_submitted_frame[slot] - 1) : slot_submitted_frame[slot] - 1;
      any_pending = true;
    }
  }
  if (!any_pending && !slot_submitted_frame.empty()) {
    completed_frame = *std::max_element(slot_submitted_frame.begin(), slot_submitted_frame.end());
  }
  DestroyRetiredBuffers(completed_frame);
}

void Platform::RetireBuffer(const VkBuffer vk_buffer, const VmaAllocation vma_allocation) {
  {
    std::lock_guard lock(retired_buffers_mutex);
    if (defer_buffer_destruction) {
      retired_buffers.push_back({vk_buffer, vma_allocation, recording_frame.load()});
      return;
    }
  }
  vmaDestroyBuffer(GetVmaAllocator(), vk_buffer, vma_allocation);
}

void Platform::RecreateSwapChain() {
  WaitForDeviceIdle();
  ReleaseFullScreenExclusive();
  CreateSwapChain();
}

void Platform::ReleaseFullScreenExclusive() {
#ifdef EVOENGINE_WINDOWS
  if (full_screen_exclusive_acquired_ && swapchain_) {
    vkReleaseFullScreenExclusiveModeEXT(vk_device_, swapchain_->GetVkSwapchain());
    full_screen_exclusive_acquired_ = false;
  }
#endif
}

bool Platform::AcquireFullScreenExclusive() {
#ifdef EVOENGINE_WINDOWS
  if (full_screen_exclusive_acquired_) {
    return true;
  }
  if (full_screen_exclusive_swapchain_ && swapchain_ &&
      vkAcquireFullScreenExclusiveModeEXT(vk_device_, swapchain_->GetVkSwapchain()) == VK_SUCCESS) {
    full_screen_exclusive_acquired_ = true;
    return true;
  }
#endif
  return false;
}

void Platform::NotifyWindowFocus(const bool focused) {
  auto& platform = GetInstance();
  const auto window = ApplicationContext::Get().GetLayer<WindowLayer>();
  if (!window || window->requested_display_mode_ != WindowDisplayMode::ExclusiveFullscreen)
    return;
  if (!focused)
    platform.full_screen_exclusive_focus_lost_ = true;
}

void Platform::OnDestroy() {
  auto& graphics = GetInstance();
  WaitForFrameSubmissions("Shutdown Frame Fence Wait");
  for (auto& states : graphics.frame_submission_states_) {
    ResolveFrameSubmissionStates(states, FrameSubmissionState::Status::Discarded);
  }
  if (graphics.gpu_service_) {
    graphics.gpu_service_->Shutdown();
  }
  WaitForDeviceIdle();
  // The device is idle: free everything retired so far; buffers released during teardown are destroyed directly.
  {
    std::lock_guard lock(retired_buffers_mutex);
    defer_buffer_destruction = false;
  }
  DestroyRetiredBuffers(UINT64_MAX);
  slot_submitted_frame.clear();
  recording_frame.store(0);

  graphics.ResetCommandBuffers();
  graphics.DestroyGpuTimestampResources();

  graphics.immediate_submit_queue_.reset();
  graphics.main_queue_.reset();
  graphics.compute_queue_.reset();
  graphics.present_queue_.reset();

  graphics.required_layers_.clear();
  graphics.vk_supported_layers_.clear();
  graphics.required_instance_extension_names_.clear();
  graphics.vk_supported_instance_extensions_.clear();
  graphics.required_device_extension_names_.clear();

#pragma region Vulkan
  graphics.ReleaseFullScreenExclusive();
  graphics.full_screen_exclusive_swapchain_ = false;
  graphics.full_screen_exclusive_supported_ = false;
  graphics.full_screen_exclusive_focus_lost_ = false;
  graphics.image_available_semaphores_.clear();
  graphics.swapchain_.reset();
  graphics.swapchain_version_ = 0;
  graphics.frame_count = 0;

  graphics.used_command_buffer_size_ = 0;
  graphics.render_texture_present_pipeline.reset();
  graphics.descriptor_pool_.reset();
  graphics.command_buffer_pool_.clear();
  graphics.used_compute_command_buffer_size_ = 0;
  graphics.compute_command_buffer_pool_.clear();
  graphics.compute_command_pool_.reset();
  graphics.command_pool_.reset();
  graphics.image_available_semaphores_.clear();
  graphics.render_finished_semaphores_.clear();
  graphics.compute_finished_semaphores_.clear();
  graphics.in_flight_fences_.clear();
  graphics.frame_submission_states_.clear();
  graphics.frame_slot_submitted_.clear();
  graphics.current_frame_index_ = 0;
  graphics.next_image_index_ = 0;
  graphics.buffer_sync_actions.clear();

  graphics.temporary_buffer_sync_actions.clear();

  if (graphics.pipeline_cache_)
    graphics.pipeline_cache_->Shutdown();
  graphics.pipeline_cache_.reset();

  vmaDestroyAllocator(graphics.vma_allocator_);
  graphics.vma_allocator_ = VK_NULL_HANDLE;

  vkDestroyDevice(graphics.vk_device_, nullptr);
  graphics.vk_device_ = VK_NULL_HANDLE;
  graphics.selected_physical_device.reset();
#pragma region Debug Messenger
#ifdef GRAPHICS_VALIDATION
  DestroyDebugUtilsMessengerExt(graphics.vk_instance_, graphics.vk_debug_messenger_, nullptr);
#endif
#pragma endregion
#pragma region Surface
  if (graphics.vk_surface_ != VK_NULL_HANDLE) {
    vkDestroySurfaceKHR(graphics.vk_instance_, graphics.vk_surface_, nullptr);
    graphics.vk_surface_ = VK_NULL_HANDLE;
  }
#pragma endregion
  vkDestroyInstance(graphics.vk_instance_, nullptr);
#pragma endregion

  graphics.physical_devices_.clear();

  graphics.vk_instance_ = nullptr;
  graphics.initialized = false;
  graphics.gpu_service_.reset();
}

void Platform::ResetCommandBuffers() {
  for (const auto& command_buffer : command_buffer_pool_[current_frame_index_]) {
    if (command_buffer->status_ == CommandBufferStatus::Recorded)
      command_buffer->Reset();
  }
  for (const auto& command_buffer : compute_command_buffer_pool_[current_frame_index_]) {
    if (command_buffer->status_ == CommandBufferStatus::Recorded)
      command_buffer->Reset();
  }
  used_command_buffer_size_ = 0;
  used_compute_command_buffer_size_ = 0;
}

#pragma endregion

void Platform::PreUpdate() {
  auto& graphics = GetInstance();
  const auto current_frame_index = graphics.current_frame_index_;
  if (graphics.frame_slot_submitted_[current_frame_index]) {
    graphics.WaitForFrameSlotSubmission(current_frame_index, "Recycled Frame Fence Wait");
  } else {
    ResolveFrameSubmissionStates(graphics.frame_submission_states_[current_frame_index],
                                 FrameSubmissionState::Status::Discarded);
  }
  const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>();
  const auto vulkan_update = [&](const std::function<void()>& swap_chain_action) {
    for (auto& i : graphics.buffer_sync_actions)
      i.second();
    for (auto& i : graphics.temporary_buffer_sync_actions)
      i();
    graphics.temporary_buffer_sync_actions.clear();
    if (GeometryStorage::HasPendingUploads()) {
      WaitForFrameSubmissions("Required Geometry Upload Fence Wait");
    }
    if (TextureStorage::HasPendingDeletes()) {
      WaitForFrameSubmissions("Required Texture Storage Fence Wait");
    }
    GeometryStorage::DeviceSync();
    TextureStorage::DeviceSync();
    swap_chain_action();
  };

  if (window_layer) {
    if (window_layer->window_size_.x != 0 && window_layer->window_size_.y != 0) {
      const auto just_now = ApplicationContext::Get().GetTimes().Now();
      vulkan_update([&]() {
        graphics.cpu_wait_time = ApplicationContext::Get().GetTimes().Now() - just_now;
        const auto acquire_next_image = [&]() {
          const ProfilerScope synchronization_scope("Swapchain Image Acquire", "Synchronization");
          return vkAcquireNextImageKHR(
              graphics.vk_device_, graphics.swapchain_->GetVkSwapchain(), UINT64_MAX,
              graphics.image_available_semaphores_[graphics.current_frame_index_]->GetVkSemaphore(), VK_NULL_HANDLE,
              &graphics.next_image_index_);
        };
        const auto prepare_swap_chain = [&] {
          if (graphics.recreate_swap_chain_) {
            graphics.recreate_swap_chain_ = false;
            graphics.RecreateSwapChain();
          }
          if (graphics.full_screen_exclusive_swapchain_ &&
              window_layer->requested_display_mode_ == WindowDisplayMode::ExclusiveFullscreen) {
            if (graphics.full_screen_exclusive_focus_lost_ ||
                !glfwGetWindowAttrib(window_layer->window_, GLFW_FOCUSED) || !graphics.AcquireFullScreenExclusive()) {
              window_layer->FallBackFromExclusive("exclusive presentation could not retain window focus");
              graphics.recreate_swap_chain_ = false;
              graphics.RecreateSwapChain();
            } else {
              window_layer->ConfirmExclusiveMode();
            }
          }
          graphics.full_screen_exclusive_focus_lost_ = false;
        };
        prepare_swap_chain();
        auto result = acquire_next_image();
        while (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_ERROR_FULL_SCREEN_EXCLUSIVE_MODE_LOST_EXT) {
          if (result == VK_ERROR_FULL_SCREEN_EXCLUSIVE_MODE_LOST_EXT) {
            graphics.full_screen_exclusive_acquired_ = false;
            window_layer->FallBackFromExclusive("exclusive presentation was lost");
          }
          graphics.recreate_swap_chain_ = true;
          prepare_swap_chain();
          result = acquire_next_image();
        }
        if (result == VK_SUBOPTIMAL_KHR) {
          graphics.recreate_swap_chain_ = true;
          result = VK_SUCCESS;
        }
        if (CheckVk(result) != VK_SUCCESS) {
          throw std::runtime_error("Failed to acquire swap chain image!");
        }
      });
    }
  } else {
    vulkan_update([] {
    });
  }
  graphics.ResetCommandBuffers();
  graphics.frame_count++;
  recording_frame.store(graphics.frame_count);
  graphics.PrepareGpuTimestampFrame(graphics.current_frame_index_);
  if (window_layer && !window_layer->GetAutoRenderMainCamera()) {
    return;
  }
  if (const auto scene = ApplicationContext::Get().GetActiveScene()) {
    if (const auto main_camera = scene->main_camera.Get<Camera>(); main_camera && main_camera->IsEnabled()) {
      main_camera->SetRequireRendering(true);
      if (window_layer) {
        main_camera->Resize(
            {graphics.swapchain_->GetImageExtent().width, graphics.swapchain_->GetImageExtent().height});
      }
    }
  }
}

void Platform::LateUpdate() {
  auto& graphics = GetInstance();
  const auto window_layer = ApplicationContext::Get().GetLayer<WindowLayer>();
  if (window_layer && (window_layer->window_size_.x == 0 || window_layer->window_size_.y == 0)) {
    return;
  }
  std::vector<std::pair<std::shared_ptr<Semaphore>, VkPipelineStageFlags>> wait_semaphores;
  std::vector<std::shared_ptr<Semaphore>> signal_semaphores;
  if (window_layer) {
    wait_semaphores.emplace_back(graphics.image_available_semaphores_[graphics.current_frame_index_],
                                 VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT);
    signal_semaphores.emplace_back(graphics.render_finished_semaphores_[graphics.next_image_index_]);
  }
  const auto submitted_frame_index = graphics.current_frame_index_;
  const auto queue_submit_start = std::chrono::steady_clock::now();
  if (graphics.compute_queue_ && graphics.used_compute_command_buffer_size_ > 0) {
    const auto& compute_command_buffers = graphics.compute_command_buffer_pool_[submitted_frame_index];
    std::vector<std::shared_ptr<CommandBuffer>> submitted_compute_command_buffers(
        compute_command_buffers.begin(), compute_command_buffers.begin() + graphics.used_compute_command_buffer_size_);
    graphics.compute_queue_->Submit(submitted_compute_command_buffers, {},
                                    {graphics.compute_finished_semaphores_[submitted_frame_index]});
    wait_semaphores.emplace_back(graphics.compute_finished_semaphores_[submitted_frame_index],
                                 VK_PIPELINE_STAGE_ALL_COMMANDS_BIT);
  }
  const VkFence in_flight_fence = graphics.in_flight_fences_[submitted_frame_index]->GetVkFence();
  CheckVk(vkResetFences(graphics.vk_device_, 1, &in_flight_fence));
  graphics.main_queue_->Submit(graphics.command_buffer_pool_[submitted_frame_index], 0,
                               graphics.used_command_buffer_size_, wait_semaphores, signal_semaphores,
                               graphics.in_flight_fences_[submitted_frame_index]);
  if (slot_submitted_frame.size() <= submitted_frame_index) {
    slot_submitted_frame.resize(submitted_frame_index + 1, 0);
  }
  slot_submitted_frame[submitted_frame_index] = recording_frame.load();
  graphics.frame_slot_submitted_[submitted_frame_index] = true;
  if (graphics.gpu_timestamp_capture_enabled_) {
    graphics.AccumulateCpuTiming(
        "Queue Submit",
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - queue_submit_start).count());
  }
  if (window_layer) {
    std::vector<std::pair<std::shared_ptr<Swapchain>, uint32_t>> targets;
    targets.emplace_back(graphics.swapchain_, graphics.next_image_index_);
    const ProfilerScope synchronization_scope("Swapchain Presentation", "Synchronization");
    const auto result = graphics.present_queue_->Present(signal_semaphores, targets);
    if (result == VK_ERROR_FULL_SCREEN_EXCLUSIVE_MODE_LOST_EXT) {
      graphics.full_screen_exclusive_acquired_ = false;
      window_layer->FallBackFromExclusive("exclusive presentation was lost");
    } else if (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR) {
      NotifyRecreateSwapChain();
    } else if (CheckVk(result) != VK_SUCCESS) {
      throw std::runtime_error("Failed to present swapchain image.");
    }
    if (window_layer->requested_display_mode_ == WindowDisplayMode::ExclusiveFullscreen &&
        !graphics.full_screen_exclusive_swapchain_)
      NotifyRecreateSwapChain();
  }
  graphics.current_frame_index_ = (graphics.current_frame_index_ + 1) % graphics.max_frame_in_flight_;
  if (window_layer) {
    if (glfwWindowShouldClose(window_layer->window_)) {
      ApplicationContext::Get().End();
    }
  }
}

bool Platform::RayTracingEnabled() {
  const auto& graphics_settings = ApplicationContext::Get().GetApplicationInfo().graphics_settings;
  return GetInstance().capabilities_.support_ray_tracing && graphics_settings.use_ray_tracing;
}

bool Platform::RayQueryEnabled() {
  const auto& graphics_settings = ApplicationContext::Get().GetApplicationInfo().graphics_settings;
  return GetInstance().capabilities_.support_ray_query && graphics_settings.use_ray_tracing;
}

bool Platform::RayTracingLinearSweptSpheresEnabled() {
  const auto& graphics_settings = ApplicationContext::Get().GetApplicationInfo().graphics_settings;
  return GetInstance().capabilities_.support_ray_tracing_linear_swept_spheres && graphics_settings.use_ray_tracing;
}

bool Platform::RayAccelerationStructureEnabled() {
  const auto& graphics_settings = ApplicationContext::Get().GetApplicationInfo().graphics_settings;
  return GetInstance().capabilities_.support_acceleration_structure && graphics_settings.use_ray_tracing &&
         (RayTracingEnabled() || RayQueryEnabled());
}

bool Platform::ShaderExecutionReorderingEnabled() {
  const auto& graphics_settings = ApplicationContext::Get().GetApplicationInfo().graphics_settings;
  return GetInstance().capabilities_.support_shader_execution_reordering && graphics_settings.use_ray_tracing;
}

bool Platform::MeshShaderEnabled() {
  const auto& graphics_settings = ApplicationContext::Get().GetApplicationInfo().graphics_settings;
  return GetInstance().capabilities_.support_mesh_shader && graphics_settings.use_mesh_shader;
}

bool Platform::Initialized() {
  const auto& graphics = GetInstance();
  return graphics.initialized;
}

uint32_t Platform::GetFrameCount() {
  const auto& graphics = GetInstance();
  return graphics.frame_count;
}

uint32_t Platform::GetPendingFrameSubmissionCount() {
  const auto& graphics = GetInstance();
  return static_cast<uint32_t>(
      std::count(graphics.frame_slot_submitted_.begin(), graphics.frame_slot_submitted_.end(), true));
}

std::shared_ptr<FrameSubmissionState> Platform::TrackCurrentFrameSubmission() {
  auto& graphics = GetInstance();
  auto state = std::make_shared<FrameSubmissionState>();
  graphics.frame_submission_states_[graphics.current_frame_index_].emplace_back(state);
  return state;
}

VkResult Platform::CreateComputePipeline(const VkComputePipelineCreateInfo& create_info, VkPipeline& pipeline,
                                         PipelineCreationFeedback& feedback) {
  auto& graphics = GetInstance();
  if (graphics.pipeline_cache_)
    return graphics.pipeline_cache_->CreateComputePipeline(create_info, pipeline, feedback);
  feedback = {};
  feedback.result = vkCreateComputePipelines(graphics.vk_device_, VK_NULL_HANDLE, 1, &create_info, nullptr, &pipeline);
  return feedback.result;
}

VkResult Platform::CreateGraphicsPipeline(const VkGraphicsPipelineCreateInfo& create_info, VkPipeline& pipeline,
                                          PipelineCreationFeedback& feedback) {
  auto& graphics = GetInstance();
  if (graphics.pipeline_cache_)
    return graphics.pipeline_cache_->CreateGraphicsPipeline(create_info, pipeline, feedback);
  feedback = {};
  feedback.result = vkCreateGraphicsPipelines(graphics.vk_device_, VK_NULL_HANDLE, 1, &create_info, nullptr, &pipeline);
  return feedback.result;
}

VkResult Platform::CreateRayTracingPipeline(const VkRayTracingPipelineCreateInfoKHR& create_info, VkPipeline& pipeline,
                                            PipelineCreationFeedback& feedback) {
  auto& graphics = GetInstance();
  if (graphics.pipeline_cache_)
    return graphics.pipeline_cache_->CreateRayTracingPipeline(create_info, pipeline, feedback);
  feedback = {};
  feedback.result = vkCreateRayTracingPipelinesKHR(graphics.vk_device_, VK_NULL_HANDLE, VK_NULL_HANDLE, 1, &create_info,
                                                   nullptr, &pipeline);
  return feedback.result;
}

bool Platform::CheckExtensionSupport(const std::string& extension_name) {
  const auto& graphics = GetInstance();

  for (const auto& layer_properties : graphics.vk_supported_layers_) {
    if (strcmp(extension_name.c_str(), layer_properties.layerName) == 0) {
      return true;
    }
  }
  return false;
}

bool Platform::CheckLayerSupport(const std::string& layer_name) {
  const auto& graphics = GetInstance();
  for (const auto& layer_properties : graphics.vk_supported_layers_) {
    if (strcmp(layer_name.c_str(), layer_properties.layerName) == 0) {
      return true;
    }
  }
  return false;
}
