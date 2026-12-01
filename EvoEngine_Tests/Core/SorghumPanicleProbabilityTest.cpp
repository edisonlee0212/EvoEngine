#include "EvoEngine_SDK_PCH.hpp"

#ifdef min
#  undef min
#endif
#ifdef max
#  undef max
#endif

#include <gtest/gtest.h>

#include "Application.hpp"
#include "ApplicationContext.hpp"
#include "ApplicationInitializationSettings.hpp"
#include "LSystemSerializationAdapters.hpp"
#include "SorghumGrowthModel.hpp"

using namespace evo_engine;
using namespace l_system_package;

namespace {
struct SorghumPanicleProbabilityTest : testing::Test {
  Application app;
  ApplicationContextScope scope{app};

  void SetUp() override {
    ApplicationInitializationSettings settings;
    settings.allow_empty_project = true;
    settings.load_default_resources = false;
    settings.load_project_assets = false;
    settings.load_project_start_scene = false;
    settings.enable_runtime_packages = false;
    app.Initialize(settings);
  }
};
}  // namespace

TEST_F(SorghumPanicleProbabilityTest, EndpointsAndDisableOverride) {
  SorghumLSDescriptor descriptor;
  EXPECT_FLOAT_EQ(descriptor.panicle_probability, 1.0f);
  for (const unsigned seed : {0u, 7101u, 7212u, 7370u}) {
    for (const bool enabled : {false, true}) {
      descriptor.enable_panicle = enabled;
      for (const float probability : {0.0f, 0.5f, 1.0f}) {
        descriptor.panicle_probability = probability;
        std::mt19937 rng(seed);
        const auto sampled = descriptor.Sample(rng);
        if (!enabled || probability == 0.0f)
          EXPECT_FALSE(sampled.enable_panicle);
        else if (probability == 1.0f)
          EXPECT_TRUE(sampled.enable_panicle);
      }
    }
  }
}

TEST_F(SorghumPanicleProbabilityTest, SeededProbabilityPreservesOtherTraitsAndRandomStream) {
  SorghumLSDescriptor descriptor;
  descriptor.enable_panicle = true;
  int half_enabled = 0;
  for (unsigned seed = 7101; seed < 8125; ++seed) {
    descriptor.panicle_probability = 1.0f;
    std::mt19937 reference_rng(seed);
    const auto reference = descriptor.Sample(reference_rng);
    bool previous = false;
    for (const float probability : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
      descriptor.panicle_probability = probability;
      std::mt19937 rng(seed), repeated_rng(seed);
      const auto sampled = descriptor.Sample(rng);
      EXPECT_EQ(sampled.enable_panicle, descriptor.Sample(repeated_rng).enable_panicle);
      EXPECT_EQ(rng, reference_rng);
      EXPECT_EQ(sampled.total_phytomer_count, reference.total_phytomer_count);
      EXPECT_EQ(sampled.tiller_origin_ranks, reference.tiller_origin_ranks);
      EXPECT_FLOAT_EQ(sampled.main_culm_lean_angle, reference.main_culm_lean_angle);
      EXPECT_FLOAT_EQ(sampled.panicle_rachis_length_m, reference.panicle_rachis_length_m);
      EXPECT_FLOAT_EQ(sampled.maturity_gdd, reference.maturity_gdd);
      EXPECT_FALSE(previous && !sampled.enable_panicle);
      previous = sampled.enable_panicle;
      if (probability == 0.5f && sampled.enable_panicle)
        ++half_enabled;
    }
  }
  EXPECT_GT(half_enabled, 440);
  EXPECT_LT(half_enabled, 584);
  RecordProperty("panicles_at_probability_half_out_of_1024", half_enabled);
}

TEST_F(SorghumPanicleProbabilityTest, AdultGraphMatchesPerPlantDecision) {
  SorghumLSDescriptor descriptor;
  descriptor.enable_panicle = true;
  descriptor.panicle_probability = 0.5f;
  descriptor.total_phytomer_count = {5.0f};
  descriptor.tiller_count = {0.0f};
  descriptor.tiller_count_min = 0;
  descriptor.tiller_count_max = 0;
  int enabled_count = 0;
  for (unsigned seed = 7101; seed < 7133; ++seed) {
    SorghumGrowthModel model, repeat;
    model.Initialize(descriptor, seed);
    repeat.Initialize(descriptor, seed);
    EXPECT_EQ(model.sampled.enable_panicle, repeat.sampled.enable_panicle);
    descriptor.panicle_probability = 1.0f;
    SorghumGrowthModel full;
    full.Initialize(descriptor, seed);
    descriptor.panicle_probability = 0.5f;
    EXPECT_FLOAT_EQ(model.initial_leaf_azimuth_degrees, full.initial_leaf_azimuth_degrees);
    EXPECT_EQ(model.graph.data.main_internode_target_lengths, full.graph.data.main_internode_target_lengths);
    model.GrowToGDD(1500.0f, 0u);
    model.FinalizeSnapshotMorphology();
    int rachises = 0;
    int spikelets = 0;
    for (const auto handle : model.graph.PeekSortedNodeList()) {
      const auto& node = model.graph.PeekNode(handle);
      rachises += node.data.Is<SorghumPanicleRachis>() ? 1 : 0;
      spikelets += node.data.Is<SorghumPanicleSpikelet>() ? 1 : 0;
    }
    EXPECT_EQ(rachises, model.sampled.enable_panicle ? 1 : 0);
    EXPECT_EQ(spikelets > 0, model.sampled.enable_panicle);
    enabled_count += model.sampled.enable_panicle ? 1 : 0;
  }
  EXPECT_GT(enabled_count, 0);
  EXPECT_LT(enabled_count, 32);
}

TEST_F(SorghumPanicleProbabilityTest, SerializationClampingAndLegacyDefault) {
  SorghumLSDescriptor source, restored;
  source.panicle_probability = 0.5f;
  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  SerializeSorghumLSDescriptor(emitter, source);
  emitter << YAML::EndMap;
  auto yaml = YAML::Load(emitter.c_str());
  DeserializeSorghumLSDescriptor(yaml, restored);
  EXPECT_FLOAT_EQ(restored.panicle_probability, 0.5f);
  yaml["panicle_probability"] = -0.5f;
  DeserializeSorghumLSDescriptor(yaml, restored);
  EXPECT_FLOAT_EQ(restored.panicle_probability, 0.0f);
  yaml["panicle_probability"] = 1.5f;
  DeserializeSorghumLSDescriptor(yaml, restored);
  EXPECT_FLOAT_EQ(restored.panicle_probability, 1.0f);
  yaml["panicle_probability"] = std::numeric_limits<float>::quiet_NaN();
  DeserializeSorghumLSDescriptor(yaml, restored);
  EXPECT_FLOAT_EQ(restored.panicle_probability, 1.0f);
  restored.panicle_probability = 0.5f;
  yaml.remove("panicle_probability");
  DeserializeSorghumLSDescriptor(yaml, restored);
  EXPECT_FLOAT_EQ(restored.panicle_probability, 1.0f);
}
