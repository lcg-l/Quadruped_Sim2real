#include <array>

#include <gtest/gtest.h>

#include "quadruped_policy/observation_builder.h"
#include "quadruped_policy/observation_history.h"

namespace quadruped_policy
{
namespace
{

ObservationInput goldenInput()
{
    ObservationInput input{};
    input.base_angular_velocity = {1.25F, -2.5F, 3.75F};
    input.projected_gravity = {0.125F, -0.25F, -0.9682458F};
    input.command = {0.25F, -0.5F, 0.125F};
    input.joint_position = {
        0.11F, 0.72F, -1.53F,
        -0.24F, 1.04F, -1.76F,
        0.37F, 0.58F, -2.01F,
        -0.49F, 1.23F, -1.29F,
    };
    input.joint_velocity = {
        1.1F, -1.2F, 1.3F, -1.4F, 1.5F, -1.6F,
        1.7F, -1.8F, 1.9F, -2.0F, 2.1F, -2.2F,
    };
    input.last_action = {
        0.01F, -0.02F, 0.03F, -0.04F, 0.05F, -0.06F,
        0.07F, -0.08F, 0.09F, -0.10F, 0.11F, -0.12F,
    };
    input.policy_time = 0.15;  // exactly one quarter of the 0.6 s period
    return input;
}

ObservationFrame expectedGoldenFrame()
{
    // Keep this literal independent from ObservationBuilder's implementation;
    // it is the wire-level actor contract used to catch reordering or hidden
    // deployment-side scaling.
    return ObservationFrame{
        1.25F, -2.5F, 3.75F,
        0.125F, -0.25F, -0.9682458F,
        0.25F, -0.5F, 0.125F,
        1.0F, 0.0F,
        0.11F, -0.18F, 0.27F,
        -0.24F, 0.14F, 0.04F,
        0.37F, -0.32F, -0.21F,
        -0.49F, 0.33F, 0.51F,
        1.1F, -1.2F, 1.3F, -1.4F, 1.5F, -1.6F,
        1.7F, -1.8F, 1.9F, -2.0F, 2.1F, -2.2F,
        0.01F, -0.02F, 0.03F, -0.04F, 0.05F, -0.06F,
        0.07F, -0.08F, 0.09F, -0.10F, 0.11F, -0.12F,
    };
}

TEST(ObservationGoldenTest, MatchesEverySingleFrameWireElement)
{
    const ObservationFrame actual = ObservationBuilder().build(goldenInput());
    const ObservationFrame expected = expectedGoldenFrame();

    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t index = 0U; index < actual.size(); ++index) {
        if ((index >= 9U && index < 11U) ||
            (index >= 11U && index < 23U)) {
            // Joint-relative values include a floating-point subtraction;
            // phase values likewise come from transcendental functions.
            EXPECT_NEAR(actual[index], expected[index], 1.0e-6F)
                << "computed observation index " << index;
        } else {
            EXPECT_FLOAT_EQ(actual[index], expected[index])
                << "observation index " << index;
        }
    }
}

TEST(ObservationGoldenTest, FlattensSixFramesCurrentFirstElementByElement)
{
    ObservationHistory history;
    std::array<ObservationFrame, kHistoryLength> chronological{};
    for (std::size_t frame_index = 0U; frame_index < kHistoryLength;
         ++frame_index) {
        for (std::size_t element = 0U; element < kSingleObservationSize;
             ++element) {
            chronological[frame_index][element] =
                static_cast<float>(100U * frame_index + element);
        }
    }

    history.reset(chronological[0]);
    for (std::size_t frame_index = 1U; frame_index < kHistoryLength;
         ++frame_index) {
        history.push(chronological[frame_index]);
    }

    const PolicyInput actual = history.currentFirst();
    ASSERT_EQ(actual.size(), kPolicyInputSize);
    for (std::size_t history_index = 0U; history_index < kHistoryLength;
         ++history_index) {
        const std::size_t chronological_index =
            kHistoryLength - 1U - history_index;
        for (std::size_t element = 0U; element < kSingleObservationSize;
             ++element) {
            const std::size_t flat_index =
                history_index * kSingleObservationSize + element;
            EXPECT_FLOAT_EQ(
                actual[flat_index],
                chronological[chronological_index][element])
                << "history index " << history_index << ", element "
                << element;
        }
    }
}

}  // namespace
}  // namespace quadruped_policy
