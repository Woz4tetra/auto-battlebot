#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <optional>
#include <vector>

#include "plant/mrs_buff_mk3_params.hpp"
#include "rl_policy/observations/observation_v1.hpp"
#include "robot_filter/kalman_motion_estimator.hpp"
#include "transform_utils.hpp"

namespace auto_battlebot::rl_policy {
namespace {

constexpr std::array<size_t, 4> kAgeAndStaleIndices = {2, 3, 52, 53};

nlohmann::json load_timeline() {
    std::ifstream stream(std::filesystem::path(__FILE__).parent_path() /
                         "measurement_age_golden.json");
    return nlohmann::json::parse(stream);
}

RobotDescription measurement_of(FrameId frame_id, Label label, Group group, double x, double y) {
    RobotDescription robot;
    robot.frame_id = frame_id;
    robot.label = label;
    robot.group = group;
    robot.pose = pose2d_to_pose(Pose2D{x, y, 0.0});
    robot.size = Size{0.3, 0.3, 0.1};
    return robot;
}

const RobotDescription *find(const std::vector<RobotDescription> &robots, FrameId frame_id) {
    const auto it = std::find_if(robots.begin(), robots.end(), [&](const RobotDescription &robot) {
        return robot.frame_id == frame_id;
    });
    return it == robots.end() ? nullptr : &*it;
}

TEST(MeasurementAgeGoldenTest, EstimatorAndBuilderFeedTheInputsTrainingFed) {
    const nlohmann::json timeline = load_timeline();
    EXPECT_EQ(timeline["our_stale_age_s"].get<double>(), obs_v1::kOurStaleAgeS);
    EXPECT_EQ(timeline["opp_stale_age_s"].get<double>(), obs_v1::kOppStaleAgeS);

    KalmanMotionEstimatorConfiguration config;
    config.plant = mrs_buff_mk3_plant();
    config.max_coast_s = timeline["max_coast_s"];
    KalmanMotionEstimator estimator{config};
    FrameIdAssigner assigner(10.0, 5);
    FieldDescription field;
    field.size.size = Size{4.0, 4.0, 0.0};
    const MotionEstimatorContext estimator_context;
    const TargetSelection target;
    const ActionHistory history{obs_v1::kHistory};

    const auto &frames = timeline["frames"];
    size_t next_frame = 0;
    for (const auto &tick : timeline["ticks"]) {
        const double now = tick["now_s"];
        while (next_frame < frames.size() && frames[next_frame]["deliver_s"].get<double>() <= now) {
            const auto &frame = frames[next_frame++];
            std::vector<RobotDescription> measurements;
            if (frame["our_measured"]) {
                measurements.push_back(measurement_of(FrameId::OUR_ROBOT_1, Label::MR_STABS_MK2,
                                                      Group::OURS, -1.0, 0.0));
            }
            if (frame["opp_measured"]) {
                measurements.push_back(measurement_of(FrameId::THEIR_ROBOT_1, Label::OPPONENT,
                                                      Group::THEIRS, timeline["opp_x_m"],
                                                      frame["opp_y_m"]));
            }
            estimator.update(measurements, frame["stamp_s"], assigner, field, estimator_context);
        }
        estimator.predict(now, CommandFeedback{});
        const std::vector<RobotDescription> robots = *estimator.coast(now);

        const RobotDescription *ours = find(robots, FrameId::OUR_ROBOT_1);
        const RobotDescription *opponent = find(robots, FrameId::THEIR_ROBOT_1);
        ASSERT_NE(ours, nullptr) << now;
        ASSERT_EQ(opponent != nullptr, tick["opp_present"].get<bool>()) << now;

        std::vector<ObservationHazardV1> hazards;
        std::array<double, obs_v1::kSize> observation{};
        build_observation_v1(
            observation_inputs_v1(ObservationContext{*ours, opponent, field, target, history},
                                  hazards),
            observation);
        for (size_t i = 0; i < kAgeAndStaleIndices.size(); ++i) {
            EXPECT_NEAR(observation[kAgeAndStaleIndices[i]], tick["inputs"][i].get<double>(), 1e-9)
                << "t=" << now << " input " << i;
        }
    }
    EXPECT_EQ(next_frame, frames.size());
}

}  // namespace
}  // namespace auto_battlebot::rl_policy
