
#include <espnow_protocol.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "command_shaper/plant_command_shaper.hpp"
#include "diagnostics_logger/diagnostics_logger.hpp"
#include "navigation/config.hpp"
#include "navigation/rl_policy_navigation.hpp"
#include "rl_policy/bundle_writer.hpp"
#include "rl_policy/runtimes/rtneural_runtime.hpp"
#include "robot_filter/config.hpp"
#include "time/manual_clock.hpp"
#include "transform_utils.hpp"
#include "transmitter/config.hpp"

namespace auto_battlebot {
namespace {

using rl_policy::PolicyBundleError;

constexpr int kOurSpeed = 0;
constexpr int kOurYawRate = 1;
constexpr int kOpponentX = 38;
constexpr double kHoleCenterXM = 0.25;
constexpr double kHoleHardRadiusM = 0.2;
constexpr double kRimGapM = kHoleCenterXM - kHoleHardRadiusM;
constexpr double kFacingAwayYaw = M_PI;
constexpr int kPolicyPeriodTicks = 5;
constexpr double kTheirRobot1X = 1.0;
constexpr double kTheirRobot2X = -0.5;

double expected_linear_output(double gain, double value, double scale) {
    return std::tanh(gain * value / scale);
}

JigPlantParams test_plant() {
    JigPlantParams plant;
    plant.k_fwd = 4.9;
    plant.k_rev = 4.4;
    plant.k_ang = 31.7;
    return plant;
}

StickCommand to_sticks(const VelocityCommand &command) {
    return plant_body_velocity_to_stick(command, test_plant());
}

RlPolicyNavigationConfiguration config_for(const std::filesystem::path &bundle,
                                           bool has_opponent_filter = true) {
    RlPolicyNavigationConfiguration config;
    config.plant = test_plant();
    config.policy.bundle = bundle.string();
    config.has_opponent_filter = has_opponent_filter;
    config.opponent_filter_source = "the test";
    return config;
}

std::unique_ptr<RlPolicyNavigation> make_nav(const RlPolicyNavigationConfiguration &config) {
    return std::make_unique<RlPolicyNavigation>(config, std::make_shared<ManualClock>());
}

RobotDescription robot_at(FrameId frame_id, double x, double y, double yaw = 0.0) {
    RobotDescription robot;
    robot.frame_id = frame_id;
    robot.group = frame_id == FrameId::OUR_ROBOT_1 ? Group::OURS : Group::THEIRS;
    robot.pose = pose2d_to_pose(Pose2D{x, y, yaw});
    return robot;
}

RobotDescriptionsStamped robots_of(std::vector<RobotDescription> descriptions) {
    RobotDescriptionsStamped robots;
    robots.descriptions = std::move(descriptions);
    return robots;
}

FieldDescription field() {
    FieldDescription field;
    field.size.size = Size{2.4, 2.4, 0.0};
    return field;
}

template <typename Error>
std::string start_error(const RlPolicyNavigationConfiguration &config) {
    auto nav = make_nav(config);
    try {
        nav->initialize();
    } catch (const Error &e) {
        return e.what();
    }
    return "";
}

TEST(RlPolicyNavigationTest, NoRobotCommandsZeroAndLogsIt) {
    auto nav = make_nav(config_for(rl_test::constant_bundle()));
    ASSERT_TRUE(nav->initialize());
    auto logger = DiagnosticsLogger::get_logger("rl_policy_nav");
    logger->clear();

    const VelocityCommand command = nav->update(robots_of({}), field(), TargetSelection{});
    EXPECT_EQ(command.forward_mps, 0.0);
    EXPECT_EQ(command.lateral_mps, 0.0);
    EXPECT_EQ(command.yaw_rate_radps, 0.0);
    bool logged = false;
    for (const auto &snapshot : logger->get_snapshots()) {
        logged =
            logged || (snapshot.subsection == "no_robot" && !snapshot.is_repeat_of_earlier_message);
    }
    EXPECT_TRUE(logged);
    EXPECT_FALSE(nav->get_last_visualization().path.has_value());
}

TEST(RlPolicyNavigationTest, AReturningRobotStepsThePolicyOnTheSameTick) {
    auto nav = make_nav(config_for(rl_test::constant_bundle()));
    ASSERT_TRUE(nav->initialize());

    const RobotDescription ours = robot_at(FrameId::OUR_ROBOT_1, 0.0, 0.0);
    EXPECT_EQ(nav->update(robots_of({}), field(), TargetSelection{}).forward_mps, 0.0);

    const VelocityCommand resumed = nav->update(robots_of({ours}), field(), TargetSelection{});
    EXPECT_DOUBLE_EQ(to_sticks(resumed).forward, 0.3);
    EXPECT_DOUBLE_EQ(to_sticks(resumed).yaw, -0.1);
}

TEST(RlPolicyNavigationTest, PolicyDiagnosticsCarryOurStateForTheLockstepEkfFit) {
    auto nav = make_nav(config_for(rl_test::constant_bundle()));
    ASSERT_TRUE(nav->initialize());
    auto logger = DiagnosticsLogger::get_logger("rl_policy_nav");
    logger->clear();

    RobotDescription ours = robot_at(FrameId::OUR_ROBOT_1, 0.5, -0.25, 0.0);
    ours.velocity.vx_mps = 0.4;
    ours.velocity.omega_radps = 1.5;
    ours.last_measurement = LastMeasurement{0.02, false};
    nav->update(robots_of({ours}), field(), TargetSelection{});

    const DiagnosticStatusSnapshot *policy = nullptr;
    const auto snapshots = logger->get_snapshots();
    for (const auto &snapshot : snapshots) {
        if (snapshot.subsection == "policy") policy = &snapshot;
    }
    ASSERT_NE(policy, nullptr);
    const auto value = [&](const std::string &key) {
        const auto it = policy->values.find(key);
        EXPECT_NE(it, policy->values.end()) << key;
        return it == policy->values.end() ? 0.0 : std::get<double>(it->second);
    };
    EXPECT_DOUBLE_EQ(value("our_x"), 0.5);
    EXPECT_DOUBLE_EQ(value("our_y"), -0.25);
    EXPECT_DOUBLE_EQ(value("our_yaw"), 0.0);
    EXPECT_DOUBLE_EQ(value("our_speed"), 0.4);
    EXPECT_DOUBLE_EQ(value("our_yaw_rate"), 1.5);
    EXPECT_DOUBLE_EQ(value("our_measurement_age_s"), 0.02);
}

TEST(RlPolicyNavigationTest, RefusesAFilterWithNoOpponentFilter) {
    const std::string error =
        start_error<ConfigValidationError>(config_for(rl_test::constant_bundle(), false));
    EXPECT_NE(error.find("type = 'KalmanMotionEstimator'"), std::string::npos) << error;
    EXPECT_NE(error.find("found the test"), std::string::npos) << error;
}

TEST(RlPolicyNavigationTest, AFailedSelftestRefusesToStart) {
    const auto bundle = rl_test::write_linear_bundle("nav_selftest_fail", 1, 138, 0.5, 0.01);
    const std::string error = start_error<PolicyBundleError>(config_for(bundle));
    EXPECT_NE(error.find("self-test failed"), std::string::npos) << error;
}

TEST(RlPolicyNavigationTest, RefusesASpecVersionWithNoBuilder) {
    const auto spec0_unit_test_bundle = rl_test::tiny_mlp_bundle();
    const std::string error = start_error<PolicyBundleError>(config_for(spec0_unit_test_bundle));
    EXPECT_NE(error.find("obs_spec_version 0 has no observation builder"), std::string::npos)
        << error;
}

TEST(RlPolicyNavigationTest, RefusesANetworkInputTheBuilderDoesNotMake) {
    const auto renamed =
        rl_test::write_linear_bundle("nav_input_name", 1, 138, 0.5, 0.0, "obs.other");
    const std::string name_error = start_error<PolicyBundleError>(config_for(renamed));
    EXPECT_NE(name_error.find("the network reads obs.other [138] but the obs_spec_version 1 "
                              "builder makes obs.vector [138]"),
              std::string::npos)
        << name_error;

    const auto resized = rl_test::write_linear_bundle("nav_input_shape", 1, 137);
    const std::string shape_error = start_error<PolicyBundleError>(config_for(resized));
    EXPECT_NE(shape_error.find("the network reads obs.vector [137]"), std::string::npos)
        << shape_error;
}

TEST(RlPolicyNavigationTest, AMissingBundleRefusesToStart) {
    const std::string error =
        start_error<PolicyBundleError>(config_for("/nonexistent/rl_nav_bundle"));
    EXPECT_NE(error.find("no manifest.toml"), std::string::npos) << error;
}

TEST(RlPolicyNavigationTest, ConstantPolicyDrivesItsActionUnedited) {
    auto nav = make_nav(config_for(rl_test::constant_bundle()));
    nav->initialize();
    TargetSelection target;
    target.pose = Pose2D{1.0, 0.5, 0.0};
    const VelocityCommand command =
        nav->update(robots_of({robot_at(FrameId::OUR_ROBOT_1, -0.2, 0.1)}), field(), target);
    EXPECT_DOUBLE_EQ(to_sticks(command).forward, 0.3);
    EXPECT_DOUBLE_EQ(to_sticks(command).lateral, 0.0);
    EXPECT_DOUBLE_EQ(to_sticks(command).yaw, -0.1);

    const auto &viz = nav->get_last_visualization();
    ASSERT_TRUE(viz.path.has_value());
    EXPECT_DOUBLE_EQ(viz.path->our_x, -0.2);
    EXPECT_DOUBLE_EQ(viz.path->our_y, 0.1);
    EXPECT_DOUBLE_EQ(viz.path->target_x, 1.0);
    EXPECT_DOUBLE_EQ(viz.path->target_y, 0.5);
    EXPECT_DOUBLE_EQ(to_sticks(viz.command).forward, 0.3);
}

TEST(RlPolicyNavigationTest, ThePlantScaledActionShapesBackToThePolicyActionExactly) {
    auto nav = make_nav(config_for(rl_test::constant_bundle()));
    nav->initialize();
    const VelocityCommand command =
        nav->update(robots_of({robot_at(FrameId::OUR_ROBOT_1, -0.2, 0.1)}), field(), {});
    EXPECT_DOUBLE_EQ(command.forward_mps, 0.3 * test_plant().k_fwd);
    EXPECT_DOUBLE_EQ(command.yaw_rate_radps, -0.1 * test_plant().k_ang);

    const StickCommand shaped = PlantCommandShaper(test_plant(), 1.0).shape(command);
    EXPECT_NEAR(shaped.forward, 0.3, 1e-15);
    EXPECT_NEAR(shaped.yaw, -0.1, 1e-15);
}

TEST(RlPolicyNavigationTest, ANegativeActionScalesByTheReverseGain) {
    const auto bundle = rl_test::write_linear_bundle("nav_reverse", 1, 138, 0.5, 0.0, "obs.vector",
                                                     kOurSpeed, kOurYawRate);
    auto nav = make_nav(config_for(bundle));
    nav->initialize();
    RobotDescription our = robot_at(FrameId::OUR_ROBOT_1, 0.0, 0.0);
    our.velocity = Velocity2D{-1.0, 0.0, 0.0};
    const VelocityCommand command = nav->update(robots_of({our}), field(), TargetSelection{});
    const double action = expected_linear_output(0.5, -1.0, 2.5);
    ASSERT_LT(action, 0.0);
    EXPECT_NEAR(command.forward_mps, action * test_plant().k_rev, 1e-6);
    EXPECT_NEAR(PlantCommandShaper(test_plant(), 1.0).shape(command).forward, action, 1e-6);
}

TEST(RlPolicyNavigationTest, TheHazardBarrierClipsDrivingTowardAHole) {
    RlPolicyNavigationConfiguration config = config_for(rl_test::constant_bundle());
    config.hazard_barrier_enable = true;
    JigPlantParams plant = test_plant();
    plant.tau_lin_d = 0.2;
    plant.delay_s = 0.05;
    config.apply_plant(PlantConfiguration{plant, {}});
    auto nav = make_nav(config);
    nav->initialize();

    FieldDescription with_hole = field();
    FieldHazard hole;
    hole.center = Pose2D{kHoleCenterXM, 0.0, 0.0};
    hole.hard_radius = kHoleHardRadiusM;
    with_hole.hazards.push_back(hole);

    const VelocityCommand toward =
        nav->update(robots_of({robot_at(FrameId::OUR_ROBOT_1, 0.0, 0.0)}), with_hole, {});
    EXPECT_LT(to_sticks(toward).forward, 0.3)
        << kRimGapM << " m rim gap is too short to stop from 0.3 of 4.9 m/s";
    EXPECT_DOUBLE_EQ(to_sticks(toward).yaw, -0.1);

    const VelocityCommand away = nav->update(
        robots_of({robot_at(FrameId::OUR_ROBOT_1, 0.0, 0.0, kFacingAwayYaw)}), with_hole, {});
    EXPECT_DOUBLE_EQ(to_sticks(away).forward, 0.3);
}

std::filesystem::path write_gru_bundle(const std::string &name) {
    constexpr int kObsSize = 138;
    const auto dir = rl_test::fresh_dir(name);
    std::ostringstream kernel;
    kernel << "[";
    for (int i = 0; i < kObsSize; ++i) {
        kernel << (i > 0 ? ", " : "")
               << (i == kOurSpeed ? "[0.5, -0.4, 0.3, 0.2, 0.6, -0.7]" : "[0, 0, 0, 0, 0, 0]");
    }
    kernel << "]";
    rl_test::write_text(
        dir / "actor.rtneural.json",
        R"({"in_shape": [null, null, 138], "layers": [{"type": "gru", "activation": "", )"
        R"("shape": [null, null, 2], "weights": [)" +
            kernel.str() +
            R"(, [[0.7, 0.2, -0.6, 0.4, -0.3, 0.5], [0.1, -0.9, 0.3, 0.6, 0.2, -0.4]],)"
            R"([[0.05, -0.05, 0.1, 0.0, 0.02, -0.03], [0.0, 0.04, -0.02, 0.01, 0.0, 0.06]]]},)"
            R"({"type": "dense", "activation": "", "shape": [null, null, 2], "weights": [)"
            R"([[1.2, -0.8], [0.6, 1.1]], [0.1, -0.2]]}]})");

    rl_policy::RtNeuralRuntime runtime;
    rl_policy::NetworkSpec spec;
    spec.name = "actor";
    spec.file = dir / "actor.rtneural.json";
    spec.inputs = {rl_policy::TensorSpec{"obs.vector", {kObsSize}}};
    spec.outputs = {rl_policy::TensorSpec{"action", {2}}};
    runtime.load(spec);
    std::vector<float> observations(2 * kObsSize, 0.0f);
    observations[kOurSpeed] = 0.8f;
    observations[kObsSize + kOurSpeed] = -0.5f;
    std::vector<float> actions;
    for (int p = 0; p < 2; ++p) {
        runtime.reset();
        std::copy(observations.begin() + p * kObsSize, observations.begin() + (p + 1) * kObsSize,
                  runtime.inputs()[0].values().begin());
        runtime.run();
        for (float raw : runtime.outputs()[0].values()) actions.push_back(std::tanh(raw));
    }
    rl_test::write_selftest(dir / "selftest.bin", 2, kObsSize, 2, observations, actions);
    rl_test::write_text(dir / "manifest.toml",
                        rl_test::network_manifest(1, kObsSize, "obs.vector", 1));
    return dir;
}

TEST(RlPolicyNavigationTest, TargetChangeResetsPolicy) {
    auto nav = make_nav(config_for(write_gru_bundle("nav_gru")));
    nav->initialize();
    const auto tick = [&](FrameId opponent) {
        RobotDescription our = robot_at(FrameId::OUR_ROBOT_1, 0.0, 0.0);
        our.velocity = Velocity2D{2.0, 0.0, 0.0};
        return nav->update(robots_of({our, robot_at(opponent, 1.0, 0.0)}), field(),
                           TargetSelection{});
    };
    const VelocityCommand first = tick(FrameId::THEIR_ROBOT_1);
    const VelocityCommand second = tick(FrameId::THEIR_ROBOT_1);
    ASSERT_NE(to_sticks(first).forward, to_sticks(second).forward)
        << "the policy carries no recurrent state";

    const VelocityCommand switched = tick(FrameId::THEIR_ROBOT_2);
    EXPECT_DOUBLE_EQ(to_sticks(switched).forward, to_sticks(first).forward)
        << "the policy kept the previous opponent's hidden state";
}

TEST(RlPolicyNavigationTest, StepsThePolicyEveryPeriodAndHoldsTheActionBetween) {
    const auto bundle = rl_test::write_linear_bundle("nav_schedule", 1, 138, 0.5, 0.0, "obs.vector",
                                                     kOurSpeed, kOurYawRate);
    auto nav = make_nav(config_for(bundle));
    nav->initialize();

    const auto tick = [&](double speed, double yaw_rate) {
        RobotDescription our = robot_at(FrameId::OUR_ROBOT_1, 0.0, 0.0);
        our.velocity = Velocity2D{speed, 0.0, yaw_rate};
        return nav->update(robots_of({our}), field(), TargetSelection{});
    };

    const VelocityCommand first = tick(1.0, 3.0);
    EXPECT_NEAR(to_sticks(first).forward, expected_linear_output(0.5, 1.0, 2.5), 1e-6);
    EXPECT_NEAR(to_sticks(first).yaw, expected_linear_output(0.5, 3.0, 15.0), 1e-6);
    for (int i = 0; i < kPolicyPeriodTicks - 1; ++i) {
        const VelocityCommand held = tick(2.0, -3.0);
        EXPECT_DOUBLE_EQ(to_sticks(held).forward, to_sticks(first).forward) << "tick " << i + 1;
        EXPECT_DOUBLE_EQ(to_sticks(held).yaw, to_sticks(first).yaw) << "tick " << i + 1;
    }
    const VelocityCommand next = tick(2.0, -3.0);
    EXPECT_NEAR(to_sticks(next).forward, expected_linear_output(0.5, 2.0, 2.5), 1e-6);
    EXPECT_NEAR(to_sticks(next).yaw, expected_linear_output(0.5, -3.0, 15.0), 1e-6);
}

double forward_for_mode(BehaviorMode mode) {
    const auto bundle = rl_test::write_linear_bundle("nav_target", 1, 138, 0.5, 0.0, "obs.vector",
                                                     kOpponentX, kOurYawRate);
    const auto robots = robots_of({robot_at(FrameId::OUR_ROBOT_1, 0.0, 0.0),
                                   robot_at(FrameId::THEIR_ROBOT_1, kTheirRobot1X, 0.0),
                                   robot_at(FrameId::THEIR_ROBOT_2, kTheirRobot2X, 0.0)});
    TargetSelection target;
    target.pose = Pose2D{kTheirRobot1X, 0.1, 0.0};
    target.mode = mode;
    auto nav = make_nav(config_for(bundle));
    nav->initialize();
    return to_sticks(nav->update(robots, field(), target)).forward;
}

TEST(RlPolicyNavigationTest, AttackTargetsTheOpponentNearestTheSelection) {
    EXPECT_NEAR(forward_for_mode(BehaviorMode::ATTACK),
                expected_linear_output(0.5, kTheirRobot1X, 2.0), 1e-6);
}

TEST(RlPolicyNavigationTest, RunAwayTargetsTheOpponentNearestUs) {
    EXPECT_NEAR(forward_for_mode(BehaviorMode::RUN_AWAY),
                expected_linear_output(0.5, kTheirRobot2X, 2.0), 1e-6);
}

TEST(RlPolicyNavigationConfigTest, ParsesThePolicyTable) {
    const toml::table table = toml::parse(R"(
type = "RlPolicyNavigation"
[policy]
bundle = "data/models/nav_policies/rl_nav_test"
)");
    ConfigParser parser(table, "navigation");
    auto config = parse_navigation_config(parser);
    auto *rl = dynamic_cast<RlPolicyNavigationConfiguration *>(config.get());
    ASSERT_NE(rl, nullptr);
    EXPECT_EQ(rl->policy.bundle, "data/models/nav_policies/rl_nav_test");

    const toml::table missing = toml::parse("type = \"RlPolicyNavigation\"\n");
    ConfigParser missing_parser(missing, "navigation");
    EXPECT_THROW(parse_navigation_config(missing_parser), ConfigValidationError);
}

TEST(RlPolicyNavigationConfigTest, ReadsTheOpponentFilterFromTheRobotFilter) {
    RobotFrontBackFilterConfiguration front_back;
    front_back.motion_estimator = std::make_shared<KalmanMotionEstimatorConfiguration>();
    RlPolicyNavigationConfiguration config;
    config.apply_robot_filter(front_back);
    EXPECT_TRUE(config.has_opponent_filter);
    EXPECT_NE(config.opponent_filter_source.find("KalmanMotionEstimator"), std::string::npos);

    config.apply_robot_filter(GroundTruthRobotFilterConfiguration{});
    EXPECT_FALSE(config.has_opponent_filter);
    EXPECT_NE(config.opponent_filter_source.find("GroundTruthRobotFilter"), std::string::npos);
}

TEST(RlPolicyNavigationConfigTest, MakeNavigationRunsTheStartupChecks) {
    EXPECT_THROW(make_navigation(config_for(rl_test::constant_bundle(), false),
                                 std::make_shared<ManualClock>()),
                 ConfigValidationError);
    EXPECT_NE(
        make_navigation(config_for(rl_test::constant_bundle()), std::make_shared<ManualClock>()),
        nullptr);
}

}  // namespace
}  // namespace auto_battlebot

namespace auto_battlebot {
namespace {

EspNowTransmitterConfiguration espnow_profile(std::optional<double> slew) {
    EspNowTransmitterConfiguration transmitter;
    transmitter.max_motor_rpm_per_s = slew;
    return transmitter;
}

std::filesystem::path constant_bundle_with_chain(const std::string &name, const std::string &slew) {
    const auto dir = rl_test::copy_bundle(rl_test::constant_bundle(), name);
    const std::string manifest = rl_test::read_text(dir / "manifest.toml");
    rl_test::write_text(dir / "manifest.toml",
                        manifest +
                            "\n[command_chain]\n"
                            "drive_processor = \"DifferentialDriveProcessor\"\n"
                            "max_motor_rpm_per_s = \"" +
                            slew +
                            "\"\n"
                            "protocol_version = \"" +
                            std::to_string(espnow_protocol::PROTOCOL_VERSION) +
                            "\"\n"
                            "transmitter = \"EspNowTransmitter\"\n");
    return dir;
}

std::optional<DiagnosticStatusSnapshot> command_chain_snapshot() {
    std::optional<DiagnosticStatusSnapshot> found;
    for (const auto &snapshot : DiagnosticsLogger::get_logger("rl_policy_nav")->get_snapshots()) {
        if (snapshot.subsection == "command_chain") found = snapshot;
    }
    return found;
}

std::optional<DiagnosticStatusSnapshot> chain_after_one_update(
    const RlPolicyNavigationConfiguration &config) {
    auto nav = make_nav(config);
    EXPECT_TRUE(nav->initialize());
    DiagnosticsLogger::get_logger("rl_policy_nav")->clear();
    nav->update(robots_of({robot_at(FrameId::OUR_ROBOT_1, 0.0, 0.0)}), field(), TargetSelection{});
    return command_chain_snapshot();
}

TEST(RlPolicyNavigationCommandChainTest, MatchingChainLoadsAndReportsBothHashes) {
    RlPolicyNavigationConfiguration config =
        config_for(constant_bundle_with_chain("nav_chain_match", "0"));
    config.apply_transmitter(espnow_profile(std::nullopt));
    const auto snapshot = chain_after_one_update(config);
    ASSERT_TRUE(snapshot);
    EXPECT_EQ(snapshot->level, DiagnosticLevel::OK);
    EXPECT_EQ(snapshot->values.at("bundle_hash"), snapshot->values.at("profile_hash"));
}

TEST(RlPolicyNavigationCommandChainTest, MismatchedSlewBlocksLoadingAndNamesTheKey) {
    RlPolicyNavigationConfiguration config =
        config_for(constant_bundle_with_chain("nav_chain_mismatch", "0"));
    config.apply_transmitter(espnow_profile(2000.0));
    const std::string error = start_error<PolicyBundleError>(config);
    EXPECT_NE(error.find("max_motor_rpm_per_s: bundle 0, profile 2000"), std::string::npos)
        << error;
    EXPECT_EQ(error.find("drive_processor"), std::string::npos) << "only differing keys listed";
}

TEST(RlPolicyNavigationCommandChainTest, BundleWithoutAChainLoadsWithAWarning) {
    RlPolicyNavigationConfiguration config = config_for(rl_test::constant_bundle());
    config.apply_transmitter(espnow_profile(2000.0));
    const auto snapshot = chain_after_one_update(config);
    ASSERT_TRUE(snapshot);
    EXPECT_EQ(snapshot->level, DiagnosticLevel::WARN);
    EXPECT_NE(snapshot->message.find("unchecked"), std::string::npos);
}

TEST(RlPolicyNavigationCommandChainTest, PlaybackTransmitterIsNotChecked) {
    RlPolicyNavigationConfiguration config =
        config_for(constant_bundle_with_chain("nav_chain_playback", "0"));
    config.apply_transmitter(PlaybackTransmitterConfiguration{});
    const auto snapshot = chain_after_one_update(config);
    ASSERT_TRUE(snapshot);
    EXPECT_EQ(snapshot->level, DiagnosticLevel::OK);
    EXPECT_NE(snapshot->message.find("PlaybackTransmitter drives no robot"), std::string::npos);
}

}  // namespace
}  // namespace auto_battlebot
