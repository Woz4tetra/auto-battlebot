#include <google/protobuf/json/json.h>
#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <mcap/writer.hpp>
#include <nlohmann/json.hpp>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "auto_battlebot/msg/diagnostics.pb.h"
#include "auto_battlebot/msg/recording.pb.h"
#include "auto_battlebot/msg/status/status.pb.h"
#include "auto_battlebot/msg/telemetry.pb.h"
#include "health/mcap_grader.hpp"

namespace auto_battlebot {
namespace {

using nlohmann::json;

class RecordingWriter {
   public:
    explicit RecordingWriter(const std::filesystem::path &path) {
        const auto status = writer_.open(path.string(), mcap::McapWriterOptions("test"));
        EXPECT_TRUE(status.ok()) << status.message;
    }

    void write(const std::string &topic, double t, const json &payload) {
        write_bytes(topic, "json", t, payload.dump());
    }

    void write_bytes(const std::string &topic, const std::string &encoding, double t,
                     const std::string &text) {
        auto [it, inserted] = channels_.try_emplace(topic, 0);
        if (inserted) {
            mcap::Channel channel(topic, encoding, 0);
            writer_.addChannel(channel);
            it->second = channel.id;
        }
        mcap::Message message;
        message.channelId = it->second;
        message.sequence = sequence_++;
        message.logTime = kStartNs + static_cast<uint64_t>(t * 1e9);
        message.publishTime = message.logTime;
        message.data = reinterpret_cast<const std::byte *>(text.data());
        message.dataSize = text.size();
        const auto status = writer_.write(message);
        EXPECT_TRUE(status.ok()) << status.message;
    }

    void close() { writer_.close(); }

    static constexpr uint64_t kStartNs = 1'790'000'000'000'000'000ULL;

   private:
    mcap::McapWriter writer_;
    std::map<std::string, mcap::ChannelId> channels_;
    uint32_t sequence_ = 0;
};

struct Session {
    std::string transmitter = "OpenTxTransmitter";
    bool crsf_telemetry = true;
    int outside_every = 0;
    double opponent_sigma_m = 0.05;
    std::string sigma_key = "position_sigma_major_axis_m";
    bool resolved_config = true;
    std::optional<int> guard_state;
    std::optional<double> field_init_s;
    std::vector<std::pair<double, double>> frame_gaps;
    bool protobuf_frame_meta = false;
    bool protobuf_status = false;
    bool protobuf_telemetry = false;
    bool protobuf_diagnostics = false;
};

bool in_gap(const Session &session, double t) {
    for (const auto &[from, to] : session.frame_gaps) {
        if (t >= from && t < to) return true;
    }
    return false;
}

json diagnostics(const std::string &subsection, const json &values) {
    return {{subsection, {{"level", 0}, {"message", ""}, {"held", false}, {"values", values}}}};
}

std::string diagnostics_bytes(const json &sections) {
    msg::Diagnostics message;
    for (const auto &[name, section] : sections.items()) {
        auto &out = (*message.mutable_sections())[name];
        out.set_level(msg::DIAGNOSTIC_LEVEL_OK);
        out.set_held(section.at("held"));
        out.set_age_ms(section.value("age_ms", 0.0));
        for (const auto &[key, value] : section.at("values").items()) {
            auto &scalar = (*out.mutable_values())[key];
            if (value.is_number_float()) {
                scalar.set_number(value);
            } else if (value.is_string()) {
                scalar.set_text(value);
            } else {
                scalar.set_integer(value);
            }
        }
    }
    return message.SerializeAsString();
}

json our_heading(double state_yaw, double measured_yaw, double age_ms) {
    return {{"our_heading",
             {{"held", false},
              {"age_ms", age_ms},
              {"values",
               {{"frame_id", "OUR_ROBOT_1"},
                {"state_theta_deg", state_yaw * 180.0 / std::numbers::pi},
                {"measured_yaw_deg", measured_yaw * 180.0 / std::numbers::pi}}}}}};
}

enum class HeadingSource { MEASURED, TRACK_ONLY };

struct Spin {
    bool upside_down = false;
    double gyro_sign = 1.0;
    double measured_sign = 1.0;
    HeadingSource heading = HeadingSource::MEASURED;
    bool protobuf = false;
};

McapGrade grade_spin(const std::string &name, const Spin &spin) {
    constexpr double kPublishDelayS = 0.012;
    constexpr double kSwingRadps = 3.0;
    const auto yaw_at = [](double t) { return std::sin(kSwingRadps * t); };
    const auto path = std::filesystem::temp_directory_path() /
                      ("mcap_grader_" + std::to_string(getpid()) + "_" + name + ".mcap");
    RecordingWriter writer(path);
    for (int i = 0; i <= 10 * 120; ++i) {
        const double t = i / 120.0;
        const double ccw_radps = spin.gyro_sign * kSwingRadps * std::cos(kSwingRadps * t);
        writer.write("/robot/espnow_telemetry", t,
                     {{"yaw_rate", -ccw_radps * 180.0 / std::numbers::pi},
                      {"is_upside_down", spin.upside_down}});
        if (i % 4 == 0) {
            const double fused_yaw = spin.gyro_sign * yaw_at(t);
            const json heading =
                spin.heading == HeadingSource::MEASURED
                    ? our_heading(fused_yaw, spin.measured_sign * yaw_at(t), kPublishDelayS * 1000)
                    : json::object();
            const std::string topic = "/diagnostics/kalman_motion_estimator";
            if (spin.protobuf) {
                writer.write_bytes(topic, "protobuf", t + kPublishDelayS,
                                   diagnostics_bytes(heading));
            } else {
                writer.write(topic, t + kPublishDelayS, heading);
            }
        }
        if (i % 6 == 0) {
            writer.write("/status/tracks", t,
                         {{"robots",
                           {{{"id", "our_robot_1"},
                             {"ours", true},
                             {"x", 0.0},
                             {"y", 0.0},
                             {"yaw", spin.gyro_sign * yaw_at(t)}}}}});
        }
    }
    writer.close();
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(path);
    return grade;
}

std::filesystem::path write_session(const std::string &name, const Session &session) {
    const auto path = std::filesystem::temp_directory_path() /
                      ("mcap_grader_" + std::to_string(getpid()) + "_" + name + ".mcap");
    RecordingWriter writer(path);
    const auto write_status = [&](auto message, const std::string &topic, double t,
                                  const json &value) {
        if (!session.protobuf_status) return writer.write(topic, t, value);
        const auto parsed = google::protobuf::json::JsonStringToMessage(value.dump(), &message);
        ASSERT_TRUE(parsed.ok()) << parsed.message();
        writer.write_bytes(topic, "protobuf", t, message.SerializeAsString());
    };
    const auto write_diagnostics = [&](const std::string &topic, double t, const json &value) {
        if (!session.protobuf_diagnostics) return writer.write(topic, t, value);
        writer.write_bytes(topic, "protobuf", t, diagnostics_bytes(value));
    };
    if (session.resolved_config) {
        write_status(msg::status::ResolvedConfig{}, "/status/config", 0.0,
                     {{"profile", "test"},
                      {"fields",
                       {{{"section", "transmitter"},
                         {"key", "type"},
                         {"value", "'" + session.transmitter + "'"},
                         {"source", "test.toml:1"}}}}});
    }
    int tracks = 0;
    for (int i = 0; i <= 20 * 60; ++i) {
        const double t = i / 60.0;
        const bool initialized = !session.field_init_s || t >= *session.field_init_s;
        if (i % 2 == 0 && !in_gap(session, t)) {
            if (session.protobuf_frame_meta) {
                msg::FrameMeta meta;
                meta.set_video_frame_index(i / 2);
                writer.write_bytes("/camera/frame_meta", "protobuf", t, meta.SerializeAsString());
            } else {
                writer.write("/camera/frame_meta", t, {{"video_frame_index", i / 2}});
            }
            if (initialized) writer.write("/keypoint_detections", t, json::object());
        }
        if (i % 2 == 0) {
            write_status(msg::status::System{}, "/status/system", t,
                         {{"initialized", initialized},
                          {"autonomy_enabled", true},
                          {"autonomy_switch_on", true}});
            json opentx = diagnostics("send", {{"channel_a_val", 0}});
            if (session.crsf_telemetry) {
                opentx.update(diagnostics("link_statistics", {{"up_lq", 100}}));
            }
            if (session.transmitter == "OpenTxTransmitter") {
                write_diagnostics("/diagnostics/opentx_transmitter", t, opentx);
            }
            write_diagnostics("/diagnostics/kalman_motion_estimator", t,
                              diagnostics("opponent_NEUTRAL_ROBOT_1",
                                          {{session.sigma_key, session.opponent_sigma_m}}));
        }
        if (session.transmitter == "EspNowTransmitter") {
            json telemetry = {{"yaw_rate", 0.0},
                              {"espnow_seq", i},
                              {"espnow_age_ms", 5},
                              {"guard_scale", 1.0},
                              {"guard_state", session.guard_state.value_or(1)},
                              {"espnow_active", false},
                              {"is_upside_down", false}};
            if (session.protobuf_telemetry) {
                msg::RobotTelemetry recorded;
                recorded.mutable_robot()->mutable_espnow()->set_espnow_seq(i);
                recorded.mutable_robot()->mutable_espnow()->set_espnow_age_ms(5);
                recorded.mutable_robot()->mutable_guard()->set_guard_scale(1.0F);
                recorded.mutable_robot()->mutable_guard()->set_guard_state(
                    session.guard_state.value_or(1));
                writer.write_bytes("/robot/espnow_telemetry", "protobuf", t,
                                   recorded.SerializeAsString());
            } else {
                writer.write("/robot/espnow_telemetry", t, telemetry);
            }
        }
        if (i % 3 == 0) {
            const bool outside = session.outside_every > 0 && tracks % session.outside_every == 0;
            ++tracks;
            write_status(msg::status::Tracks{}, "/status/tracks", t,
                         {{"field_x", 1.5},
                          {"field_y", 1.5},
                          {"robots",
                           {{{"id", "our_robot_1"},
                             {"ours", true},
                             {"x", outside ? 0.9 : 0.0},
                             {"y", 0.0},
                             {"yaw", 0.0}},
                            {{"id", "neutral_robot_1"},
                             {"ours", false},
                             {"x", 0.5},
                             {"y", 0.5},
                             {"yaw", 0.0}}}}});
        }
    }
    writer.close();
    return path;
}

const PerformanceWarning *find(const McapGrade &grade, PerformanceCheck check) {
    for (const auto &warning : grade.warnings) {
        if (warning.check == check) return &warning;
    }
    return nullptr;
}

bool has_note(const McapGrade &grade, const std::string &text) {
    for (const std::string &note : grade.notes) {
        if (note.find(text) != std::string::npos) return true;
    }
    return false;
}

TEST(McapGraderTest, ProtobufStatusGradesTheSameAsJson) {
    Session session;
    session.outside_every = 3;
    session.field_init_s = 2.0;
    const auto json_path = write_session("status_json", session);
    session.protobuf_status = true;
    const auto proto_path = write_session("status_proto", session);
    McapGrade from_json = grade_mcap(json_path, PerformanceMonitorConfiguration{});
    McapGrade from_proto = grade_mcap(proto_path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(json_path);
    std::filesystem::remove(proto_path);
    from_json.path = from_proto.path;
    EXPECT_FALSE(from_json.warnings.empty());
    EXPECT_EQ(format_grade(from_proto), format_grade(from_json));
}

TEST(McapGraderTest, ProtobufTelemetryGradesTheSameAsJson) {
    Session session;
    session.transmitter = "EspNowTransmitter";
    session.guard_state = kGuardStateTripped;
    const auto json_path = write_session("telemetry_json", session);
    session.protobuf_telemetry = true;
    const auto proto_path = write_session("telemetry_proto", session);
    McapGrade from_json = grade_mcap(json_path, PerformanceMonitorConfiguration{});
    const McapGrade from_proto = grade_mcap(proto_path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(json_path);
    std::filesystem::remove(proto_path);
    from_json.path = from_proto.path;
    EXPECT_NE(find(from_proto, PerformanceCheck::THERMAL_TRIP), nullptr);
    EXPECT_EQ(format_grade(from_proto), format_grade(from_json));
}

TEST(McapGraderTest, ProtobufDiagnosticsGradeTheSameAsJson) {
    Session session;
    session.opponent_sigma_m = 122.0;
    const auto json_path = write_session("diagnostics_json", session);
    session.protobuf_diagnostics = true;
    const auto proto_path = write_session("diagnostics_proto", session);
    McapGrade from_json = grade_mcap(json_path, PerformanceMonitorConfiguration{});
    const McapGrade from_proto = grade_mcap(proto_path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(json_path);
    std::filesystem::remove(proto_path);
    from_json.path = from_proto.path;
    EXPECT_NE(find(from_proto, PerformanceCheck::PHANTOM_TRACK), nullptr);
    EXPECT_EQ(format_grade(from_proto), format_grade(from_json));
}

TEST(McapGraderTest, HealthySessionGradesOk) {
    const auto path = write_session("healthy", Session{});
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(path);
    EXPECT_EQ(grade.transmitter_type, "OpenTxTransmitter");
    EXPECT_NEAR(grade.duration_s, 20.0, 0.01);
    EXPECT_TRUE(grade.warnings.empty()) << format_grade(grade);
    EXPECT_FALSE(grade.red());
}

TEST(McapGraderTest, CrsfSilenceCalibrationAndPhantomAllFireOffline) {
    Session session;
    session.crsf_telemetry = false;
    session.outside_every = 12;
    session.opponent_sigma_m = 122.0;
    const auto path = write_session("broken", session);
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(path);
    const std::string report = format_grade(grade);

    const PerformanceWarning *crsf = find(grade, PerformanceCheck::CRSF_TELEMETRY_LINK);
    ASSERT_NE(crsf, nullptr) << report;
    EXPECT_EQ(crsf->severity, WarningSeverity::RED);
    EXPECT_TRUE(grade.red());

    const PerformanceWarning *calibration = find(grade, PerformanceCheck::CALIBRATION);
    ASSERT_NE(calibration, nullptr) << report;
    EXPECT_NEAR(calibration->values.at("fraction"), 1.0 / 12.0, 0.02);

    const PerformanceWarning *phantom = find(grade, PerformanceCheck::PHANTOM_TRACK);
    ASSERT_NE(phantom, nullptr) << report;
    EXPECT_NE(phantom->message.find("neutral_robot_1"), std::string::npos);
    EXPECT_NE(report.find("verdict: RED"), std::string::npos);
}

TEST(McapGraderTest, PhantomFiresOnTheSigmaKeyRecordedBeforeNovember15) {
    Session session;
    session.transmitter = "EspNowTransmitter";
    session.resolved_config = false;
    session.sigma_key = "position_sigma_m";
    session.opponent_sigma_m = 122.0;
    const auto path = write_session("october_phantom", session);
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(path);
    const PerformanceWarning *phantom = find(grade, PerformanceCheck::PHANTOM_TRACK);
    ASSERT_NE(phantom, nullptr) << format_grade(grade);
    EXPECT_NE(phantom->message.find("neutral_robot_1"), std::string::npos);
    EXPECT_DOUBLE_EQ(phantom->values.at("sigma_m"), 122.0);
}

TEST(McapGraderTest, RedIntervalsAreListedAsJsonInStartOrder) {
    Session session;
    session.transmitter = "EspNowTransmitter";
    session.guard_state = kGuardStateTripped;
    session.outside_every = 3;
    session.frame_gaps = {{5.0, 6.0}, {12.0, 13.0}};
    const auto path = write_session("red_intervals", session);
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(path);
    const json listed = json::parse(format_red_intervals_json(grade));

    EXPECT_EQ(listed.at("path"), path.string());
    EXPECT_EQ(listed.at("red"), true);
    EXPECT_EQ(listed.at("log_start_ns"), RecordingWriter::kStartNs);
    EXPECT_NEAR(listed.at("duration_s"), 20.0, 0.01);
    ASSERT_NE(find(grade, PerformanceCheck::CALIBRATION), nullptr) << "a WARN to leave out";
    std::vector<std::pair<double, double>> camera_spans;
    double previous_start_s = 0.0;
    std::set<std::string> checks;
    for (const json &interval : listed.at("red_intervals")) {
        EXPECT_GE(interval.at("start_s"), previous_start_s);
        previous_start_s = interval.at("start_s");
        EXPECT_FALSE(interval.at("reason").get<std::string>().empty());
        checks.insert(interval.at("check"));
        if (interval.at("check") == "camera_frames_link") {
            camera_spans.emplace_back(interval.at("start_s"), interval.at("end_s"));
        }
    }
    EXPECT_EQ(checks,
              (std::set<std::string>{"camera_frames_link", "perception_link", "thermal_trip"}));
    ASSERT_EQ(camera_spans.size(), 2u);
    EXPECT_NEAR(camera_spans[0].first, 5.5, 0.15);
    EXPECT_NEAR(camera_spans[0].second, 6.0, 0.15);
    EXPECT_NEAR(camera_spans[1].first, 12.5, 0.15);
    EXPECT_NEAR(camera_spans[1].second, 13.0, 0.15);
}

TEST(McapGraderTest, RecordingWithOnlyWarningsListsNoRedInterval) {
    Session session;
    session.outside_every = 3;
    const auto path = write_session("no_red", session);
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(path);
    ASSERT_FALSE(grade.warnings.empty());
    const json listed = json::parse(format_red_intervals_json(grade));
    EXPECT_EQ(listed.at("red"), false);
    EXPECT_TRUE(listed.at("red_intervals").empty());
}

TEST(McapGraderTest, GyroThatAgreesWithTheMeasuredHeadingIsQuiet) {
    for (const bool protobuf : {false, true}) {
        const McapGrade grade = grade_spin("agrees", {.protobuf = protobuf});
        EXPECT_EQ(find(grade, PerformanceCheck::YAW_RATE_DISAGREEMENT), nullptr)
            << format_grade(grade);
        EXPECT_FALSE(has_note(grade, "yaw-rate check did not run")) << format_grade(grade);
    }
}

TEST(McapGraderTest, InvertedRobotWithAnAgreeingGyroIsQuiet) {
    const McapGrade grade = grade_spin("inverted", {.upside_down = true});
    EXPECT_EQ(find(grade, PerformanceCheck::YAW_RATE_DISAGREEMENT), nullptr) << format_grade(grade);
}

TEST(McapGraderTest, ReversedGyroWarnsUprightAndInverted) {
    for (const bool upside_down : {false, true}) {
        const McapGrade grade =
            grade_spin("reversed", {.upside_down = upside_down, .gyro_sign = -1.0});
        EXPECT_NE(find(grade, PerformanceCheck::YAW_RATE_DISAGREEMENT), nullptr)
            << format_grade(grade);
    }
}

TEST(McapGraderTest, TrackThatFollowsTheGyroDoesNotHideAMeasuredDisagreement) {
    const McapGrade grade = grade_spin("contaminated", {.measured_sign = -1.0});
    const PerformanceWarning *warning = find(grade, PerformanceCheck::YAW_RATE_DISAGREEMENT);
    ASSERT_NE(warning, nullptr) << format_grade(grade);
    EXPECT_LT(warning->values.at("correlation"), -0.9);
}

TEST(McapGraderTest, RecordingWithoutAMeasuredHeadingIsNotedNotJudged) {
    const McapGrade grade =
        grade_spin("track_only", {.gyro_sign = -1.0, .heading = HeadingSource::TRACK_ONLY});
    EXPECT_EQ(find(grade, PerformanceCheck::YAW_RATE_DISAGREEMENT), nullptr) << format_grade(grade);
    EXPECT_TRUE(has_note(grade, "yaw-rate check did not run")) << format_grade(grade);
}

TEST(McapGraderTest, ThermalTripInEspNowTelemetryIsRed) {
    Session session;
    session.transmitter = "EspNowTransmitter";
    session.guard_state = kGuardStateTripped;
    const auto path = write_session("tripped", session);
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(path);
    const PerformanceWarning *trip = find(grade, PerformanceCheck::THERMAL_TRIP);
    ASSERT_NE(trip, nullptr) << format_grade(grade);
    EXPECT_EQ(trip->severity, WarningSeverity::RED);
    EXPECT_EQ(find(grade, PerformanceCheck::ESPNOW_LINK), nullptr) << format_grade(grade);
    EXPECT_EQ(find(grade, PerformanceCheck::IMU_LINK), nullptr) << format_grade(grade);
}

TEST(McapGraderTest, CameraSilenceWhileTheFieldInitializesIsRed) {
    Session session;
    session.field_init_s = 5.0;
    session.frame_gaps = {{5.0 - 0.65, 5.0}};
    const auto path = write_session("field_init", session);
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(path);
    const PerformanceWarning *camera = find(grade, PerformanceCheck::CAMERA_FRAMES_LINK);
    ASSERT_NE(camera, nullptr) << format_grade(grade);
    EXPECT_EQ(camera->severity, WarningSeverity::RED);
}

TEST(McapGraderTest, ProtobufFrameMetaGradesTheCameraLikeJson) {
    Session session;
    session.field_init_s = 5.0;
    session.frame_gaps = {{5.0 - 0.65, 5.0}};
    session.protobuf_frame_meta = true;
    const auto path = write_session("field_init_protobuf", session);
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    std::filesystem::remove(path);
    const PerformanceWarning *camera = find(grade, PerformanceCheck::CAMERA_FRAMES_LINK);
    ASSERT_NE(camera, nullptr) << format_grade(grade);
    EXPECT_EQ(camera->severity, WarningSeverity::RED);
}

}  // namespace
}  // namespace auto_battlebot

namespace auto_battlebot {
namespace {

std::filesystem::path saved_recording(const std::string &relative) {
    return std::filesystem::path(__FILE__).parent_path().parent_path().parent_path() / "data" /
           "saved_recordings" / relative;
}

bool has_crsf_warning(const McapGrade &grade) {
    for (const auto &warning : grade.warnings) {
        if (warning.check == PerformanceCheck::CRSF_TELEMETRY_LINK) return true;
    }
    return false;
}

TEST(McapGraderRecordedTest, MayNhrlEdgeTxSessionHasCrsfTelemetry) {
    const auto path =
        saved_recording("NHRL_2026-05-02/auto_battlebot_main_2026-05-02_10-06-02_repaired.mcap");
    if (!std::filesystem::exists(path)) GTEST_SKIP() << "recording not on this machine: " << path;
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    EXPECT_FALSE(has_crsf_warning(grade)) << format_grade(grade);
    EXPECT_GT(grade.link_totals.at("crsf_telemetry"), 500u) << format_grade(grade);
}

TEST(McapGraderRecordedTest, AugustMassdSessionLostCrsfTelemetryWhileDriving) {
    const auto path = saved_recording(
        "MassD_2026-08-29/auto_battlebot_mrs_buff_mk3_massd_ns_jetson_2026-08-29_09-05-11.mcap");
    if (!std::filesystem::exists(path)) GTEST_SKIP() << "recording not on this machine: " << path;
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    EXPECT_TRUE(has_crsf_warning(grade)) << format_grade(grade);
    EXPECT_TRUE(grade.red());
    EXPECT_EQ(grade.link_totals.at("crsf_telemetry"), 0u);
    EXPECT_GT(grade.link_totals.at("transmit"), 1000u) << "the app kept sending throughout";
}

std::filesystem::path october_rl_recording(const std::string &utc_time) {
    return std::filesystem::path(__FILE__).parent_path().parent_path().parent_path() / "data" /
           "recordings" /
           ("auto_battlebot_mr_stabs_mk2_fid_rl_zed_box_2026-10-25_" + utc_time + ".mcap");
}

bool has_warning(const McapGrade &grade, PerformanceCheck check, const std::string &named) {
    for (const auto &warning : grade.warnings) {
        if (warning.check == check && warning.message.find(named) != std::string::npos) return true;
    }
    return false;
}

TEST(McapGraderRecordedTest, OctoberSessionWithOurRobotOutsideTheFieldBoxWarnsCalibration) {
    const auto path = october_rl_recording("22-09-22");
    if (!std::filesystem::exists(path)) GTEST_SKIP() << "recording not on this machine: " << path;
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    EXPECT_TRUE(has_warning(grade, PerformanceCheck::CALIBRATION, "outside the field box"))
        << format_grade(grade);
}

TEST(McapGraderRecordedTest, OctoberSessionWithACoastingNeutralTrackWarnsPhantom) {
    const auto path = october_rl_recording("02-16-22");
    if (!std::filesystem::exists(path)) GTEST_SKIP() << "recording not on this machine: " << path;
    const McapGrade grade = grade_mcap(path, PerformanceMonitorConfiguration{});
    EXPECT_TRUE(has_warning(grade, PerformanceCheck::PHANTOM_TRACK, "neutral_robot_1"))
        << format_grade(grade);
}

}  // namespace
}  // namespace auto_battlebot
