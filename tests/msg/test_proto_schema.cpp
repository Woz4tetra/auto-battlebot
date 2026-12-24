#include <google/protobuf/descriptor.pb.h>
#include <google/protobuf/util/message_differencer.h>
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "auto_battlebot/msg/calibration/calibration.pb.h"
#include "auto_battlebot/msg/diagnostics.pb.h"
#include "auto_battlebot/msg/link/link.pb.h"
#include "auto_battlebot/msg/recording.pb.h"
#include "foxglove_adapters/camera_info.hpp"
#include "foxglove_adapters/detections.hpp"
#include "msg/proto_schema.hpp"

namespace auto_battlebot {
namespace {

std::string read_hex_fixture(const std::string& name) {
    const auto path =
        std::filesystem::path(__FILE__).parent_path().parent_path() / "fixtures" / "msg" / name;
    std::ifstream file(path);
    std::string hex;
    file >> hex;
    std::string bytes;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        bytes.push_back(static_cast<char>(std::stoi(hex.substr(i, 2), nullptr, 16)));
    }
    return bytes;
}

msg::FrameMeta golden_frame_meta() {
    msg::FrameMeta meta;
    meta.set_image_stamp_ns(1788011445339499712ull);
    meta.set_video_frame_index(42);
    return meta;
}

}  // namespace

TEST(LinkGoldenTest, CommandEncodesTheGoldenBytes) {
    msg::link::Command command;
    command.set_seq(0x01020304);
    command.set_jetson_tx_us(4000000000u);
    command.set_channel_a(-0.25F);
    command.set_channel_b(1.0F);
    EXPECT_EQ(command.SerializeAsString(), read_hex_fixture("link_command.hex"));
}

TEST(LinkGoldenTest, TelemetryReencodesTheGoldenBytes) {
    const std::string golden = read_hex_fixture("link_telemetry.hex");
    msg::link::Telemetry telemetry;
    ASSERT_TRUE(telemetry.ParseFromString(golden));
    EXPECT_EQ(telemetry.SerializeAsString(), golden);
    EXPECT_EQ(telemetry.guard().erpm_crc_errors(), 65535u);
    EXPECT_EQ(telemetry.flip_switch(), -128);
    EXPECT_TRUE(telemetry.has_vbat());
}

TEST(FrameMetaGoldenTest, EncodesTheGoldenBytes) {
    EXPECT_EQ(golden_frame_meta().SerializeAsString(), read_hex_fixture("frame_meta.hex"));
}

TEST(FrameMetaGoldenTest, DecodesTheGoldenBytes) {
    const auto meta =
        foxglove_adapters::decode_frame_meta("protobuf", read_hex_fixture("frame_meta.hex"));
    ASSERT_TRUE(meta.has_value());
    EXPECT_EQ(meta->image_stamp_ns(), 1788011445339499712ull);
    EXPECT_EQ(meta->video_frame_index(), 42);
}

TEST(DetectionsGoldenTest, AdapterEncodesTheGoldenBytes) {
    DetectionsStamped detections;
    detections.header.stamp = 1.5;
    detections.image_width = 1280;
    detections.image_height = 720;
    Detection2D det;
    det.x1 = 10.0;
    det.y1 = 20.0;
    det.x2 = 110.0;
    det.y2 = 120.0;
    det.confidence = 0.9123;
    det.class_id = 1;
    det.label = Label::MR_STABS_MK1;
    det.keypoints.push_back({55.0, 70.0, 0.98});
    detections.detections.push_back(det);
    EXPECT_EQ(foxglove_adapters::to_detections(detections).SerializeAsString(),
              read_hex_fixture("detections.hex"));
}

template <typename Message>
void expect_golden_round_trip(const std::string& name) {
    const std::string golden = read_hex_fixture(name + ".hex");
    ASSERT_FALSE(golden.empty()) << name;
    Message message;
    ASSERT_TRUE(message.ParseFromString(golden)) << name;
    EXPECT_TRUE(message.unknown_fields().empty()) << name;
    EXPECT_EQ(message.SerializeAsString(), golden) << name;
}

TEST(MessageGoldenTest, EveryPythonFixtureRoundTrips) {
    expect_golden_round_trip<msg::AprilTagRobotTags>("apriltag_robot_tags");
    expect_golden_round_trip<msg::Diagnostics>("diagnostics");
    expect_golden_round_trip<msg::calibration::Metadata>("calibration_metadata");
    expect_golden_round_trip<msg::calibration::TransmitterChannels>("transmitter_channels");
    expect_golden_round_trip<msg::calibration::DriveCommand>("drive_command");
}

TEST(ProtoSchemaTest, NamesTheMessageAndUsesProtobufEncoding) {
    const VizSchema schema = proto_schema<msg::FrameMeta>();
    EXPECT_EQ(schema.name, "auto_battlebot.msg.FrameMeta");
    EXPECT_EQ(schema.encoding, "protobuf");
}

TEST(ProtoSchemaTest, MatchesTheDescriptorSetPythonBuilds) {
    google::protobuf::FileDescriptorSet ours;
    ASSERT_TRUE(ours.ParseFromString(proto_schema<msg::FrameMeta>().data));
    google::protobuf::FileDescriptorSet python;
    ASSERT_TRUE(python.ParseFromString(read_hex_fixture("frame_meta.fds.hex")));
    std::string diff;
    google::protobuf::util::MessageDifferencer differencer;
    differencer.ReportDifferencesToString(&diff);
    EXPECT_TRUE(differencer.Compare(python, ours)) << diff;
}

}  // namespace auto_battlebot
