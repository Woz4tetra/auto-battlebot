#include <gtest/gtest.h>

#include <string>

#include "foxglove_adapters/camera_info.hpp"

namespace auto_battlebot {
class CameraCalibrationAdapterTest : public ::testing::Test {
   protected:
    void SetUp() override {
        test_camera_info.header.stamp = 123.456;
        test_camera_info.header.frame_id = FrameId::CAMERA;
        test_camera_info.width = 640;
        test_camera_info.height = 480;
        test_camera_info.intrinsics = cv::Mat::eye(3, 3, CV_64F);
        test_camera_info.intrinsics.at<double>(0, 0) = 500.0;
        test_camera_info.intrinsics.at<double>(1, 1) = 500.0;
        test_camera_info.intrinsics.at<double>(0, 2) = 320.0;
        test_camera_info.intrinsics.at<double>(1, 2) = 240.0;
        test_camera_info.distortion = cv::Mat(5, 1, CV_64F);
        test_camera_info.distortion.at<double>(0) = 0.1;
        test_camera_info.distortion.at<double>(1) = -0.2;
        test_camera_info.distortion.at<double>(2) = 0.01;
        test_camera_info.distortion.at<double>(3) = -0.01;
        test_camera_info.distortion.at<double>(4) = 0.05;
    }

    CameraInfo test_camera_info;
};

template <typename Matrix3x3>
void expect_identity_row_major(const Matrix3x3 &matrix) {
    constexpr int kRowMajorDiagonalStride = 4;
    for (int i = 0; i < 9; ++i) {
        EXPECT_DOUBLE_EQ(matrix[i], (i % kRowMajorDiagonalStride == 0) ? 1.0 : 0.0)
            << "index " << i;
    }
}

TEST_F(CameraCalibrationAdapterTest, BasicConversion) {
    auto calibration = foxglove_adapters::to_camera_calibration(test_camera_info);

    EXPECT_EQ(calibration.height, 480u);
    EXPECT_EQ(calibration.width, 640u);
    EXPECT_EQ(calibration.distortion_model, "plumb_bob");
    EXPECT_EQ(calibration.frame_id, "camera");
    ASSERT_TRUE(calibration.timestamp.has_value());
    EXPECT_EQ(calibration.timestamp->sec, 123u);

    EXPECT_DOUBLE_EQ(calibration.k[0], 500.0);
    EXPECT_DOUBLE_EQ(calibration.k[2], 320.0);
    EXPECT_DOUBLE_EQ(calibration.k[4], 500.0);
    EXPECT_DOUBLE_EQ(calibration.k[5], 240.0);
    EXPECT_DOUBLE_EQ(calibration.k[8], 1.0);

    ASSERT_EQ(calibration.d.size(), 5u);
    EXPECT_DOUBLE_EQ(calibration.d[0], 0.1);
    EXPECT_DOUBLE_EQ(calibration.d[4], 0.05);

    expect_identity_row_major(calibration.r);
    EXPECT_DOUBLE_EQ(calibration.p[0], 500.0);
    EXPECT_DOUBLE_EQ(calibration.p[2], 320.0);
    EXPECT_DOUBLE_EQ(calibration.p[3], 0.0);
    EXPECT_DOUBLE_EQ(calibration.p[6], 240.0);
    EXPECT_DOUBLE_EQ(calibration.p[10], 1.0);
    EXPECT_DOUBLE_EQ(calibration.p[11], 0.0);
}

TEST_F(CameraCalibrationAdapterTest, EmptyDistortion) {
    test_camera_info.distortion = cv::Mat();
    auto calibration = foxglove_adapters::to_camera_calibration(test_camera_info);
    EXPECT_EQ(calibration.d.size(), 0u);
    EXPECT_TRUE(calibration.distortion_model.empty());
}

TEST_F(CameraCalibrationAdapterTest, EncodesToProtobuf) {
    auto calibration = foxglove_adapters::to_camera_calibration(test_camera_info);
    std::vector<uint8_t> buffer(1024);
    size_t encoded = 0;
    ASSERT_EQ(calibration.encode(buffer.data(), buffer.size(), &encoded),
              foxglove::FoxgloveError::Ok);
    EXPECT_GT(encoded, 0u);
}

TEST(FrameMetaTest, CarriesTheFullStampAndOrdinal) {
    FrameIdentity identity;
    identity.image_stamp_ns = 1788011445339499712ull;
    identity.video_frame_index = 42;
    const auto meta = foxglove_adapters::to_frame_meta(identity);
    EXPECT_EQ(meta.image_stamp_ns(), 1788011445339499712ull);
    EXPECT_EQ(meta.video_frame_index(), 42);
}

TEST(FrameMetaTest, NoSvoRecording) {
    FrameIdentity identity;
    identity.image_stamp_ns = 7;
    EXPECT_EQ(foxglove_adapters::to_frame_meta(identity).video_frame_index(), -1);
}

TEST(FrameMetaTest, DecodesTheJsonOlderRecordingsCarry) {
    const auto meta = foxglove_adapters::decode_frame_meta(
        "json", R"({"image_stamp_ns":"1788011445339499712","video_frame_index":42})");
    ASSERT_TRUE(meta.has_value());
    EXPECT_EQ(meta->image_stamp_ns(), 1788011445339499712ull);
    EXPECT_EQ(meta->video_frame_index(), 42);
}

TEST(FrameMetaTest, DecodesJsonWithoutVideo) {
    const auto meta = foxglove_adapters::decode_frame_meta(
        "json", R"({"image_stamp_ns":"7","video_frame_index":-1})");
    ASSERT_TRUE(meta.has_value());
    EXPECT_EQ(meta->video_frame_index(), -1);
}

TEST(FrameMetaTest, JsonMissingAKeyIsRejected) {
    EXPECT_FALSE(foxglove_adapters::decode_frame_meta("json", R"({"video_frame_index":3})"));
}

TEST(FrameMetaTest, DecodesProtobuf) {
    FrameIdentity identity;
    identity.image_stamp_ns = 1788011445339499712ull;
    identity.video_frame_index = 42;
    const std::string bytes = foxglove_adapters::to_frame_meta(identity).SerializeAsString();
    const auto meta = foxglove_adapters::decode_frame_meta("protobuf", bytes);
    ASSERT_TRUE(meta.has_value());
    EXPECT_EQ(meta->image_stamp_ns(), 1788011445339499712ull);
    EXPECT_EQ(meta->video_frame_index(), 42);
}

TEST(FrameMetaTest, UnknownEncodingIsRejected) {
    EXPECT_FALSE(foxglove_adapters::decode_frame_meta("cbor", "\x08\x01"));
}

}  // namespace auto_battlebot
