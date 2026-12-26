#ifdef BUILD_WITH_ZED
#include <gtest/gtest.h>

#include <algorithm>
#include <memory>

#include "field_filter/point_cloud_field_filter.hpp"

namespace auto_battlebot {
namespace {

constexpr int kImageWidth = 320;
constexpr int kImageHeight = 240;
constexpr double kFocalPx = 160.0;
constexpr float kPlaneDepthM = 2.0f;

std::shared_ptr<FieldDescriptionWithInlierPoints> fit_flat_field(
    const PointCloudFieldFilterConfiguration &config, double width_m, double height_m) {
    CameraData camera_data;
    camera_data.depth.header.stamp = 1.0;
    camera_data.depth.image =
        cv::Mat(kImageHeight, kImageWidth, CV_32FC1, cv::Scalar(kPlaneDepthM));
    camera_data.camera_info.intrinsics =
        (cv::Mat_<double>(3, 3) << kFocalPx, 0.0, kImageWidth / 2.0, 0.0, kFocalPx,
         kImageHeight / 2.0, 0.0, 0.0, 1.0);

    const int width_px = static_cast<int>(width_m * kFocalPx / kPlaneDepthM);
    const int height_px = static_cast<int>(height_m * kFocalPx / kPlaneDepthM);
    MaskStamped field_mask;
    field_mask.mask.mask = cv::Mat::zeros(kImageHeight, kImageWidth, CV_8UC1);
    field_mask.mask.mask(cv::Rect((kImageWidth - width_px) / 2, (kImageHeight - height_px) / 2,
                                  width_px, height_px)) = 1;

    PointCloudFieldFilter filter(config);
    return filter.compute_field(camera_data, field_mask);
}

class PointCloudFieldFilterTest : public ::testing::Test {
   protected:
    void SetUp() override {
        if (!DiagnosticsLogger::is_initialized()) DiagnosticsLogger::initialize({});
    }
};

}  // namespace

TEST_F(PointCloudFieldFilterTest, LocksOntoAFullSizeField) {
    const auto field = fit_flat_field({}, 2.3, 2.1);
    EXPECT_EQ(field->header.frame_id, FrameId::CAMERA_WORLD);
    EXPECT_NEAR(std::max(field->size.size.x, field->size.size.y), 2.3, 0.05);
    EXPECT_NEAR(std::min(field->size.size.x, field->size.size.y), 2.1, 0.05);
}

TEST_F(PointCloudFieldFilterTest, LocksOntoTheBasementField) {
    EXPECT_EQ(fit_flat_field({}, 1.52, 1.36)->header.frame_id, FrameId::CAMERA_WORLD);
}

TEST_F(PointCloudFieldFilterTest, RejectsAFieldWithBothSidesTooShort) {
    EXPECT_EQ(fit_flat_field({}, 1.10, 0.76)->header.frame_id, FrameId::EMPTY);
}

TEST_F(PointCloudFieldFilterTest, RejectsAFieldWithOneSideTooShort) {
    EXPECT_EQ(fit_flat_field({}, 2.35, 0.82)->header.frame_id, FrameId::EMPTY);
}

TEST_F(PointCloudFieldFilterTest, AZeroMinimumAcceptsAnySurface) {
    PointCloudFieldFilterConfiguration config;
    config.min_field_side_m = 0.0;
    EXPECT_EQ(fit_flat_field(config, 0.5, 0.4)->header.frame_id, FrameId::CAMERA_WORLD);
}

TEST(PlaneNormalFromCoefficients, SignIsConsistentForBothRansacOrientations) {
    const Eigen::Vector3f toward_camera = plane_normal_from_coefficients({0.0f, 0.0f, -2.0f, 1.0f});
    const Eigen::Vector3f away_from_camera =
        plane_normal_from_coefficients({0.0f, 0.0f, 2.0f, 1.0f});
    EXPECT_FLOAT_EQ(toward_camera.z(), 1.0f);
    EXPECT_FLOAT_EQ(away_from_camera.z(), 1.0f);
}

TEST(PlaneNormalFromCoefficients, DegenerateNormalAgreesWithTheFlippedSign) {
    const Eigen::Vector3f degenerate = plane_normal_from_coefficients(Eigen::Vector4f::Zero());
    const Eigen::Vector3f flipped = plane_normal_from_coefficients({0.0f, 0.0f, -1.0f, 0.0f});
    EXPECT_GE(degenerate.z(), 0.0f);
    EXPECT_TRUE(degenerate.isApprox(flipped));
}

}  // namespace auto_battlebot
#endif
