#include <gtest/gtest.h>

#include "foxglove_adapters/detections.hpp"

namespace auto_battlebot {
class DetectionsAdapterTest : public ::testing::Test {
   protected:
    void SetUp() override {
        detections.header.stamp = 1.5;
        detections.header.frame_id = FrameId::CAMERA;
        detections.image_width = 1280;
        detections.image_height = 720;
        Detection2D det;
        det.x1 = 10.0;
        det.y1 = 20.0;
        det.x2 = 110.0;
        det.y2 = 120.0;
        det.confidence = 0.9123;
        det.class_id = 0;
        det.label = Label::MR_STABS_MK1;
        det.keypoints.push_back({55.0, 70.0, 0.98});
        detections.detections.push_back(det);
    }
    DetectionsStamped detections;
};

TEST_F(DetectionsAdapterTest, MessageCarriesEveryField) {
    const msg::Detections message = foxglove_adapters::to_detections(detections);
    EXPECT_DOUBLE_EQ(message.stamp(), 1.5);
    EXPECT_EQ(message.w(), 1280);
    EXPECT_EQ(message.h(), 720);
    ASSERT_EQ(message.dets_size(), 1);
    const msg::Detection &det = message.dets(0);
    EXPECT_DOUBLE_EQ(det.x1(), 10.0);
    EXPECT_DOUBLE_EQ(det.y1(), 20.0);
    EXPECT_DOUBLE_EQ(det.x2(), 110.0);
    EXPECT_DOUBLE_EQ(det.y2(), 120.0);
    EXPECT_DOUBLE_EQ(det.conf(), 0.9123);
    EXPECT_EQ(det.class_id(), 0);
    EXPECT_EQ(det.label(), "mr_stabs_mk1");
    ASSERT_EQ(det.kps_size(), 1);
    EXPECT_DOUBLE_EQ(det.kps(0).x(), 55.0);
    EXPECT_DOUBLE_EQ(det.kps(0).y(), 70.0);
    EXPECT_DOUBLE_EQ(det.kps(0).confidence(), 0.98);
}

TEST_F(DetectionsAdapterTest, MessageHasNoKeypointsWhenAbsent) {
    detections.detections[0].keypoints.clear();
    EXPECT_EQ(foxglove_adapters::to_detections(detections).dets(0).kps_size(), 0);
}

TEST_F(DetectionsAdapterTest, AnnotationsDrawBoxKeypointAndLabel) {
    auto annotations = foxglove_adapters::to_image_annotations(detections);

    ASSERT_EQ(annotations.points.size(), 1u);
    EXPECT_EQ(annotations.points[0].type,
              foxglove::schemas::PointsAnnotation::PointsAnnotationType::LINE_LOOP);
    ASSERT_EQ(annotations.points[0].points.size(), 4u);
    EXPECT_DOUBLE_EQ(annotations.points[0].points[2].x, 110.0);
    EXPECT_DOUBLE_EQ(annotations.points[0].points[2].y, 120.0);

    ASSERT_EQ(annotations.circles.size(), 1u);
    EXPECT_DOUBLE_EQ(annotations.circles[0].position->x, 55.0);

    ASSERT_EQ(annotations.texts.size(), 1u);
    EXPECT_EQ(annotations.texts[0].text, "mr_stabs_mk1 0.91");
    ASSERT_TRUE(annotations.timestamp.has_value());
    EXPECT_EQ(annotations.timestamp->sec, 1u);
    EXPECT_EQ(annotations.timestamp->nsec, 500000000u);
}

}  // namespace auto_battlebot
