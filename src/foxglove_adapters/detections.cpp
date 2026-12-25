#include "foxglove_adapters/detections.hpp"

#include <cstdio>

#include "foxglove_adapters/common.hpp"

namespace auto_battlebot {
namespace foxglove_adapters {

msg::Detections to_detections(const DetectionsStamped &detections) {
    msg::Detections message;
    message.set_stamp(detections.header.stamp);
    message.set_w(detections.image_width);
    message.set_h(detections.image_height);
    message.mutable_dets()->Reserve(static_cast<int>(detections.detections.size()));
    for (const auto &det : detections.detections) {
        msg::Detection *out = message.add_dets();
        out->set_x1(det.x1);
        out->set_y1(det.y1);
        out->set_x2(det.x2);
        out->set_y2(det.y2);
        out->set_conf(det.confidence);
        out->set_class_id(det.class_id);
        out->set_label(enum_to_string_lower(det.label));
        for (const auto &kp : det.keypoints) {
            msg::Keypoint *keypoint = out->add_kps();
            keypoint->set_x(kp.x);
            keypoint->set_y(kp.y);
            keypoint->set_confidence(kp.confidence);
        }
    }
    return message;
}

foxglove::schemas::ImageAnnotations to_image_annotations(const DetectionsStamped &detections) {
    using namespace foxglove::schemas;
    ImageAnnotations annotations;
    const Timestamp stamp = to_timestamp(detections.header.stamp);
    annotations.timestamp = stamp;

    auto point2 = [](double x, double y) {
        Point2 p;
        p.x = x;
        p.y = y;
        return p;
    };

    for (const auto &det : detections.detections) {
        const Color color = to_color(get_color_for_index(det.label), 1.0f);

        PointsAnnotation box;
        box.timestamp = stamp;
        box.type = PointsAnnotation::PointsAnnotationType::LINE_LOOP;
        box.points = {point2(det.x1, det.y1), point2(det.x2, det.y1), point2(det.x2, det.y2),
                      point2(det.x1, det.y2)};
        box.outline_color = color;
        box.thickness = 2.0;
        annotations.points.push_back(std::move(box));

        for (const auto &kp : det.keypoints) {
            CircleAnnotation circle;
            circle.timestamp = stamp;
            circle.position = point2(kp.x, kp.y);
            circle.diameter = 8.0;
            circle.thickness = 2.0;
            circle.outline_color = color;
            circle.fill_color = to_color(color.r, color.g, color.b, 0.4f);
            annotations.circles.push_back(std::move(circle));
        }

        TextAnnotation label;
        label.timestamp = stamp;
        label.position = point2(det.x1, det.y1);
        char buffer[64];
        std::snprintf(buffer, sizeof(buffer), " %.2f", det.confidence);
        label.text = enum_to_string_lower(det.label) + buffer;
        label.font_size = 14.0;
        label.text_color = to_color(1.0f, 1.0f, 1.0f, 1.0f);
        label.background_color = to_color(color.r, color.g, color.b, 0.8f);
        annotations.texts.push_back(std::move(label));
    }
    return annotations;
}

}  // namespace foxglove_adapters
}  // namespace auto_battlebot
