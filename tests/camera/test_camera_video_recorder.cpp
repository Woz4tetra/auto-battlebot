#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mcap/reader.hpp>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "../scratch_recordings.hpp"
#include "mcap_recorder/mcap_recorder.hpp"
#include "rgbd_camera/camera_video_recorder.hpp"
#include "rgbd_camera/h264_backend.hpp"

namespace auto_battlebot {
namespace {

class OneBytePerFrameBackend : public H264Backend {
   public:
    OneBytePerFrameBackend(VideoEncoder::BackendSink sink, bool refuse_frames)
        : sink_(std::move(sink)), refuse_frames_(refuse_frames) {}
    bool encode(cv::Mat, int64_t pts, bool) override {
        if (refuse_frames_) return false;
        const std::byte byte{0};
        sink_(&byte, 1, pts, pts == 0);
        return true;
    }
    void finish() override {}
    const std::string &name() const override { return name_; }

   private:
    VideoEncoder::BackendSink sink_;
    bool refuse_frames_;
    std::string name_ = "one_byte";
};

VideoEncoder::BackendFactory one_byte_factory(std::shared_ptr<std::atomic<int>> starts = nullptr) {
    return [starts](const VideoEncoderOptions &, VideoEncoder::BackendSink sink) {
        if (starts) ++*starts;
        return std::unique_ptr<H264Backend>(new OneBytePerFrameBackend(std::move(sink), false));
    };
}

VideoEncoder::BackendFactory frame_refusing_factory() {
    return [](const VideoEncoderOptions &, VideoEncoder::BackendSink sink) {
        return std::unique_ptr<H264Backend>(new OneBytePerFrameBackend(std::move(sink), true));
    };
}

VideoEncoder::BackendFactory refusing_factory() {
    return [](const VideoEncoderOptions &, VideoEncoder::BackendSink) {
        return std::unique_ptr<H264Backend>();
    };
}

VideoEncoderOptions small_options() {
    VideoEncoderOptions options;
    options.width = 8;
    options.height = 4;
    options.input_format = VideoInputFormat::BGRA;
    return options;
}

cv::Mat frame() { return cv::Mat(4, 8, CV_8UC4, cv::Scalar(10, 20, 30, 255)); }

template <typename Pred>
bool wait_until(Pred pred, int timeout_ms = 3000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return pred();
}

std::shared_ptr<McapRecorder> make_recorder(const std::string &tag) {
    return std::make_shared<McapRecorder>("video_recorder_test", make_scratch_recordings_dir(tag));
}

size_t video_message_count(const std::shared_ptr<McapRecorder> &recorder) {
    recorder->close();
    mcap::McapReader reader;
    EXPECT_TRUE(reader.open(recorder->file_path().string()).ok());
    size_t count = 0;
    for (const auto &view : reader.readMessages()) {
        if (view.channel->topic == "/camera/video") ++count;
    }
    reader.close();
    return count;
}

TEST(CameraVideoRecorderTest, OpenStartsTheEncoderWhenRecordingIsDesired) {
    CameraVideoRecorder recorder("test", make_recorder("cvr_open"), true, nullptr,
                                 one_byte_factory());
    ASSERT_TRUE(recorder.open(small_options()));
    EXPECT_TRUE(recorder.enabled());
    EXPECT_FALSE(recorder.stalled());
}

TEST(CameraVideoRecorderTest, OpenLeavesTheEncoderOffWhenRecordingIsNotDesired) {
    CameraVideoRecorder recorder("test", make_recorder("cvr_off"), false, nullptr,
                                 refusing_factory());
    ASSERT_TRUE(recorder.open(small_options()));
    EXPECT_FALSE(recorder.enabled());
    EXPECT_EQ(recorder.submit(frame(), 1), -1);
}

TEST(CameraVideoRecorderTest, OpenFailsWhenRecordingIsDesiredAndNoEncoderOpens) {
    CameraVideoRecorder recorder("test", make_recorder("cvr_no_encoder"), true, nullptr,
                                 refusing_factory());
    EXPECT_FALSE(recorder.open(small_options()));
    EXPECT_FALSE(recorder.enabled());
}

TEST(CameraVideoRecorderTest, WithoutAnMcapRecorderTheEncoderNeverStarts) {
    auto starts = std::make_shared<std::atomic<int>>(0);
    CameraVideoRecorder recorder("test", nullptr, true, nullptr, one_byte_factory(starts));
    ASSERT_TRUE(recorder.open(small_options()));
    EXPECT_FALSE(recorder.enabled());
    EXPECT_FALSE(recorder.set_enabled(true));
    EXPECT_EQ(starts->load(), 0);
}

TEST(CameraVideoRecorderTest, ToggleBeforeOpenOnlyRecordsTheWish) {
    auto starts = std::make_shared<std::atomic<int>>(0);
    CameraVideoRecorder recorder("test", make_recorder("cvr_wish"), false, nullptr,
                                 one_byte_factory(starts));
    EXPECT_TRUE(recorder.set_enabled(true));
    EXPECT_EQ(starts->load(), 0);
    EXPECT_FALSE(recorder.enabled());
    ASSERT_TRUE(recorder.open(small_options()));
    EXPECT_TRUE(recorder.enabled());
    EXPECT_EQ(starts->load(), 1);
}

TEST(CameraVideoRecorderTest, ToggleStopsAndRestartsTheEncoder) {
    auto starts = std::make_shared<std::atomic<int>>(0);
    CameraVideoRecorder recorder("test", make_recorder("cvr_toggle"), true, nullptr,
                                 one_byte_factory(starts));
    ASSERT_TRUE(recorder.open(small_options()));
    EXPECT_TRUE(recorder.set_enabled(false));
    EXPECT_FALSE(recorder.enabled());
    EXPECT_EQ(recorder.submit(frame(), 1), -1);
    EXPECT_TRUE(recorder.set_enabled(true));
    EXPECT_TRUE(recorder.enabled());
    EXPECT_TRUE(recorder.set_enabled(true));
    EXPECT_EQ(starts->load(), 2);
    EXPECT_EQ(recorder.submit(frame(), 2), 0);
}

TEST(CameraVideoRecorderTest, ToggleOnReportsFailureWhenNoEncoderOpens) {
    CameraVideoRecorder recorder("test", make_recorder("cvr_toggle_fail"), false, nullptr,
                                 refusing_factory());
    ASSERT_TRUE(recorder.open(small_options()));
    EXPECT_FALSE(recorder.set_enabled(true));
    EXPECT_FALSE(recorder.enabled());
}

TEST(CameraVideoRecorderTest, StalledOnceTheBackendRefusesAFrame) {
    CameraVideoRecorder recorder("test", make_recorder("cvr_stalled"), true, nullptr,
                                 frame_refusing_factory());
    ASSERT_TRUE(recorder.open(small_options()));
    EXPECT_FALSE(recorder.stalled());
    EXPECT_EQ(recorder.submit(frame(), 1), 0);
    EXPECT_TRUE(wait_until([&] { return recorder.stalled(); }));
    recorder.report_dropped_frames();
    EXPECT_TRUE(recorder.set_enabled(false));
    EXPECT_TRUE(recorder.set_enabled(true));
    EXPECT_FALSE(recorder.stalled());
}

TEST(CameraVideoRecorderTest, EverySubmittedFrameBecomesOneVideoMessage) {
    auto mcap = make_recorder("cvr_one_per_frame");
    {
        CameraVideoRecorder recorder("test", mcap, true, nullptr, one_byte_factory());
        ASSERT_TRUE(recorder.open(small_options()));
        std::vector<int64_t> indices;
        for (int i = 0; i < 12; ++i) {
            ASSERT_TRUE(wait_until([&] {
                const int64_t index = recorder.submit(frame(), 1000 + static_cast<uint64_t>(i));
                if (index < 0) return false;
                indices.push_back(index);
                return true;
            }));
        }
        for (size_t i = 0; i < indices.size(); ++i) {
            EXPECT_EQ(indices[i], static_cast<int64_t>(i));
        }
        recorder.stop();
    }
    EXPECT_EQ(video_message_count(mcap), 12u);
}

}  // namespace
}  // namespace auto_battlebot
