#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "nvidia_codec_under_tsan.hpp"
#include "rgbd_camera/h264_backend.hpp"
#include "rgbd_camera/video_encoder.hpp"

namespace auto_battlebot {
namespace {

constexpr int kKeyframeIntervalLongerThanTest = 1000;

class EncodeGate {
   public:
    void open() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            open_ = true;
        }
        cv_.notify_all();
    }
    void wait() {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return open_; });
    }

   private:
    std::mutex mutex_;
    std::condition_variable cv_;
    bool open_ = false;
};

class OneBytePerFrameBackendRefusingPts : public H264Backend {
   public:
    OneBytePerFrameBackendRefusingPts(VideoEncoder::BackendSink sink, int64_t refuse_pts,
                                      std::shared_ptr<EncodeGate> gate)
        : sink_(std::move(sink)), refuse_pts_(refuse_pts), gate_(std::move(gate)) {}
    bool encode(cv::Mat, int64_t pts, bool) override {
        if (gate_) gate_->wait();
        if (pts == refuse_pts_) return false;
        const std::byte byte{0};
        sink_(&byte, 1, pts, pts == 0);
        return true;
    }
    void finish() override {}
    const std::string &name() const override { return name_; }

   private:
    VideoEncoder::BackendSink sink_;
    int64_t refuse_pts_;
    std::shared_ptr<EncodeGate> gate_;
    std::string name_ = "refusing";
};

class SlowBackend : public H264Backend {
   public:
    SlowBackend(VideoEncoder::BackendSink sink, std::chrono::milliseconds per_frame)
        : sink_(std::move(sink)), per_frame_(per_frame) {}
    bool encode(cv::Mat, int64_t pts, bool) override {
        std::this_thread::sleep_for(per_frame_);
        const std::byte byte{0};
        sink_(&byte, 1, pts, pts == 0);
        return true;
    }
    void finish() override {}
    const std::string &name() const override { return name_; }

   private:
    VideoEncoder::BackendSink sink_;
    std::chrono::milliseconds per_frame_;
    std::string name_ = "slow";
};

class KeyframeRecordingBackend : public H264Backend {
   public:
    KeyframeRecordingBackend(std::mutex &mutex, std::map<int64_t, bool> &forced)
        : mutex_(mutex), forced_(forced) {}
    bool encode(cv::Mat, int64_t pts, bool force_keyframe) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        std::lock_guard<std::mutex> lock(mutex_);
        forced_[pts] = force_keyframe;
        return true;
    }
    void finish() override {}
    const std::string &name() const override { return name_; }

   private:
    std::mutex &mutex_;
    std::map<int64_t, bool> &forced_;
    std::string name_ = "keyframe_recording";
};

class HoldUntilFinishBackend : public H264Backend {
   public:
    explicit HoldUntilFinishBackend(VideoEncoder::BackendSink sink) : sink_(std::move(sink)) {}
    bool encode(cv::Mat, int64_t pts, bool) override {
        held_.push_back(pts);
        return true;
    }
    void finish() override {
        const std::byte byte{0};
        for (const int64_t pts : held_) sink_(&byte, 1, pts, pts == 0);
        held_.clear();
    }
    const std::string &name() const override { return name_; }

   private:
    VideoEncoder::BackendSink sink_;
    std::vector<int64_t> held_;
    std::string name_ = "hold_until_finish";
};

TEST(VideoEncoderTest, ASlowBackendDropsAndCountsInsteadOfBlockingSubmit) {
    VideoEncoderOptions options;
    options.width = 32;
    options.height = 24;
    options.queue_depth = 2;
    std::mutex mutex;
    size_t packets = 0;
    const auto sink = [&](const std::byte *, size_t, uint64_t, bool) {
        std::lock_guard<std::mutex> lock(mutex);
        ++packets;
    };
    const auto slow = [](const VideoEncoderOptions &, VideoEncoder::BackendSink backend_sink) {
        return std::make_unique<SlowBackend>(std::move(backend_sink),
                                             std::chrono::milliseconds(50));
    };

    VideoEncoder encoder;
    ASSERT_TRUE(encoder.start(options, sink, slow));
    constexpr int kSubmitted = 20;
    int refused = 0;
    const auto begin = std::chrono::steady_clock::now();
    for (uint64_t t = 1; t <= kSubmitted; ++t) {
        if (encoder.submit(cv::Mat(24, 32, CV_8UC3, cv::Scalar::all(0)), t) < 0) ++refused;
    }
    const auto submit_time = std::chrono::steady_clock::now() - begin;
    encoder.stop();

    EXPECT_LT(submit_time, std::chrono::milliseconds(250)) << "submit waited on the encoder";
    EXPECT_GT(refused, 0);
    EXPECT_EQ(encoder.dropped_frames(), static_cast<uint64_t>(refused));
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(packets + static_cast<size_t>(refused), static_cast<size_t>(kSubmitted));
}

TEST(VideoEncoderTest, StopWhileSeveralThreadsSubmitRefusesLateFramesWithoutRacing) {
    VideoEncoderOptions options;
    options.width = 32;
    options.height = 24;
    options.queue_depth = 4;
    const auto sink = [](const std::byte *, size_t, uint64_t, bool) {};
    const auto slow = [](const VideoEncoderOptions &, VideoEncoder::BackendSink backend_sink) {
        return std::make_unique<SlowBackend>(std::move(backend_sink), std::chrono::milliseconds(1));
    };

    VideoEncoder encoder;
    ASSERT_TRUE(encoder.start(options, sink, slow));
    std::atomic<bool> stopped{false};
    std::atomic<int> accepted_after_stop{0};
    std::atomic<uint64_t> accepted{0};
    std::vector<std::thread> submitters;
    for (int i = 0; i < 3; ++i) {
        submitters.emplace_back([&] {
            const cv::Mat frame(24, 32, CV_8UC3, cv::Scalar::all(0));
            for (uint64_t t = 1; t <= 200; ++t) {
                const bool was_stopped = stopped.load();
                if (encoder.submit(frame, t) >= 0) {
                    ++accepted;
                    if (was_stopped) ++accepted_after_stop;
                }
            }
        });
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    encoder.stop();
    stopped.store(true);
    for (auto &thread : submitters) thread.join();
    EXPECT_EQ(accepted_after_stop.load(), 0);
    EXPECT_EQ(encoder.encoded_frames(), accepted.load()) << "an accepted frame was left queued";
}

TEST(VideoEncoderTest, StopFlushesTheBackendSoQueuedFramesReachTheSink) {
    VideoEncoderOptions options;
    options.width = 32;
    options.height = 24;
    options.queue_depth = 64;
    std::mutex mutex;
    std::vector<uint64_t> packet_times;
    const auto sink = [&](const std::byte *, size_t, uint64_t log_time_ns, bool) {
        std::lock_guard<std::mutex> lock(mutex);
        packet_times.push_back(log_time_ns);
    };
    const auto hold = [](const VideoEncoderOptions &, VideoEncoder::BackendSink backend_sink) {
        return std::make_unique<HoldUntilFinishBackend>(std::move(backend_sink));
    };

    VideoEncoder encoder;
    ASSERT_TRUE(encoder.start(options, sink, hold));
    for (uint64_t t = 1; t <= 5; ++t) {
        encoder.submit(cv::Mat(24, 32, CV_8UC3, cv::Scalar::all(0)), t);
    }
    encoder.stop();

    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(packet_times, (std::vector<uint64_t>{1, 2, 3, 4, 5}));
}

TEST(VideoEncoderTest, RequestKeyframeMakesTheNextFrameAKeyframe) {
    if (kNvidiaCodecCrashesUnderThisBuild) GTEST_SKIP() << kNvidiaCodecTsanSkipReason;
    VideoEncoder encoder;
    VideoEncoderOptions options;
    options.width = 320;
    options.height = 240;
    options.fps = 30;
    options.bitrate = 500000;
    options.keyframe_interval = kKeyframeIntervalLongerThanTest;
    options.queue_depth = 64;
    options.input_format = VideoInputFormat::BGR;

    std::mutex mutex;
    std::condition_variable packet_arrived;
    std::map<uint64_t, bool> keyframe_by_log_time;
    const bool started =
        encoder.start(options, [&](const std::byte *, size_t, uint64_t log_time_ns, bool keyframe) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                keyframe_by_log_time[log_time_ns] = keyframe;
            }
            packet_arrived.notify_all();
        });
    if (!started) GTEST_SKIP() << "No H.264 encoder available";

    constexpr uint64_t kRequestedFrame = 8;
    for (uint64_t t = 1; t <= 12; ++t) {
        cv::Mat frame(options.height, options.width, CV_8UC3,
                      cv::Scalar(static_cast<double>(t * 10), 64, 128));
        if (t == kRequestedFrame) {
            std::unique_lock<std::mutex> lock(mutex);
            const bool drained = packet_arrived.wait_for(lock, std::chrono::seconds(5), [&] {
                return keyframe_by_log_time.count(kRequestedFrame - 1) == 1;
            });
            ASSERT_TRUE(drained) << encoder.codec_name() << " held frame " << kRequestedFrame - 1
                                 << " back for 5 s, so a keyframe request cannot be pinned to "
                                 << "frame " << kRequestedFrame;
            lock.unlock();
            encoder.request_keyframe();
        }
        encoder.submit(frame, t);
    }
    encoder.stop();

    std::lock_guard<std::mutex> lock(mutex);
    ASSERT_EQ(keyframe_by_log_time.size(), 12u) << encoder.codec_name();
    EXPECT_TRUE(keyframe_by_log_time[1]);
    std::vector<uint64_t> requested_keyframes;
    for (uint64_t t = 2; t <= 12; ++t) {
        if (keyframe_by_log_time[t]) requested_keyframes.push_back(t);
    }
    ASSERT_EQ(requested_keyframes.size(), 1u) << encoder.codec_name();
    EXPECT_EQ(requested_keyframes[0], kRequestedFrame) << encoder.codec_name();
}

TEST(VideoEncoderTest, SubmitIndexIsPacketPositionMinusOneWhenRefusedResetPerSession) {
    if (kNvidiaCodecCrashesUnderThisBuild) GTEST_SKIP() << kNvidiaCodecTsanSkipReason;
    VideoEncoderOptions options;
    options.width = 320;
    options.height = 240;
    options.fps = 30;
    options.bitrate = 500000;
    options.queue_depth = 64;
    options.input_format = VideoInputFormat::BGR;

    VideoEncoder encoder;
    for (int session = 0; session < 3; ++session) {
        std::mutex mutex;
        std::vector<uint64_t> packet_times;
        const bool started =
            encoder.start(options, [&](const std::byte *, size_t, uint64_t log_time_ns, bool) {
                std::lock_guard<std::mutex> lock(mutex);
                packet_times.push_back(log_time_ns);
            });
        if (!started) GTEST_SKIP() << "No H.264 encoder available";

        const uint64_t base = 1000 * static_cast<uint64_t>(session + 1);
        std::vector<int64_t> indices;
        for (uint64_t t = 0; t < 10; ++t) {
            cv::Mat frame(options.height, options.width, CV_8UC3,
                          cv::Scalar(static_cast<double>(t * 20), 64, 128));
            indices.push_back(encoder.submit(frame, base + t));
        }
        encoder.stop();
        cv::Mat late(options.height, options.width, CV_8UC3, cv::Scalar::all(0));
        EXPECT_EQ(encoder.submit(late, base + 99), -1) << "a stopped encoder took a frame";

        std::lock_guard<std::mutex> lock(mutex);
        ASSERT_EQ(packet_times.size(), 10u) << "session " << session;
        for (int64_t i = 0; i < 10; ++i) {
            EXPECT_EQ(indices[static_cast<size_t>(i)], i) << "session " << session;
            EXPECT_EQ(packet_times[static_cast<size_t>(i)], base + static_cast<uint64_t>(i))
                << "session " << session << ": packet " << i << " is not the frame numbered " << i;
        }
    }
}

TEST(VideoEncoderTest, KeyframeRequestAppliesToTheNextSubmittedFrameNotAQueuedOne) {
    VideoEncoderOptions options;
    options.width = 32;
    options.height = 24;
    options.queue_depth = 64;
    std::mutex mutex;
    std::map<int64_t, bool> forced;
    const auto backend = [&](const VideoEncoderOptions &, VideoEncoder::BackendSink) {
        return std::make_unique<KeyframeRecordingBackend>(mutex, forced);
    };
    VideoEncoder encoder;
    ASSERT_TRUE(encoder.start(options, [](const std::byte *, size_t, uint64_t, bool) {}, backend));
    const cv::Mat frame(24, 32, CV_8UC3, cv::Scalar::all(0));
    for (uint64_t t = 1; t <= 4; ++t) encoder.submit(frame, t);
    encoder.request_keyframe();
    for (uint64_t t = 5; t <= 6; ++t) encoder.submit(frame, t);
    encoder.stop();

    std::lock_guard<std::mutex> lock(mutex);
    ASSERT_EQ(forced.size(), 6u);
    for (int64_t pts = 0; pts < 6; ++pts) {
        EXPECT_EQ(forced[pts], pts == 4) << "frame " << pts;
    }
}

auto refuse_at(int64_t pts, std::shared_ptr<EncodeGate> gate = nullptr) {
    return [pts, gate](const VideoEncoderOptions &, VideoEncoder::BackendSink backend_sink) {
        return std::make_unique<OneBytePerFrameBackendRefusingPts>(std::move(backend_sink), pts,
                                                                   gate);
    };
}

TEST(VideoEncoderTest, RefusedFrameStopsTheSessionInsteadOfShiftingIndices) {
    VideoEncoderOptions options;
    options.width = 32;
    options.height = 24;
    options.queue_depth = 64;
    std::mutex mutex;
    std::vector<uint64_t> packet_times;
    const auto sink = [&](const std::byte *, size_t, uint64_t log_time_ns, bool) {
        std::lock_guard<std::mutex> lock(mutex);
        packet_times.push_back(log_time_ns);
    };
    VideoEncoder encoder;
    const auto gate = std::make_shared<EncodeGate>();
    ASSERT_TRUE(encoder.start(options, sink, refuse_at(3, gate)));
    std::vector<int64_t> indices;
    for (uint64_t t = 1; t <= 20; ++t) {
        indices.push_back(encoder.submit(cv::Mat(24, 32, CV_8UC3, cv::Scalar::all(0)), t));
    }
    EXPECT_FALSE(encoder.broken()) << "the encoder finished before the frames were queued";
    gate->open();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!encoder.broken() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(encoder.broken());
    EXPECT_EQ(encoder.submit(cv::Mat(24, 32, CV_8UC3, cv::Scalar::all(0)), 99), -1);
    encoder.stop();

    std::lock_guard<std::mutex> lock(mutex);
    ASSERT_EQ(packet_times, (std::vector<uint64_t>{1, 2, 3}));
    for (size_t i = 0; i < indices.size(); ++i) {
        const int64_t index = indices[i];
        if (index < 0 || index >= static_cast<int64_t>(packet_times.size())) continue;
        EXPECT_EQ(packet_times[static_cast<size_t>(index)], i + 1)
            << "frame " << i + 1 << " was given index " << index << ", another frame's packet";
    }
}

TEST(VideoEncoderTest, RestartClearsBrokenAndRenumbersFromZero) {
    VideoEncoderOptions options;
    options.width = 32;
    options.height = 24;
    options.queue_depth = 64;
    std::mutex mutex;
    std::vector<uint64_t> packet_times;
    const auto sink = [&](const std::byte *, size_t, uint64_t log_time_ns, bool) {
        std::lock_guard<std::mutex> lock(mutex);
        packet_times.push_back(log_time_ns);
    };

    VideoEncoder encoder;
    ASSERT_TRUE(encoder.start(options, sink, refuse_at(0)));
    encoder.submit(cv::Mat(24, 32, CV_8UC3, cv::Scalar::all(0)), 1);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!encoder.broken() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(encoder.broken());
    encoder.stop();

    ASSERT_TRUE(encoder.start(options, sink, refuse_at(-1)));
    EXPECT_FALSE(encoder.broken());
    EXPECT_EQ(encoder.submit(cv::Mat(24, 32, CV_8UC3, cv::Scalar::all(0)), 100), 0);
    encoder.stop();
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(packet_times, (std::vector<uint64_t>{100}));
}

}  // namespace
}  // namespace auto_battlebot
