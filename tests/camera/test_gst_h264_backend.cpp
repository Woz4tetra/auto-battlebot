#include <gtest/gtest.h>

#ifdef AUTO_BATTLEBOT_HAVE_GSTREAMER
#include <spdlog/sinks/ringbuffer_sink.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <condition_variable>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <string>
#include <thread>
#include <vector>

#include "encode_until_accepted.hpp"
#include "rgbd_camera/h264_backend.hpp"

namespace auto_battlebot {
namespace {

struct Packet {
    bool keyframe = false;
    size_t bytes = 0;
};

class GstH264BackendTest : public ::testing::TestWithParam<VideoInputFormat> {};

bool has_sps_before_idr(const std::byte *data, size_t len) {
    for (size_t i = 0; i + 3 < len; ++i) {
        if (data[i] == std::byte{0} && data[i + 1] == std::byte{0} && data[i + 2] == std::byte{1} &&
            (std::to_integer<int>(data[i + 3]) & 0x1f) == 7) {
            return true;
        }
    }
    return false;
}

constexpr int kKeyframeIntervalLongerThanTest = 1000;
constexpr auto kMaxOpenLatency = std::chrono::milliseconds(500);
constexpr auto kEncodeRetryDeadline = std::chrono::milliseconds(3000);

TEST_P(GstH264BackendTest, EncodesEveryFrameWithItsPtsOnlyFirstAndForcedAsIdrWithSps) {
    if (!gst_nvv4l2_h264_installed()) GTEST_SKIP() << "nvv4l2h264enc not installed";
    VideoEncoderOptions options;
    options.width = 640;
    options.height = 480;
    options.fps = 60;
    options.bitrate = 4000000;
    options.keyframe_interval = kKeyframeIntervalLongerThanTest;
    options.input_format = GetParam();

    std::mutex mutex;
    std::map<int64_t, Packet> by_pts;
    std::map<int64_t, bool> has_sps;
    const auto open_start = std::chrono::steady_clock::now();
    auto backend = open_gst_nvv4l2_h264(
        options, [&](const std::byte *data, size_t len, int64_t pts, bool keyframe) {
            std::lock_guard<std::mutex> lock(mutex);
            by_pts[pts] = Packet{keyframe, len};
            has_sps[pts] = has_sps_before_idr(data, len);
        });
    ASSERT_NE(backend, nullptr) << "nvv4l2h264enc is installed but the pipeline did not open";
    EXPECT_LT(std::chrono::steady_clock::now() - open_start, kMaxOpenLatency)
        << "open() returns without a preroll wait";

    const int type = GetParam() == VideoInputFormat::BGR    ? CV_8UC3
                     : GetParam() == VideoInputFormat::BGRA ? CV_8UC4
                                                            : CV_8UC2;
    constexpr int kFrames = 60;
    constexpr int kForced = 40;
    for (int i = 0; i < kFrames; ++i) {
        cv::Mat frame(options.height, options.width, type, cv::Scalar::all((i * 4) % 255));
        ASSERT_TRUE(encode_until_accepted(*backend, frame, i, i == kForced, kEncodeRetryDeadline))
            << "the pipeline refused frame " << i << " for " << kEncodeRetryDeadline.count()
            << " ms; a caps negotiation failure looks like this";
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    backend->finish();

    std::lock_guard<std::mutex> lock(mutex);
    ASSERT_EQ(by_pts.size(), static_cast<size_t>(kFrames));
    EXPECT_EQ(by_pts.begin()->first, 0);
    EXPECT_EQ(by_pts.rbegin()->first, kFrames - 1);
    for (const auto &[pts, packet] : by_pts) {
        EXPECT_GT(packet.bytes, 0u) << pts;
        EXPECT_EQ(packet.keyframe, pts == 0 || pts == kForced) << "pts " << pts;
        if (packet.keyframe) EXPECT_TRUE(has_sps[pts]) << "IDR without SPS at pts " << pts;
    }
}

INSTANTIATE_TEST_SUITE_P(InputFormats, GstH264BackendTest,
                         ::testing::Values(VideoInputFormat::BGR, VideoInputFormat::BGRA,
                                           VideoInputFormat::UYVY));

struct GstOpener {
    std::string name;
    std::function<bool()> installed;
    std::function<std::unique_ptr<H264Backend>(const VideoEncoderOptions &,
                                               H264Backend::PacketSink)>
        open;
};

const std::vector<GstOpener> &gst_openers() {
    static const std::vector<GstOpener> openers{
        {"nvv4l2h264enc", gst_nvv4l2_h264_installed, open_gst_nvv4l2_h264},
        {"x264enc", gst_x264_installed, open_gst_x264},
    };
    return openers;
}

class GstPipelineTest : public ::testing::TestWithParam<size_t> {
   protected:
    const GstOpener &opener() const { return gst_openers()[GetParam()]; }
};

class RingLogger {
   public:
    RingLogger()
        : previous_(spdlog::default_logger()),
          ring_(std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(256)) {
        spdlog::set_default_logger(std::make_shared<spdlog::logger>("gst_pipeline_test", ring_));
    }
    ~RingLogger() { spdlog::set_default_logger(previous_); }
    RingLogger(const RingLogger &) = delete;
    RingLogger &operator=(const RingLogger &) = delete;

    std::vector<std::string> lines() const { return ring_->last_formatted(); }

   private:
    std::shared_ptr<spdlog::logger> previous_;
    std::shared_ptr<spdlog::sinks::ringbuffer_sink_mt> ring_;
};

bool names_a_pipeline_element(const std::string &line) {
    for (const char *element : {"source", "convert", "encoder", "parse", "sink"}) {
        if (line.find(std::string("[VideoEncoder] ") + element + ": ") != std::string::npos) {
            return true;
        }
    }
    return false;
}

constexpr int kWidthNoConverterAccepts = -2;
constexpr auto kBusMessageDeadline = std::chrono::milliseconds(3000);

TEST_P(GstPipelineTest, PipelineErrorIsLoggedWithTheElementName) {
    if (!opener().installed()) GTEST_SKIP() << opener().name << " not installed";
    RingLogger log;
    VideoEncoderOptions options;
    options.width = kWidthNoConverterAccepts;
    options.height = 480;
    options.fps = 30;
    options.input_format = VideoInputFormat::BGRA;
    auto backend = opener().open(options, [](const std::byte *, size_t, int64_t, bool) {});
    ASSERT_NE(backend, nullptr) << opener().name << " did not open";

    backend->encode(cv::Mat(4, 4, CV_8UC4, cv::Scalar::all(0)), 0, false);
    const auto deadline = std::chrono::steady_clock::now() + kBusMessageDeadline;
    bool logged = false;
    while (!logged && std::chrono::steady_clock::now() < deadline) {
        for (const auto &line : log.lines()) logged = logged || names_a_pipeline_element(line);
        if (!logged) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    backend.reset();

    std::string seen;
    for (const auto &line : log.lines()) seen += line;
    EXPECT_TRUE(logged) << "no GStreamer error or warning reached spdlog with its element name "
                           "within "
                        << kBusMessageDeadline.count() << " ms; logged:\n"
                        << seen;
}

class Gate {
   public:
    void wait() {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return open_; });
    }
    void release() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            open_ = true;
        }
        cv_.notify_all();
    }

   private:
    std::mutex mutex_;
    std::condition_variable cv_;
    bool open_ = false;
};

class ReleaseOnExit {
   public:
    explicit ReleaseOnExit(Gate &gate) : gate_(gate) {}
    ~ReleaseOnExit() { gate_.release(); }
    ReleaseOnExit(const ReleaseOnExit &) = delete;
    ReleaseOnExit &operator=(const ReleaseOnExit &) = delete;

   private:
    Gate &gate_;
};

constexpr auto kStallTimeout = std::chrono::milliseconds(200);
constexpr auto kStallMargin = std::chrono::milliseconds(800);
constexpr int kFramesTheEncoderMayBuffer = 120;

TEST_P(GstPipelineTest, EncodeRefusesWithinTheStallTimeoutWhenTheSinkStalls) {
    if (!opener().installed()) GTEST_SKIP() << opener().name << " not installed";
    VideoEncoderOptions options;
    options.width = 640;
    options.height = 480;
    options.fps = 30;
    options.bitrate = 2000000;
    options.input_format = VideoInputFormat::BGRA;
    options.stall_timeout = kStallTimeout;

    Gate gate;
    auto backend =
        opener().open(options, [&gate](const std::byte *, size_t, int64_t, bool) { gate.wait(); });
    ASSERT_NE(backend, nullptr) << opener().name << " did not open";
    ReleaseOnExit release(gate);

    const auto bound = options.stall_timeout + kStallMargin;
    bool refused = false;
    int frame_index = 0;
    for (; frame_index < kFramesTheEncoderMayBuffer && !refused; ++frame_index) {
        const cv::Mat frame(options.height, options.width, CV_8UC4,
                            cv::Scalar::all(frame_index % 255));
        auto pending = std::async(std::launch::async, [&backend, frame, frame_index] {
            return backend->encode(frame.clone(), frame_index, false);
        });
        if (pending.wait_for(bound) == std::future_status::timeout) {
            gate.release();
            pending.wait();
            FAIL() << opener().name << " encode() of frame " << frame_index << " blocked past "
                   << bound.count() << " ms with the sink stalled";
        }
        refused = !pending.get();
    }
    EXPECT_TRUE(refused) << opener().name << " accepted " << frame_index
                         << " frames with the sink stalled";
    gate.release();
    backend->finish();
}

INSTANTIATE_TEST_SUITE_P(Encoders, GstPipelineTest,
                         ::testing::Range<size_t>(0, gst_openers().size()),
                         [](const ::testing::TestParamInfo<size_t> &info) {
                             return gst_openers()[info.param].name;
                         });

}  // namespace
}  // namespace auto_battlebot
#endif
