#ifdef BUILD_WITH_ZED
#include <dlfcn.h>
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rgbd_camera/zed_rgbd_camera.hpp"
#include "rgbd_camera/zed_svo_playback_camera.hpp"

namespace auto_battlebot {
namespace {

struct DeviceLog {
    std::mutex mutex;
    std::vector<std::string> events;
    std::atomic<int> grabs{0};
    std::atomic<int> depthless_grabs{0};
    std::atomic<int> opens{0};
    std::atomic<int> closes{0};

    void record(const std::string &event) {
        std::lock_guard<std::mutex> lock(mutex);
        events.push_back(event);
    }
    std::vector<std::string> snapshot() {
        std::lock_guard<std::mutex> lock(mutex);
        return events;
    }
};

struct FakeBehavior {
    ZedDevice::OpenResult open_result = ZedDevice::OpenResult::Opened;
    ZedDevice::GrabStatus grab_status = ZedDevice::GrabStatus::Ok;
    bool pending_open = false;
    bool await_returns = true;
    bool block_in_grab = false;
    int position = 0;
    int frame_count = -1;
};

class FakeZedDevice : public ZedDevice {
   public:
    FakeZedDevice(DeviceLog *log, FakeBehavior behavior) : log_(log), behavior_(behavior) {}

    OpenResult open(const std::atomic<bool> &) override {
        ++log_->opens;
        return behavior_.open_result;
    }
    bool await_or_leak_open(const char *, const char *) override {
        log_->record("await");
        return behavior_.await_returns;
    }
    bool has_pending_open() const override { return behavior_.pending_open; }
    void close() override {
        ++log_->closes;
        log_->record("close");
    }
    bool enable_tracking() override { return true; }
    std::optional<CameraInfo> read_camera_info() const override { return CameraInfo{}; }
    GrabStatus grab() override {
        ++log_->grabs;
        if (behavior_.frame_count > 0) ++behavior_.position;
        if (behavior_.block_in_grab) {
            static std::mutex *never_released = new std::mutex();
            static std::condition_variable *cv = new std::condition_variable();
            std::unique_lock<std::mutex> lock(*never_released);
            cv->wait(lock, [] { return false; });
        }
        return behavior_.grab_status;
    }
    bool retrieve(CameraData &) override { return true; }
    GrabStatus grab_without_depth() override {
        ++log_->depthless_grabs;
        ++behavior_.position;
        return behavior_.grab_status;
    }
    int svo_position() override { return behavior_.position; }
    int svo_frame_count() override { return behavior_.frame_count; }
    void set_svo_position(int frame) override {
        log_->record("seek " + std::to_string(frame));
        behavior_.position = frame;
    }

   private:
    DeviceLog *log_;
    FakeBehavior behavior_;
};

ZedSvoPlaybackCameraConfiguration playback_config() {
    ZedSvoPlaybackCameraConfiguration config;
    config.svo_file_path = "unused.svo2";
    config.rebase_stamps = false;
    return config;
}

TEST(ZedSvoPlaybackFakeDeviceTest, AGrabErrorThatIsNotEndOfFileEndsReplayWithoutRetrying) {
    DeviceLog log;
    FakeBehavior behavior;
    behavior.grab_status = ZedDevice::GrabStatus::Fatal;
    ZedSvoPlaybackCamera camera(playback_config(), std::make_unique<FakeZedDevice>(&log, behavior));
    ASSERT_TRUE(camera.initialize());

    CameraData data;
    EXPECT_FALSE(camera.get(data));
    EXPECT_FALSE(camera.get(data));
    EXPECT_FALSE(camera.get(data));
    EXPECT_EQ(log.grabs.load(), 1);
}

TEST(ZedSvoPlaybackFakeDeviceTest, ATransientGrabErrorIsRetried) {
    DeviceLog log;
    FakeBehavior behavior;
    behavior.grab_status = ZedDevice::GrabStatus::TransientError;
    ZedSvoPlaybackCamera camera(playback_config(), std::make_unique<FakeZedDevice>(&log, behavior));
    ASSERT_TRUE(camera.initialize());

    CameraData data;
    EXPECT_FALSE(camera.get(data));
    EXPECT_FALSE(camera.get(data));
    EXPECT_EQ(log.grabs.load(), 2);
}

TEST(ZedSvoPlaybackFakeDeviceTest, FrameIdentityIsThePositionAfterTheGrabMinusOne) {
    DeviceLog log;
    FakeBehavior behavior;
    behavior.position = 5;
    ZedSvoPlaybackCamera camera(playback_config(), std::make_unique<FakeZedDevice>(&log, behavior));
    ASSERT_TRUE(camera.initialize());

    CameraData data;
    ASSERT_TRUE(camera.get(data));
    EXPECT_EQ(data.frame_identity.video_frame_index, 4);
}

TEST(ZedSvoPlaybackFakeDeviceTest, TheFirstGetDecodesFromTheSeekUpToTheStartFrame) {
    DeviceLog log;
    FakeBehavior behavior;
    behavior.frame_count = 2000;
    ZedSvoPlaybackCameraConfiguration config = playback_config();
    config.svo_start_frame = 1000;
    config.svo_seek_lead_in_frames = 60;
    ZedSvoPlaybackCamera camera(config, std::make_unique<FakeZedDevice>(&log, behavior));
    ASSERT_TRUE(camera.initialize());
    EXPECT_EQ(log.snapshot(), std::vector<std::string>{"seek 940"});
    EXPECT_EQ(log.grabs.load(), 0);

    CameraData data;
    ASSERT_TRUE(camera.get(data));
    EXPECT_EQ(log.grabs.load(), 61);
    EXPECT_EQ(data.frame_identity.video_frame_index, 1000);
    ASSERT_TRUE(camera.get(data));
    EXPECT_EQ(log.grabs.load(), 62);
    EXPECT_EQ(data.frame_identity.video_frame_index, 1001);
}

TEST(ZedSvoPlaybackFakeDeviceTest, AStartFrameInsideTheLeadInSeeksToTheFirstFrame) {
    DeviceLog log;
    FakeBehavior behavior;
    behavior.frame_count = 2000;
    ZedSvoPlaybackCameraConfiguration config = playback_config();
    config.svo_start_frame = 5;
    config.svo_seek_lead_in_frames = 60;
    ZedSvoPlaybackCamera camera(config, std::make_unique<FakeZedDevice>(&log, behavior));
    ASSERT_TRUE(camera.initialize());

    CameraData data;
    ASSERT_TRUE(camera.get(data));
    EXPECT_EQ(log.snapshot(), std::vector<std::string>{"seek 0"});
    EXPECT_EQ(data.frame_identity.video_frame_index, 5);
}

TEST(ZedSvoPlaybackFakeDeviceTest, AFailedLeadInEndsReplay) {
    DeviceLog log;
    FakeBehavior behavior;
    behavior.frame_count = 2000;
    behavior.grab_status = ZedDevice::GrabStatus::Fatal;
    ZedSvoPlaybackCameraConfiguration config = playback_config();
    config.svo_start_frame = 1000;
    ZedSvoPlaybackCamera camera(config, std::make_unique<FakeZedDevice>(&log, behavior));
    ASSERT_TRUE(camera.initialize());

    CameraData data;
    EXPECT_FALSE(camera.get(data));
    EXPECT_TRUE(camera.should_close());
    EXPECT_EQ(log.grabs.load(), 1);
}

TEST(ZedSvoPlaybackFakeDeviceTest, DecodeToStartNeverSeeks) {
    DeviceLog log;
    FakeBehavior behavior;
    behavior.frame_count = 2000;
    ZedSvoPlaybackCameraConfiguration config = playback_config();
    config.svo_start_frame = 100;
    config.svo_decode_to_start = true;
    ZedSvoPlaybackCamera camera(config, std::make_unique<FakeZedDevice>(&log, behavior));
    ASSERT_TRUE(camera.initialize());

    EXPECT_TRUE(log.snapshot().empty());
    EXPECT_EQ(log.depthless_grabs.load(), 100);
}

TEST(ZedSvoPlaybackFakeDeviceTest, ALeakedOpenFailsInitializeAndClosesNothing) {
    DeviceLog log;
    FakeBehavior behavior;
    behavior.open_result = ZedDevice::OpenResult::Leaked;
    {
        ZedSvoPlaybackCamera camera(playback_config(),
                                    std::make_unique<FakeZedDevice>(&log, behavior));
        EXPECT_FALSE(camera.initialize());
        EXPECT_TRUE(camera.should_close());
        CameraData data;
        EXPECT_FALSE(camera.get(data));
    }
    EXPECT_EQ(log.closes.load(), 0);
    EXPECT_EQ(log.grabs.load(), 0);
}

TEST(ZedSvoPlaybackFakeDeviceTest, CloseWaitsForAPendingOpenAndSkipsCloseWhenItLeaks) {
    {
        DeviceLog log;
        FakeBehavior behavior;
        behavior.pending_open = true;
        behavior.await_returns = true;
        {
            ZedSvoPlaybackCamera camera(playback_config(),
                                        std::make_unique<FakeZedDevice>(&log, behavior));
            ASSERT_TRUE(camera.initialize());
        }
        const std::vector<std::string> expected = {"await", "close"};
        EXPECT_EQ(log.snapshot(), expected);
    }
    {
        DeviceLog log;
        FakeBehavior behavior;
        behavior.pending_open = true;
        behavior.await_returns = false;
        {
            ZedSvoPlaybackCamera camera(playback_config(),
                                        std::make_unique<FakeZedDevice>(&log, behavior));
            ASSERT_TRUE(camera.initialize());
        }
        const std::vector<std::string> expected = {"await"};
        EXPECT_EQ(log.snapshot(), expected);
    }
}

TEST(ZedDevicePinTest, APinnedLibraryStaysLoadedAfterItsLastHandleCloses) {
    const std::string path = "/usr/local/zed/lib/libsl_ai.so";
    ASSERT_TRUE(pin_shared_library(path));
    void *handle = dlopen(path.c_str(), RTLD_NOW);
    ASSERT_NE(handle, nullptr);
    ASSERT_EQ(dlclose(handle), 0);
    EXPECT_NE(dlopen(path.c_str(), RTLD_NOW | RTLD_NOLOAD), nullptr);
}

TEST(ZedDevicePinTest, AMissingLibraryIsReportedNotThrown) {
    EXPECT_FALSE(pin_shared_library("/nonexistent/libsl_ai.so"));
}

TEST(ZedDeviceOpenTimeoutTest, AWedgedOpenIsLeakedAndDestroyingTheDeviceDoesNotBlock) {
    std::promise<void> release_open;
    std::shared_future<void> gate = release_open.get_future().share();
    std::promise<ZedDevice::OpenResult> result;
    std::future<ZedDevice::OpenResult> result_future = result.get_future();
    std::promise<void> destroyed;
    std::future<void> destroyed_future = destroyed.get_future();

    std::thread lifecycle([&] {
        {
            ZedDevice::Options options;
            options.open_hard_timeout = std::chrono::milliseconds(100);
            options.open_call = [gate](sl::Camera &, const sl::InitParameters &) {
                gate.wait();
                return sl::ERROR_CODE::SUCCESS;
            };
            ZedDevice device(std::move(options));
            std::atomic<bool> cancel{true};
            result.set_value(device.open(cancel));
            EXPECT_FALSE(device.has_pending_open());
        }
        destroyed.set_value();
    });

    const bool destroyed_in_time =
        destroyed_future.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    release_open.set_value();
    lifecycle.join();
    ASSERT_TRUE(destroyed_in_time);
    EXPECT_EQ(result_future.get(), ZedDevice::OpenResult::Leaked);
}

void keep_log_for_leaked_threads(const std::shared_ptr<DeviceLog> &log) {
    static std::vector<std::shared_ptr<DeviceLog>> kept;
    kept.push_back(log);
}

TEST(ZedDeviceOpenTimeoutTest, ALeakedOpenKeepsTheCameraAndParamsAliveAfterTheDeviceIsDestroyed) {
    std::promise<void> release_open;
    std::shared_future<void> gate = release_open.get_future().share();
    std::promise<bool> finished;
    std::future<bool> finished_future = finished.get_future();
    const sl::RESOLUTION requested = sl::RESOLUTION::HD720;

    {
        ZedDevice::Options options;
        options.open_hard_timeout = std::chrono::milliseconds(50);
        options.open_call = [gate, &finished, requested](sl::Camera &camera,
                                                         const sl::InitParameters &params) {
            gate.wait();
            finished.set_value(!camera.isOpened() && params.camera_resolution == requested);
            return sl::ERROR_CODE::SUCCESS;
        };
        ZedDevice device(std::move(options));
        device.params().camera_resolution = requested;
        std::atomic<bool> cancel{true};
        EXPECT_EQ(device.open(cancel), ZedDevice::OpenResult::Leaked);
    }
    release_open.set_value();
    ASSERT_EQ(finished_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    EXPECT_TRUE(finished_future.get());
}

ZedRgbdCameraConfiguration stuck_grab_config() {
    ZedRgbdCameraConfiguration config;
    config.svo_recording = false;
    config.capture_join_timeout_s = 0.2;
    return config;
}

TEST(ZedRgbdFakeDeviceTest, DestructorLeavesTheHandleOpenWhenTheCaptureThreadIsStuckInGrab) {
    auto log = std::make_shared<DeviceLog>();
    FakeBehavior behavior;
    behavior.block_in_grab = true;
    {
        ZedRgbdCamera camera(stuck_grab_config(),
                             std::make_unique<FakeZedDevice>(log.get(), behavior));
        ASSERT_TRUE(camera.initialize());
        while (log->grabs.load() == 0) std::this_thread::yield();
    }
    EXPECT_EQ(log->closes.load(), 0);
    keep_log_for_leaked_threads(log);
}

TEST(ZedRgbdFakeDeviceTest, InitializeFailsWithoutReopeningWhenTheOldCaptureThreadIsStuck) {
    auto log = std::make_shared<DeviceLog>();
    FakeBehavior behavior;
    behavior.block_in_grab = true;
    {
        ZedRgbdCamera camera(stuck_grab_config(),
                             std::make_unique<FakeZedDevice>(log.get(), behavior));
        ASSERT_TRUE(camera.initialize());
        while (log->grabs.load() == 0) std::this_thread::yield();

        EXPECT_FALSE(camera.initialize());
        EXPECT_TRUE(camera.should_close());
        EXPECT_EQ(log->opens.load(), 1);
    }
    EXPECT_EQ(log->closes.load(), 0);
    keep_log_for_leaked_threads(log);
}

}  // namespace
}  // namespace auto_battlebot
#endif
