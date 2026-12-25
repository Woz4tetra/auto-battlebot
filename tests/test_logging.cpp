#include <gtest/gtest.h>
#include <spdlog/sinks/base_sink.h>

#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <mcap/reader.hpp>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>

#include "diagnostics_logger/diagnostics_logger.hpp"
#include "diagnostics_logger/foxglove_diagnostics_backend.hpp"
#include "logging/logging.hpp"
#include "mcap_recorder/mcap_recorder.hpp"
#include "scratch_recordings.hpp"

namespace auto_battlebot {
namespace {

class GatedSink : public spdlog::sinks::base_sink<std::mutex> {
   public:
    void open() {
        {
            std::lock_guard<std::mutex> lock(gate_mutex_);
            open_ = true;
        }
        gate_.notify_all();
    }

   protected:
    void sink_it_(const spdlog::details::log_msg &) override {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        gate_.wait(lock, [this] { return open_; });
    }
    void flush_() override {}

   private:
    std::mutex gate_mutex_;
    std::condition_variable gate_;
    bool open_ = false;
};

constexpr const char *kStartupError = "Fatal: Failed to initialize field model";

void fail_startup_while_recording(const std::filesystem::path &dir) {
    setup_logging();
    {
        auto recorder = std::make_shared<McapRecorder>("failed_startup_test", dir);
        attach_log_recorder(recorder);
        DiagnosticsLogger::initialize(
            {std::make_shared<FoxgloveDiagnosticsBackend>(nullptr, recorder)});
    }
    spdlog::error(kStartupError);
    shutdown_logging();
    std::exit(1);
}

int log_lines_containing(const std::filesystem::path &mcap_path, std::string_view text) {
    mcap::McapReader reader;
    if (!reader.open(mcap_path.string()).ok()) return -1;
    int lines = 0;
    for (const auto &view : reader.readMessages()) {
        const std::string_view payload(reinterpret_cast<const char *>(view.message.data),
                                       view.message.dataSize);
        if (view.channel->topic == "/log" && payload.find(text) != std::string_view::npos) ++lines;
    }
    reader.close();
    return lines;
}

}  // namespace

TEST(LoggingTest, FullQueueDropsOldestWithoutBlocking) {
    auto sink = std::make_shared<GatedSink>();
    auto pool = std::make_shared<spdlog::details::thread_pool>(4, 1);
    auto logger = make_async_logger({sink}, pool);

    auto producer = std::async(std::launch::async, [&logger] {
        for (int i = 0; i < 100; ++i) {
            logger->info("line {}", i);
        }
    });
    const auto status = producer.wait_for(std::chrono::seconds(2));
    sink->open();
    EXPECT_EQ(status, std::future_status::ready) << "a stalled sink blocked the caller";
}

TEST(LoggingTest, ShutdownReleasesTheRecorderAndLeavesASynchronousLogger) {
    const auto previous = spdlog::default_logger();
    const auto dir = make_scratch_recordings_dir("logging_shutdown_test");
    setup_logging();
    auto recorder = std::make_shared<McapRecorder>("logging_shutdown_test", dir);
    std::weak_ptr<McapRecorder> watcher = recorder;

    attach_log_recorder(recorder);
    recorder.reset();
    EXPECT_FALSE(watcher.expired()) << "the async logger should hold the recorder";
    EXPECT_NE(std::dynamic_pointer_cast<spdlog::async_logger>(spdlog::default_logger()), nullptr);

    shutdown_logging();
    EXPECT_TRUE(watcher.expired()) << "the recorder outlived shutdown_logging";
    EXPECT_EQ(std::dynamic_pointer_cast<spdlog::async_logger>(spdlog::default_logger()), nullptr);
    spdlog::info("logged after shutdown");

    spdlog::set_default_logger(previous);
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

TEST(LoggingDeathTest, FailedStartupWhileRecordingExitsWithTheErrorInTheMcap) {
    GTEST_FLAG_SET(death_test_style, "threadsafe");
    const auto dir = std::filesystem::temp_directory_path() / "auto_battlebot_failed_startup_test";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);

    EXPECT_EXIT(fail_startup_while_recording(dir), ::testing::ExitedWithCode(1), "");

    int recordings = 0;
    for (const auto &entry : std::filesystem::recursive_directory_iterator(dir)) {
        if (entry.path().extension() != ".mcap") continue;
        ++recordings;
        EXPECT_EQ(log_lines_containing(entry.path(), kStartupError), 1) << entry.path();
    }
    EXPECT_EQ(recordings, 1);
    std::filesystem::remove_all(dir);
}

}  // namespace auto_battlebot
