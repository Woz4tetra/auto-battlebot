#include <gtest/gtest.h>
#include <spdlog/sinks/ringbuffer_sink.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "tensorrt_inference/trt_engine.hpp"

namespace auto_battlebot {
namespace {

std::filesystem::path write_garbage_engine() {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "auto_battlebot_garbage.engine";
    std::ofstream(path, std::ios::binary) << std::string(4096, 'x');
    return path;
}

std::filesystem::path find_small_engine() {
    const std::filesystem::path models =
        std::filesystem::path(__FILE__).parent_path().parent_path().parent_path() / "data" /
        "models";
    if (!std::filesystem::exists(models)) return {};
    for (const auto &entry : std::filesystem::directory_iterator(models)) {
        if (entry.path().extension() == ".engine" && entry.file_size() < 40 * 1024 * 1024) {
            return entry.path();
        }
    }
    return {};
}

size_t count_error_lines_during_garbage_load(bool quiet) {
    const std::filesystem::path garbage = write_garbage_engine();
    auto sink = std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(64);
    spdlog::default_logger()->sinks().push_back(sink);
    {
        TrtEngine engine;
        if (quiet) {
            TrtEngine::ScopedQuietLogging guard;
            engine.load(garbage.string());
        } else {
            engine.load(garbage.string());
        }
    }
    auto &sinks = spdlog::default_logger()->sinks();
    sinks.erase(std::remove(sinks.begin(), sinks.end(), sink), sinks.end());
    std::filesystem::remove(garbage);
    size_t errors = 0;
    for (const auto &message : sink->last_raw()) {
        if (message.level >= spdlog::level::err) ++errors;
    }
    return errors;
}

std::filesystem::path write_engine_header(const std::string &name, uint64_t declared_size,
                                          size_t actual_size) {
    const std::filesystem::path path = std::filesystem::temp_directory_path() / name;
    std::string bytes(actual_size, '\0');
    std::memcpy(bytes.data(), "ftrt", 4);
    std::memcpy(bytes.data() + 16, &declared_size, sizeof(declared_size));
    std::ofstream(path, std::ios::binary) << bytes;
    return path;
}

TEST(TrtEngineTest, HeaderCheckRejectsGarbageAndTruncatedFiles) {
    const std::filesystem::path garbage = write_garbage_engine();
    const auto whole = write_engine_header("auto_battlebot_whole.engine", 4096, 4096);
    const auto truncated = write_engine_header("auto_battlebot_truncated.engine", 8192, 4096);
    EXPECT_FALSE(engine_header_matches_file(garbage.string()));
    EXPECT_TRUE(engine_header_matches_file(whole.string()));
    EXPECT_FALSE(engine_header_matches_file(truncated.string()));
    EXPECT_FALSE(engine_header_matches_file("/nonexistent/auto_battlebot.engine"));
    for (const auto &path : {garbage, whole, truncated}) std::filesystem::remove(path);
}

TEST(TrtEngineTest, EveryEngineUnderDataModelsPassesTheHeaderCheck) {
    const std::filesystem::path models =
        std::filesystem::path(__FILE__).parent_path().parent_path().parent_path() / "data" /
        "models";
    if (!std::filesystem::exists(models)) GTEST_SKIP() << "no data/models";
    int checked = 0;
    for (const auto &entry : std::filesystem::directory_iterator(models)) {
        if (entry.path().extension() != ".engine") continue;
        EXPECT_TRUE(engine_header_matches_file(entry.path().string())) << entry.path();
        ++checked;
    }
    if (checked == 0) GTEST_SKIP() << "no engines under data/models";
}

TEST(TrtEngineTest, ProbeRejectionIsNotLoggedAsError) {
    EXPECT_GT(count_error_lines_during_garbage_load(false), 0u) << "unguarded load reports errors";
    EXPECT_EQ(count_error_lines_during_garbage_load(true), 0u);
}

TEST(TrtEngineTest, FailedLoadLeavesObjectClean) {
    const std::filesystem::path garbage = write_garbage_engine();
    {
        TrtEngine engine;
        TrtEngine::ScopedQuietLogging quiet;
        EXPECT_FALSE(engine.load("/nonexistent/auto_battlebot.engine"));
        EXPECT_FALSE(engine.load(garbage.string()));
        EXPECT_FALSE(engine.isLoaded());
        EXPECT_EQ(engine.getInputNumElements(), 0);
        EXPECT_EQ(engine.getOutputNumElements(), 0);
        EXPECT_EQ(engine.stream(), nullptr);
        std::vector<float> small(4);
        EXPECT_FALSE(engine.execute(small, small));
    }
    std::filesystem::remove(garbage);
}

void load_whole_header_without_a_cuda_device_then_exit() {
    setenv("CUDA_VISIBLE_DEVICES", "", 1);
    const auto path = write_engine_header("auto_battlebot_no_cuda.engine", 4096, 4096);
    auto sink = std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(64);
    spdlog::default_logger()->sinks().push_back(sink);
    bool loaded = true;
    {
        TrtEngine engine;
        TrtEngine::ScopedQuietLogging quiet;
        loaded = engine.load(path.string());
    }
    std::filesystem::remove(path);
    bool logged_cuda_error = false;
    for (const auto &message : sink->last_raw()) {
        const std::string text(message.payload.data(), message.payload.size());
        if (message.level >= spdlog::level::err &&
            text.find("CUDA initialization failed") != std::string::npos) {
            logged_cuda_error = true;
        }
    }
    std::exit(!loaded && logged_cuda_error ? 0 : 1);
}

TEST(TrtEngineDeathTest, LoadWithoutACudaDeviceFailsWithAnErrorInsteadOfCrashing) {
    GTEST_FLAG_SET(death_test_style, "threadsafe");
    EXPECT_EXIT(load_whole_header_without_a_cuda_device_then_exit(), testing::ExitedWithCode(0),
                "");
}

TEST(TrtEngineTest, FailedLoadLeavesObjectReusable) {
    const std::filesystem::path engine_path = find_small_engine();
    if (engine_path.empty()) GTEST_SKIP() << "no engine under data/models";
    const std::filesystem::path garbage = write_garbage_engine();
    TrtEngine engine;
    {
        TrtEngine::ScopedQuietLogging quiet;
        ASSERT_FALSE(engine.load(garbage.string()));
        if (!engine.load(engine_path.string())) GTEST_SKIP() << "engine does not load here";
    }
    EXPECT_TRUE(engine.isLoaded());
    std::vector<float> input(static_cast<size_t>(engine.getInputNumElements()), 0.0f);
    std::vector<float> output(static_cast<size_t>(engine.getOutputNumElements()));
    EXPECT_TRUE(engine.execute(input, output));
    std::vector<float> one(1);
    EXPECT_FALSE(engine.execute(one, output)) << "undersized input accepted";
    EXPECT_FALSE(engine.execute(input, one)) << "undersized output accepted";
    std::filesystem::remove(garbage);
}

}  // namespace
}  // namespace auto_battlebot
