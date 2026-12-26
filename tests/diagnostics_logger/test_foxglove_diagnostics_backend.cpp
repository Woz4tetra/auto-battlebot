#include <gtest/gtest.h>

#include <cmath>

#include "diagnostics_logger/foxglove_diagnostics_backend.hpp"

namespace auto_battlebot {

TEST(FoxgloveDiagnosticsBackendTest, MessageKeepsTypesAndKeysBySubsection) {
    DiagnosticStatusSnapshot top;
    top.name = "runner";
    top.subsection = "";
    top.level = DiagnosticLevel::OK;
    top.values = {{"rate", 59.7}, {"count", 3}, {"mode", std::string("auto")}};

    DiagnosticStatusSnapshot tick;
    tick.name = "runner";
    tick.subsection = "tick";
    tick.level = DiagnosticLevel::WARN;
    tick.message = "slow \"tick\"";
    tick.values = {{"elapsed_ms", 12.5}, {"nan_value", std::nan("")}};
    tick.ms_since_last_logged = 40.5;
    tick.is_repeat_of_earlier_message = true;

    msg::Diagnostics message;
    to_diagnostics_msg("runner", {&top, &tick}, message);

    ASSERT_EQ(message.sections_size(), 2);
    const auto &runner = message.sections().at("runner");
    EXPECT_EQ(runner.level(), msg::DIAGNOSTIC_LEVEL_OK);
    EXPECT_FALSE(runner.held());
    EXPECT_DOUBLE_EQ(runner.values().at("rate").number(), 59.7);
    EXPECT_EQ(runner.values().at("count").kind_case(), msg::DiagnosticValue::kInteger);
    EXPECT_EQ(runner.values().at("count").integer(), 3);
    EXPECT_EQ(runner.values().at("mode").text(), "auto");

    const auto &held = message.sections().at("tick");
    EXPECT_EQ(held.level(), msg::DIAGNOSTIC_LEVEL_WARN);
    EXPECT_EQ(held.message(), "slow \"tick\"");
    EXPECT_DOUBLE_EQ(held.age_ms(), 40.5);
    EXPECT_TRUE(held.held());
    EXPECT_TRUE(std::isnan(held.values().at("nan_value").number()));
}

TEST(FoxgloveDiagnosticsBackendTest, NoSinksIsANoop) {
    FoxgloveDiagnosticsBackend backend(nullptr, nullptr);
    DiagnosticStatusSnapshot snap;
    snap.name = "runner";
    snap.values = {{"rate", 1}};
    EXPECT_NO_THROW(backend.receive({snap}));
    EXPECT_NO_THROW(backend.receive({}));
}

}  // namespace auto_battlebot
