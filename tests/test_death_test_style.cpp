#include <gtest/gtest.h>

namespace auto_battlebot {
namespace {

class ThreadsafeDeathTests : public ::testing::Environment {
   public:
    void SetUp() override { GTEST_FLAG_SET(death_test_style, "threadsafe"); }
};

[[maybe_unused]] const ::testing::Environment *const kThreadsafeDeathTests =
    ::testing::AddGlobalTestEnvironment(new ThreadsafeDeathTests);

TEST(DeathTestStyle, DefaultsToThreadsafe) {
    EXPECT_EQ(GTEST_FLAG_GET(death_test_style), "threadsafe");
}

}  // namespace
}  // namespace auto_battlebot
