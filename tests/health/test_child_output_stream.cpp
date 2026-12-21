#include <gtest/gtest.h>
#include <signal.h>

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <string>

#include "health/child_output_stream.hpp"

namespace auto_battlebot {
namespace {

class SigpipeIgnoredInParent {
   public:
    SigpipeIgnoredInParent() { previous_ = ::signal(SIGPIPE, SIG_IGN); }
    ~SigpipeIgnoredInParent() { ::signal(SIGPIPE, previous_); }

   private:
    void (*previous_)(int) = nullptr;
};

std::string read_line(FILE* file) {
    char buffer[512] = {};
    if (std::fgets(buffer, sizeof(buffer), file) == nullptr) return {};
    return buffer;
}

TEST(ChildOutputStreamTest, DestroyReturnsAndReapsAChildThatIgnoresSigpipe) {
    auto stream = ChildOutputStream::spawn(
        {"sh", "-c", "trap '' PIPE; while :; do echo tick; sleep 0.01; done"});
    ASSERT_NE(stream, nullptr);
    EXPECT_EQ(read_line(stream->file()), "tick\n");
    const pid_t pid = stream->pid();

    const auto start = std::chrono::steady_clock::now();
    stream.reset();
    const auto elapsed = std::chrono::steady_clock::now() - start;

    EXPECT_LT(elapsed, std::chrono::seconds(1));
    EXPECT_EQ(::kill(pid, 0), -1);
    EXPECT_EQ(errno, ESRCH);
}

TEST(ChildOutputStreamTest, ChildStartsWithSigpipeAtDefaultWhenTheParentIgnoresIt) {
    SigpipeIgnoredInParent ignored;
    auto stream = ChildOutputStream::spawn({"grep", "^SigIgn:", "/proc/self/status"});
    ASSERT_NE(stream, nullptr);
    const std::string line = read_line(stream->file());
    ASSERT_EQ(line.rfind("SigIgn:", 0), 0u) << line;

    const unsigned long long ignored_mask = std::strtoull(line.c_str() + 7, nullptr, 16);
    const unsigned long long sigpipe_bit = 1ull << (SIGPIPE - 1);
    EXPECT_EQ(ignored_mask & sigpipe_bit, 0u) << line;
}

TEST(ChildOutputStreamTest, SpawnOfAMissingProgramReturnsNull) {
    EXPECT_EQ(ChildOutputStream::spawn({"auto_battlebot_no_such_program"}), nullptr);
    EXPECT_EQ(ChildOutputStream::spawn({}), nullptr);
}

}  // namespace
}  // namespace auto_battlebot
