#include <gtest/gtest.h>
#include <pty.h>
#include <unistd.h>

#include <cstdio>
#include <memory>
#include <string>

#include "health/child_output_stream.hpp"
#include "serial/serial_port.hpp"

namespace auto_battlebot {
namespace {

std::string files_open_in_a_new_child() {
    const auto child = ChildOutputStream::spawn({"ls", "-l", "/proc/self/fd"});
    if (!child) return "";
    std::string listing;
    char line[512];
    while (std::fgets(line, sizeof(line), child->file())) listing += line;
    return listing;
}

TEST(SerialPortTest, ChildProcessesDoNotInheritTheOpenPort) {
    int master = -1;
    int slave = -1;
    char path[256];
    ASSERT_EQ(openpty(&master, &slave, path, nullptr, nullptr), 0);
    SerialPort port;
    ASSERT_TRUE(port.open(path));
    close(slave);

    const std::string listing = files_open_in_a_new_child();
    EXPECT_NE(listing.find("/proc/"), std::string::npos) << "the child listed nothing";
    EXPECT_EQ(listing.find(std::string("-> ") + path + "\n"), std::string::npos) << listing;
    close(master);
}

}  // namespace
}  // namespace auto_battlebot
