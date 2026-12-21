#pragma once

#include <sys/types.h>

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace auto_battlebot {

class ChildOutputStream {
   public:
    static std::unique_ptr<ChildOutputStream> spawn(const std::vector<std::string>& argv);
    ~ChildOutputStream();
    ChildOutputStream(const ChildOutputStream&) = delete;
    ChildOutputStream& operator=(const ChildOutputStream&) = delete;

    FILE* file() const { return file_; }
    pid_t pid() const { return pid_; }

   private:
    ChildOutputStream(pid_t pid, FILE* file) : pid_(pid), file_(file) {}

    pid_t pid_;
    FILE* file_;
};

}  // namespace auto_battlebot
