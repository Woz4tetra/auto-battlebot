#include "health/child_output_stream.hpp"

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>

extern char** environ;

namespace auto_battlebot {

namespace {

void reap(pid_t pid) {
    int status = 0;
    while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
    }
}

pid_t spawn_with_stdout(const std::vector<std::string>& args, int write_fd) {
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, write_fd, STDOUT_FILENO);
    posix_spawn_file_actions_adddup2(&actions, write_fd, STDERR_FILENO);

    posix_spawnattr_t attr;
    posix_spawnattr_init(&attr);
    sigset_t defaults;
    sigemptyset(&defaults);
    sigaddset(&defaults, SIGPIPE);
    posix_spawnattr_setsigdefault(&attr, &defaults);
    posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETSIGDEF);

    std::vector<std::string> owned = args;
    std::vector<char*> argv;
    argv.reserve(owned.size() + 1);
    for (std::string& arg : owned) argv.push_back(arg.data());
    argv.push_back(nullptr);

    pid_t pid = 0;
    const int rc = ::posix_spawnp(&pid, argv[0], &actions, &attr, argv.data(), environ);
    posix_spawnattr_destroy(&attr);
    posix_spawn_file_actions_destroy(&actions);
    return rc == 0 ? pid : -1;
}

}  // namespace

std::unique_ptr<ChildOutputStream> ChildOutputStream::spawn(const std::vector<std::string>& argv) {
    if (argv.empty()) return nullptr;
    int fds[2];
    if (::pipe2(fds, O_CLOEXEC) != 0) return nullptr;
    const pid_t pid = spawn_with_stdout(argv, fds[1]);
    ::close(fds[1]);
    if (pid < 0) {
        ::close(fds[0]);
        return nullptr;
    }
    FILE* file = ::fdopen(fds[0], "r");
    if (file == nullptr) {
        ::close(fds[0]);
        ::kill(pid, SIGKILL);
        reap(pid);
        return nullptr;
    }
    return std::unique_ptr<ChildOutputStream>(new ChildOutputStream(pid, file));
}

ChildOutputStream::~ChildOutputStream() {
    std::fclose(file_);
    ::kill(pid_, SIGKILL);
    reap(pid_);
}

}  // namespace auto_battlebot
