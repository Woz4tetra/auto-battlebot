#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "serial/serial_port.hpp"
#include "serial_worker.hpp"

namespace auto_battlebot {

class BackgroundSerialPort {
   public:
    using Opener = std::function<std::shared_ptr<SerialPort>()>;

    explicit BackgroundSerialPort(Opener opener) : opener_(std::move(opener)) {}

    bool open_and_wait();
    void start_reopening();
    bool reopening() const { return reopening_; }
    std::optional<bool> take_reopen_result();

    void close();
    bool is_open() const { return port_ && port_->is_open(); }

    bool write(const std::string& data);
    bool write(const uint8_t* data, size_t length);
    std::vector<uint8_t> read_available();

   private:
    struct Reopened {
        std::shared_ptr<SerialPort> port;
    };

    void close_if_broken();

    Opener opener_;
    std::shared_ptr<SerialPort> port_;
    bool reopening_ = false;
    std::mutex mutex_;
    std::optional<Reopened> reopened_;
    SerialWorker worker_;
};

}  // namespace auto_battlebot
