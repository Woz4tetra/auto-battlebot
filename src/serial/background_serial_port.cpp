#include "serial/background_serial_port.hpp"

#include <utility>

namespace auto_battlebot {

bool BackgroundSerialPort::open_and_wait() {
    port_ = opener_();
    return is_open();
}

void BackgroundSerialPort::start_reopening() {
    if (reopening_) return;
    close();
    reopening_ = true;
    worker_.post([this] {
        std::shared_ptr<SerialPort> port = opener_();
        std::lock_guard<std::mutex> lock(mutex_);
        reopened_ = Reopened{std::move(port)};
    });
}

std::optional<bool> BackgroundSerialPort::take_reopen_result() {
    std::optional<Reopened> reopened;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        reopened.swap(reopened_);
    }
    if (!reopened) return std::nullopt;
    reopening_ = false;
    port_ = std::move(reopened->port);
    return is_open();
}

void BackgroundSerialPort::close() {
    if (!port_) return;
    worker_.post([port = std::exchange(port_, nullptr)]() mutable { port.reset(); });
}

bool BackgroundSerialPort::write(const std::string& data) {
    return write(reinterpret_cast<const uint8_t*>(data.data()), data.size());
}

bool BackgroundSerialPort::write(const uint8_t* data, size_t length) {
    if (!port_) return false;
    const bool written = port_->write(data, length);
    close_if_broken();
    return written;
}

std::vector<uint8_t> BackgroundSerialPort::read_available() {
    if (!port_) return {};
    std::vector<uint8_t> bytes = port_->read_available();
    close_if_broken();
    return bytes;
}

void BackgroundSerialPort::close_if_broken() {
    if (!port_->is_open()) close();
}

}  // namespace auto_battlebot
