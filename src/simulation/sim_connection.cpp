#include "simulation/sim_connection.hpp"

#include <arpa/inet.h>
#include <google/protobuf/message_lite.h>
#include <netinet/tcp.h>
#include <spdlog/spdlog.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <string_view>
#include <thread>

#include "auto_battlebot/msg/sim/sim.pb.h"

namespace {
std::atomic<bool> g_interrupted{false};

void interrupt_handler(int) { g_interrupted.store(true, std::memory_order_relaxed); }
}  // namespace

namespace auto_battlebot {

namespace {
constexpr uint32_t kMaxMessageBytes = 64u * 1024u * 1024u;
constexpr int kTransformValues = 16;

Pose2D pose_from_msg(const msg::sim::Pose2D& pose) { return {pose.x(), pose.y(), pose.yaw()}; }

std::string response_shape_error(const msg::sim::StepResponse& response) {
    const size_t pixels = static_cast<size_t>(response.width()) * response.height();
    if (pixels == 0) return "empty image";
    if (response.rgb().size() != pixels * 3) return "rgb size does not match width and height";
    if (response.depth().size() != pixels * sizeof(float)) {
        return "depth size does not match width and height";
    }
    if (response.tf_matrix_size() != kTransformValues) return "tf_matrix is not 16 values";
    if (response.measurement().poses_size() != response.ground_truth_size()) {
        return "measurement and ground truth counts differ";
    }
    return "";
}
}  // namespace

std::shared_ptr<SimConnection> SimConnection::instance_;

void SimConnection::configure(const std::string& host, int port) {
    instance_ = std::shared_ptr<SimConnection>(new SimConnection(host, port));
}

std::shared_ptr<SimConnection> SimConnection::instance() {
    if (!instance_) {
        instance_ = std::shared_ptr<SimConnection>(new SimConnection("127.0.0.1", 14882));
    }
    return instance_;
}

SimConnection::SimConnection(const std::string& host, int port) : host_(host), port_(port) {}

SimConnection::~SimConnection() { disconnect(); }

bool SimConnection::connect() {
    if (sock_fd_ >= 0) return true;

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port_));
    if (inet_pton(AF_INET, host_.c_str(), &addr.sin_addr) <= 0) {
        spdlog::error("SimConnection: invalid host '{}'", host_);
        return false;
    }

    constexpr int MAX_RETRIES = 300;
    constexpr int RETRY_INTERVAL_MS = 1000;
    constexpr int POLL_MS = 100;

    g_interrupted.store(false, std::memory_order_relaxed);
    auto prev_sigint = std::signal(SIGINT, interrupt_handler);
    auto prev_sigterm = std::signal(SIGTERM, interrupt_handler);

    bool connected = false;
    for (int attempt = 1; attempt <= MAX_RETRIES; ++attempt) {
        if (g_interrupted.load(std::memory_order_relaxed)) {
            spdlog::info("SimConnection: interrupted by signal");
            break;
        }

        sock_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (sock_fd_ < 0) {
            spdlog::error("SimConnection: socket() failed: {}", strerror(errno));
            break;
        }

        if (::connect(sock_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0) {
            int flag = 1;
            setsockopt(sock_fd_, IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag));
            constexpr int buf_size = 4 * 1024 * 1024;
            setsockopt(sock_fd_, SOL_SOCKET, SO_SNDBUF, &buf_size, sizeof(buf_size));
            setsockopt(sock_fd_, SOL_SOCKET, SO_RCVBUF, &buf_size, sizeof(buf_size));
            spdlog::info("SimConnection: connected to {}:{}", host_, port_);
            connected = true;
            break;
        }

        ::close(sock_fd_);
        sock_fd_ = -1;

        spdlog::info("SimConnection: waiting for server at {}:{} (attempt {}/{})", host_, port_,
                     attempt, MAX_RETRIES);

        for (int waited = 0; waited < RETRY_INTERVAL_MS; waited += POLL_MS) {
            if (g_interrupted.load(std::memory_order_relaxed)) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(POLL_MS));
        }
    }

    std::signal(SIGINT, prev_sigint);
    std::signal(SIGTERM, prev_sigterm);

    if (!connected) {
        if (!g_interrupted.load(std::memory_order_relaxed)) {
            spdlog::error("SimConnection: server at {}:{} not reachable after {} seconds", host_,
                          port_, MAX_RETRIES);
        }
        return false;
    }
    return handshake();
}

bool SimConnection::handshake() {
    std::array<char, kPreamble.size()> reply{};
    if (send_all(kPreamble.data(), kPreamble.size()) && recv_all(reply.data(), reply.size()) &&
        std::string_view(reply.data(), reply.size()) == kPreamble) {
        return true;
    }
    spdlog::error(
        "SimConnection: sim protocol mismatch: the server at {}:{} does not speak '{}'. Run the "
        "server and this binary from the same checkout.",
        host_, port_, kPreamble.data());
    disconnect();
    return false;
}

void SimConnection::disconnect() {
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
}

bool SimConnection::is_connected() const { return sock_fd_ >= 0; }

void SimConnection::set_command(StickCommand cmd) { pending_command_ = cmd; }

bool SimConnection::step_and_receive(CameraData& data) {
    if (!is_connected()) return false;

    msg::sim::StepRequest request;
    request.set_linear_x(pending_command_.forward);
    request.set_linear_y(pending_command_.lateral);
    request.set_angular_z(pending_command_.yaw);
    if (!send_message(request)) {
        spdlog::error("SimConnection: failed to send command");
        disconnect();
        return false;
    }

    msg::sim::StepResponse response;
    if (!recv_message(response)) {
        spdlog::error("SimConnection: failed to receive step response");
        disconnect();
        return false;
    }
    if (const std::string error = response_shape_error(response); !error.empty()) {
        spdlog::error("SimConnection: bad step response: {}", error);
        disconnect();
        return false;
    }

    const int w = static_cast<int>(response.width());
    const int h = static_cast<int>(response.height());
    cv::Mat rgb(h, w, CV_8UC3);
    std::memcpy(rgb.data, response.rgb().data(), response.rgb().size());
    cv::Mat depth(h, w, CV_32FC1);
    std::memcpy(depth.data, response.depth().data(), response.depth().size());

    last_gt_poses_.clear();
    for (const auto& pose : response.ground_truth()) {
        last_gt_poses_.push_back(pose_from_msg(pose));
    }
    if (!last_gt_poses_.empty()) {
        data.ground_truth =
            SimGroundTruth{last_gt_poses_.front(),
                           std::vector<Pose2D>(last_gt_poses_.begin() + 1, last_gt_poses_.end())};
    }

    SimMeasurementFrame& measurements = data.sim_measurements;
    measurements.delivered = response.measurement().delivered();
    measurements.capture_stamp = response.measurement().capture_time();
    measurements.robots.clear();
    for (const auto& measured : response.measurement().poses()) {
        measurements.robots.push_back(
            SimRobotMeasurement{measured.measured(), pose_from_msg(measured.pose())});
    }
    last_measurements_ = measurements;

    const Header sim_time_stamp{response.sim_time(), FrameId::CAMERA};

    data.rgb.header = sim_time_stamp;
    data.rgb.image = require_rgb_layout(rgb);

    data.depth.header = sim_time_stamp;
    data.depth.image = require_depth_layout(depth);

    data.camera_info.header = sim_time_stamp;
    data.camera_info.width = w;
    data.camera_info.height = h;
    data.camera_info.intrinsics = cv::Mat(
        cv::Matx33d(response.fx(), 0, response.cx(), 0, response.fy(), response.cy(), 0, 0, 1));
    data.camera_info.distortion = cv::Mat::zeros(1, 5, CV_64F);

    Eigen::Matrix4d tf;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) tf(r, c) = response.tf_matrix(r * 4 + c);

    data.tf_visodom_from_camera.header = {response.sim_time(), FrameId::VISUAL_ODOMETRY};
    data.tf_visodom_from_camera.child_frame_id = FrameId::CAMERA;
    data.tf_visodom_from_camera.transform.tf = tf;
    last_camera_from_field_ = tf;
    data.pose_tracking_ready = true;

    return true;
}

bool SimConnection::send_message(const google::protobuf::MessageLite& message) {
    const std::string payload = message.SerializeAsString();
    const auto length = static_cast<uint32_t>(payload.size());
    std::string framed(sizeof(length), '\0');
    std::memcpy(framed.data(), &length, sizeof(length));
    framed += payload;
    return send_all(framed.data(), framed.size());
}

bool SimConnection::recv_message(google::protobuf::MessageLite& message) {
    uint32_t length = 0;
    if (!recv_all(&length, sizeof(length))) return false;
    if (length > kMaxMessageBytes) {
        spdlog::error("SimConnection: message length {} is over {} bytes", length,
                      kMaxMessageBytes);
        return false;
    }
    receive_buffer_.resize(length);
    return recv_all(receive_buffer_.data(), length) && message.ParseFromString(receive_buffer_);
}

bool SimConnection::send_all(const void* buf, size_t len) {
    const auto* p = static_cast<const uint8_t*>(buf);
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = ::send(sock_fd_, p + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) return false;
        sent += static_cast<size_t>(n);
    }
    return true;
}

bool SimConnection::recv_all(void* buf, size_t len) {
    auto* p = static_cast<uint8_t*>(buf);
    size_t received = 0;
    while (received < len) {
        ssize_t n = ::recv(sock_fd_, p + received, len - received, 0);
        if (n <= 0) return false;
        received += static_cast<size_t>(n);
    }
    return true;
}

}  // namespace auto_battlebot
