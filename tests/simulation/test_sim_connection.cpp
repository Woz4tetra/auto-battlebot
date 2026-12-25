#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <functional>
#include <string>
#include <thread>

#include "auto_battlebot/msg/sim/sim.pb.h"
#include "simulation/sim_connection.hpp"

namespace auto_battlebot {
namespace {

std::string read_exact(int fd, size_t size) {
    std::string bytes(size, '\0');
    size_t received = 0;
    while (received < size) {
        const ssize_t n = ::recv(fd, bytes.data() + received, size - received, 0);
        if (n <= 0) return bytes.substr(0, received);
        received += static_cast<size_t>(n);
    }
    return bytes;
}

void write_all(int fd, const std::string& bytes) {
    size_t sent = 0;
    while (sent < bytes.size()) {
        const ssize_t n = ::send(fd, bytes.data() + sent, bytes.size() - sent, MSG_NOSIGNAL);
        if (n <= 0) return;
        sent += static_cast<size_t>(n);
    }
}

std::string framed(const std::string& payload) {
    const auto length = static_cast<uint32_t>(payload.size());
    std::string bytes(sizeof(length), '\0');
    std::memcpy(bytes.data(), &length, sizeof(length));
    return bytes + payload;
}

msg::sim::StepRequest read_request(int fd) {
    uint32_t length = 0;
    const std::string prefix = read_exact(fd, sizeof(length));
    msg::sim::StepRequest request;
    if (prefix.size() != sizeof(length)) return request;
    std::memcpy(&length, prefix.data(), sizeof(length));
    EXPECT_TRUE(request.ParseFromString(read_exact(fd, length)));
    return request;
}

msg::sim::StepResponse valid_response() {
    msg::sim::StepResponse response;
    response.set_width(4);
    response.set_height(2);
    for (int i = 0; i < 16; ++i) response.add_tf_matrix(i);
    response.set_fx(100.0);
    response.set_fy(101.0);
    response.set_cx(2.0);
    response.set_cy(1.0);
    response.set_sim_time(1.5);
    response.set_rgb(std::string(4 * 2 * 3, '\x07'));
    const std::vector<float> depth(4 * 2, 2.5f);
    response.set_depth(depth.data(), depth.size() * sizeof(float));
    for (int i = 0; i < 2; ++i) {
        auto* pose = response.add_ground_truth();
        pose->set_x(i + 0.25);
        pose->set_y(-i);
        pose->set_yaw(0.5);
        auto* measured = response.mutable_measurement()->add_poses();
        measured->set_measured(i == 1);
        measured->mutable_pose()->set_x(i + 0.5);
    }
    response.mutable_measurement()->set_delivered(true);
    response.mutable_measurement()->set_capture_time(1.25);
    return response;
}

class SimConnectionTest : public ::testing::Test {
   protected:
    void SetUp() override {
        listener_ = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        ASSERT_EQ(::bind(listener_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);
        ASSERT_EQ(::listen(listener_, 1), 0);
        socklen_t size = sizeof(addr);
        ASSERT_EQ(::getsockname(listener_, reinterpret_cast<sockaddr*>(&addr), &size), 0);
        SimConnection::configure("127.0.0.1", ntohs(addr.sin_port));
    }

    void TearDown() override {
        SimConnection::instance()->disconnect();
        if (server_.joinable()) server_.join();
        ::close(listener_);
        SimConnection::configure("127.0.0.1", 14882);
    }

    void serve(std::function<void(int)> session) {
        server_ = std::thread([this, session = std::move(session)] {
            const int fd = ::accept(listener_, nullptr, nullptr);
            session(fd);
            ::close(fd);
        });
    }

    void serve_response(const msg::sim::StepResponse& response) {
        serve([this, response](int fd) {
            write_all(fd, read_exact(fd, SimConnection::kPreamble.size()));
            request_ = read_request(fd);
            write_all(fd, framed(response.SerializeAsString()));
        });
    }

    int listener_ = -1;
    std::thread server_;
    msg::sim::StepRequest request_;
};

TEST_F(SimConnectionTest, StepCarriesTheCommandAndTheWholeResponse) {
    serve_response(valid_response());
    auto connection = SimConnection::instance();
    ASSERT_TRUE(connection->connect());
    connection->set_command(StickCommand{0.5, 0.0, -0.25});
    CameraData data;
    ASSERT_TRUE(connection->step_and_receive(data));
    server_.join();

    EXPECT_DOUBLE_EQ(request_.linear_x(), 0.5);
    EXPECT_DOUBLE_EQ(request_.angular_z(), -0.25);
    EXPECT_EQ(data.rgb.image.size(), cv::Size(4, 2));
    EXPECT_EQ(data.rgb.image.at<cv::Vec3b>(1, 3), cv::Vec3b(7, 7, 7));
    EXPECT_FLOAT_EQ(data.depth.image.at<float>(1, 3), 2.5f);
    EXPECT_DOUBLE_EQ(data.rgb.header.stamp, 1.5);
    EXPECT_DOUBLE_EQ(data.camera_info.intrinsics.at<double>(1, 1), 101.0);
    EXPECT_DOUBLE_EQ(data.tf_visodom_from_camera.transform.tf(1, 2), 6.0);
    ASSERT_EQ(connection->last_ground_truth_poses().size(), 2u);
    EXPECT_DOUBLE_EQ(connection->last_ground_truth_poses()[1].x, 1.25);
    EXPECT_TRUE(data.sim_measurements.delivered);
    EXPECT_DOUBLE_EQ(data.sim_measurements.capture_stamp, 1.25);
    ASSERT_EQ(data.sim_measurements.robots.size(), 2u);
    EXPECT_FALSE(data.sim_measurements.robots[0].measured);
    EXPECT_TRUE(data.sim_measurements.robots[1].measured);
    EXPECT_DOUBLE_EQ(data.sim_measurements.robots[1].pose.x, 1.5);
}

TEST_F(SimConnectionTest, ConnectFailsAgainstAPackedStructServer) {
    serve([](int fd) {
        read_exact(fd, 24);
        write_all(fd, std::string(176, '\x01'));
    });
    EXPECT_FALSE(SimConnection::instance()->connect());
    EXPECT_FALSE(SimConnection::instance()->is_connected());
}

TEST_F(SimConnectionTest, ConnectFailsWhenTheServerClosesOnTheHandshake) {
    serve([](int fd) { read_exact(fd, 24); });
    EXPECT_FALSE(SimConnection::instance()->connect());
}

TEST_F(SimConnectionTest, StepRefusesAnImageThatDoesNotMatchItsSize) {
    msg::sim::StepResponse response = valid_response();
    response.set_rgb("short");
    serve_response(response);
    ASSERT_TRUE(SimConnection::instance()->connect());
    CameraData data;
    EXPECT_FALSE(SimConnection::instance()->step_and_receive(data));
    EXPECT_FALSE(SimConnection::instance()->is_connected());
}

TEST_F(SimConnectionTest, StepRefusesAnOversizedLength) {
    serve([](int fd) {
        write_all(fd, read_exact(fd, SimConnection::kPreamble.size()));
        read_request(fd);
        write_all(fd, std::string(4, '\xff'));
    });
    ASSERT_TRUE(SimConnection::instance()->connect());
    CameraData data;
    EXPECT_FALSE(SimConnection::instance()->step_and_receive(data));
}

}  // namespace
}  // namespace auto_battlebot
