// Gripper against a small Modbus TCP server that behaves like the Compute Box with an RG2.
#include "ur10_bridge/gripper.hpp"
#include <chrono>
#include <functional>
#include <map>
#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace bridge;
using namespace std::chrono_literals;

class ComputeBox {
public:
    explicit ComputeBox(uint16_t product = 0x20) {
        registers[1536] = product;
        registers[275] = 1000;
        listener_ = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        ::bind(listener_, reinterpret_cast<sockaddr *>(&address), sizeof(address));
        ::listen(listener_, 1);
        socklen_t size = sizeof(address);
        ::getsockname(listener_, reinterpret_cast<sockaddr *>(&address), &size);
        port = ntohs(address.sin_port);
        thread_ = std::thread([this] { serve(); });
    }

    ~ComputeBox() {
        running_ = false;
        thread_.join();
        ::close(listener_);
    }

    void set(uint16_t address, uint16_t value) {
        std::lock_guard lock(mutex_);
        registers[address] = value;
    }

    uint16_t get(uint16_t address) {
        std::lock_guard lock(mutex_);
        return registers[address];
    }

    int port;

private:
    void serve() {
        timeval timeout{0, 100000};
        ::setsockopt(listener_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        while (running_) {
            const int client = ::accept(listener_, nullptr, nullptr);
            if (client < 0) continue;
            ::setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
            while (running_) {
                uint8_t packet[256];
                const ssize_t size = ::recv(client, packet, sizeof(packet), 0);
                if (size == 0) break;
                if (size < 0) continue;
                answer(client, packet);
            }
            ::close(client);
        }
    }

    void answer(int client, const uint8_t *packet) {
        std::lock_guard lock(mutex_);
        auto word = [&](int offset) { return static_cast<uint16_t>(packet[offset] << 8 | packet[offset + 1]); };
        const uint16_t address = word(8), count = word(10);
        std::vector<uint8_t> body{packet[6], packet[7]};
        if (packet[6] != 65) {
            body = {packet[6], static_cast<uint8_t>(packet[7] | 0x80), 11};
        } else if (packet[7] == 3) {
            body.push_back(static_cast<uint8_t>(2 * count));
            for (int index = 0; index < count; ++index) {
                body.push_back(registers[address + index] >> 8);
                body.push_back(registers[address + index] & 0xff);
            }
        } else {
            for (int index = 0; index < count; ++index) registers[address + index] = word(13 + 2 * index);
            body.insert(body.end(), packet + 8, packet + 12);
        }
        std::vector<uint8_t> reply{packet[0], packet[1], 0, 0, 0, static_cast<uint8_t>(body.size())};
        reply.insert(reply.end(), body.begin(), body.end());
        ::send(client, reply.data(), 3, MSG_NOSIGNAL);
        std::this_thread::sleep_for(5ms);
        ::send(client, reply.data() + 3, reply.size() - 3, MSG_NOSIGNAL);
    }

    std::map<int, uint16_t> registers;
    std::mutex mutex_;
    int listener_;
    std::atomic<bool> running_ = true;
    std::thread thread_;
};

static bool until(const std::function<bool()> &done, std::chrono::milliseconds limit = 3s) {
    for (const auto end = std::chrono::steady_clock::now() + limit; std::chrono::steady_clock::now() < end;) {
        if (done()) return true;
        std::this_thread::sleep_for(5ms);
    }
    return false;
}

TEST(Gripper, WritesForceWidthAndControl) {
    ComputeBox box;
    Gripper gripper("127.0.0.1", false, box.port);
    ASSERT_TRUE(until([&] { return gripper.state().connected; }));
    EXPECT_DOUBLE_EQ(gripper.state().width, 0.1);
    EXPECT_EQ(gripper.state().problem, "");
    gripper.move({0.035, 20});
    EXPECT_TRUE(gripper.waiting());
    ASSERT_TRUE(until([&] { return box.get(2) == 16; }));
    EXPECT_EQ(box.get(0), 200);
    EXPECT_EQ(box.get(1), 350);
    box.set(268, 1);
    box.set(275, 500);
    ASSERT_TRUE(until([&] { return gripper.state().busy; }));
    std::this_thread::sleep_for(500ms);
    EXPECT_TRUE(gripper.waiting());
    box.set(268, 2);
    ASSERT_TRUE(until([&] { return !gripper.waiting(); }));
    EXPECT_TRUE(gripper.state().detected);
    EXPECT_DOUBLE_EQ(gripper.state().width, 0.05);
}

TEST(Gripper, RejectsExpiredHandCommand) {
    ComputeBox box;
    Gripper gripper("127.0.0.1", false, box.port);
    ASSERT_TRUE(until([&] { return gripper.state().connected; }));
    const auto stamp = gripper.state().updated;
    gripper.move({0.095, 8}, stamp);
    EXPECT_FALSE(gripper.waiting());
    ASSERT_TRUE(until([&] { return gripper.state().updated > stamp; }));
    EXPECT_EQ(box.get(2), 0);
}

TEST(Gripper, Stops) {
    ComputeBox box;
    Gripper gripper("127.0.0.1", false, box.port);
    ASSERT_TRUE(until([&] { return gripper.state().connected; }));
    gripper.move({0, 20});
    ASSERT_TRUE(until([&] { return box.get(2) == 16; }));
    gripper.stop();
    EXPECT_FALSE(gripper.waiting());
    EXPECT_TRUE(until([&] { return box.get(2) == 8; }));
}

TEST(Gripper, ReportsTheSafetySwitch) {
    ComputeBox box;
    box.set(268, 0b1000);
    Gripper gripper("127.0.0.1", false, box.port);
    ASSERT_TRUE(until([&] { return gripper.state().connected; }));
    EXPECT_NE(gripper.state().problem.find("safety switch"), std::string::npos);
    gripper.move({0, 20});
    EXPECT_TRUE(until([&] { return !gripper.waiting(); }));
    EXPECT_EQ(box.get(2), 0);
}

TEST(Gripper, RefusesAnotherTool) {
    ComputeBox box(0x21);
    Gripper gripper("127.0.0.1", false, box.port);
    EXPECT_TRUE(until([&] { return gripper.state().problem.find("not an RG2") != std::string::npos; }));
    EXPECT_FALSE(gripper.state().connected);
}

TEST(Gripper, ReportsALostConnection) {
    auto box = std::make_unique<ComputeBox>();
    Gripper gripper("127.0.0.1", false, box->port);
    ASSERT_TRUE(until([&] { return gripper.state().connected; }));
    box.reset();
    EXPECT_TRUE(until([&] { return !gripper.state().connected; }));
    EXPECT_NE(gripper.state().problem, "");
}

TEST(Gripper, MockHoldsAnObject) {
    Gripper gripper("", true);
    ASSERT_TRUE(until([&] { return gripper.state().connected; }));
    gripper.move({0, 20});
    ASSERT_TRUE(until([&] { return !gripper.waiting(); }));
    EXPECT_TRUE(gripper.state().detected);
    EXPECT_NEAR(gripper.state().width, 0.04, 1e-6);
    gripper.move({0.1, 20});
    ASSERT_TRUE(until([&] { return !gripper.waiting(); }));
    EXPECT_FALSE(gripper.state().detected);
    EXPECT_NEAR(gripper.state().width, 0.1, 1e-6);
}
