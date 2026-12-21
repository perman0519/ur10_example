#pragma once
#include "ur10_bridge/checks.hpp"
#include "ur10_bridge/network.hpp"
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace bridge {
// OnRobot RG2 through the Modbus TCP server of the Compute Box.
class Gripper {
public:
    struct State {
        bool connected = false, busy = false, detected = false;
        double width = 0;     // m between the fingertips
        double updated = 0;  // steady clock, last completed poll
        std::string problem;  // why the gripper cannot move, empty: ready
    };

    explicit Gripper(std::string host, bool mock = false, int port = 502);
    ~Gripper();

    State state() const;
    bool waiting() const;  // the last command is not finished yet
    void move(const Grip &grip, std::optional<double> deadline = std::nullopt);
    void stop();

private:
    using Registers = std::vector<uint16_t>;

    void run();
    void update();
    void simulate();
    void connect();
    void publish(const State &state);
    Registers read(uint16_t address, uint16_t count);
    void write(uint16_t address, const Registers &values);
    std::string exchange(const std::string &request);

    const std::string host_;
    const bool mock_;
    const int port_;
    std::unique_ptr<Socket> socket_;  // used by the thread only
    uint16_t transaction_ = 0;

    mutable std::mutex mutex_;  // guards everything below
    State state_;
    std::optional<Grip> command_, running_;
    std::optional<double> deadline_;  // steady seconds, for expiring hand commands only
    bool stop_ = false;
    double started_ = 0;  // s

    std::atomic<bool> active_ = true;
    std::thread thread_;
};
}
