#include "ur10_bridge/gripper.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <stdexcept>
#include <sys/socket.h>

namespace bridge {
namespace {
constexpr uint8_t gripper_unit = 65;
constexpr uint16_t command_register = 0, control_register = 2, state_register = 258, product_register = 1536;
constexpr uint16_t grip_with_offset = 16, stop_motion = 8, rg2_product = 0x20;
constexpr uint16_t state_count = 18, status_index = 10, width_index = 17;
constexpr uint16_t busy_bit = 1 << 0, detected_bit = 1 << 1, switch_bits = 0b1111100;
constexpr auto period = std::chrono::milliseconds(50);
constexpr double retry = 2.0, start_time = 0.3, mock_speed = 0.1;  // s, s, m/s
constexpr double mock_object = 0.04;                              // m

double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void append(std::string &packet, uint16_t value) {
    packet += static_cast<char>(value >> 8);
    packet += static_cast<char>(value & 0xff);
}

uint16_t word(const std::string &packet, size_t offset) {
    return static_cast<uint16_t>(static_cast<uint8_t>(packet.at(offset)) << 8 | static_cast<uint8_t>(packet.at(offset + 1)));
}
}

Gripper::Gripper(std::string host, bool mock, int port) : host_(std::move(host)), mock_(mock), port_(port) {
    state_.problem = "connecting to " + host_;
    state_.width = 0.1;
    thread_ = std::thread([this] { run(); });
}

Gripper::~Gripper() {
    active_ = false;
    thread_.join();
}

Gripper::State Gripper::state() const {
    std::lock_guard lock(mutex_);
    return state_;
}

bool Gripper::waiting() const {
    std::lock_guard lock(mutex_);
    return command_ || running_;
}

void Gripper::move(const Grip &grip, std::optional<double> deadline) {
    std::lock_guard lock(mutex_);
    if (deadline && !(now() < *deadline)) return;
    deadline_ = deadline;
    stop_ = false;
    command_ = grip;
}

void Gripper::stop() {
    std::lock_guard lock(mutex_);
    command_.reset();
    running_.reset();
    stop_ = true;
}

void Gripper::run() {
    double failed = -retry;
    while (active_) {
        std::this_thread::sleep_for(period);
        if (mock_) {
            simulate();
            continue;
        }
        if (!socket_ && now() - failed < retry) continue;
        try {
            if (!socket_) connect();
            update();
        } catch (const std::exception &error) {
            socket_.reset();
            failed = now();
            std::lock_guard lock(mutex_);
            state_.connected = state_.busy = state_.detected = false;
            state_.problem = std::format("gripper {}:{}: {}", host_, port_, error.what());
            command_.reset();
            running_.reset();
        }
    }
}

void Gripper::update() {
    std::optional<Grip> command;
    bool halt;
    {
        std::lock_guard lock(mutex_);
        halt = std::exchange(stop_, false);
        if (deadline_ && now() >= *deadline_) command_.reset();
        if (state_.connected && state_.problem.empty() && !state_.busy && command_) {
            command = std::exchange(command_, std::nullopt);
            running_ = command;
            started_ = now();
        }
    }
    if (halt) write(control_register, {stop_motion});
    if (command) {
        write(command_register, {static_cast<uint16_t>(std::lround(command->force * 10)),
                                 static_cast<uint16_t>(std::lround(command->width * 10000)), grip_with_offset});
    }
    const auto values = read(state_register, state_count);
    const uint16_t status = values[status_index];
    State state;
    state.connected = true;
    state.busy = status & busy_bit;
    state.detected = status & detected_bit;
    state.width = static_cast<int16_t>(values[width_index]) / 10000.0;
    if (status & switch_bits) state.problem = "gripper safety switch pressed: power cycle the gripper (OnRobot toolbar)";
    publish(state);
}

void Gripper::publish(const State &state) {
    std::lock_guard lock(mutex_);
    state_ = state;
    state_.updated = now();
    if (!state.problem.empty()) command_.reset();
    if (running_ && (!state.problem.empty() || (!state.busy && now() - started_ > start_time))) running_.reset();
}

void Gripper::simulate() {
    State state;
    {
        std::lock_guard lock(mutex_);
        stop_ = false;
        if (deadline_ && now() >= *deadline_) command_.reset();
        if (command_) {
            running_ = std::exchange(command_, std::nullopt);
            started_ = now();
        }
        state = state_;
        state.connected = true;
        state.problem.clear();
        if (running_) {
            const double target = std::max(running_->width, state.width >= mock_object ? mock_object : 0.0);
            const double step = mock_speed * std::chrono::duration<double>(period).count();
            state.width += std::clamp(target - state.width, -step, step);
            state.busy = std::abs(target - state.width) > 1e-6;
            state.detected = !state.busy && target > running_->width;
        } else {
            state.busy = false;
        }
    }
    publish(state);
}

// ---------------- Modbus TCP ----------------
void Gripper::connect() {
    socket_ = std::make_unique<Socket>(SOCK_STREAM, 1.0);
    socket_->connect(resolve(host_, port_));
    const uint16_t product = read(product_register, 1)[0];
    if (product != rg2_product)
        throw std::runtime_error(std::format("the tool is not an RG2 (product code 0x{:x})", product));
}

Gripper::Registers Gripper::read(uint16_t address, uint16_t count) {
    std::string request{3};
    append(request, address);
    append(request, count);
    const auto reply = exchange(request);
    if (reply.size() != 2u + 2u * count) throw std::runtime_error("short Modbus reply");
    Registers values;
    for (uint16_t index = 0; index < count; ++index) values.push_back(word(reply, 2 + 2 * index));
    return values;
}

void Gripper::write(uint16_t address, const Registers &values) {
    std::string request{16};
    append(request, address);
    append(request, static_cast<uint16_t>(values.size()));
    request += static_cast<char>(2 * values.size());
    for (uint16_t value : values) append(request, value);
    exchange(request);
}

std::string Gripper::exchange(const std::string &request) {
    std::string packet;
    append(packet, ++transaction_);
    append(packet, 0);
    append(packet, static_cast<uint16_t>(request.size() + 1));
    packet += static_cast<char>(gripper_unit);
    packet += request;
    socket_->send(packet);

    std::string reply;
    while (reply.size() < 8 || reply.size() < 6u + word(reply, 4)) {
        const auto part = socket_->receive();
        if (!part) throw std::runtime_error("no Modbus answer");
        if (part->empty()) throw std::runtime_error("connection closed (another Modbus client connected?)");
        reply += *part;
    }
    if (word(reply, 0) != transaction_) throw std::runtime_error("unexpected Modbus answer");
    if (static_cast<uint8_t>(reply[7]) & 0x80)
        throw std::runtime_error(std::format("Modbus error {} (gripper not attached?)", static_cast<int>(reply.at(8))));
    return reply.substr(7);
}
}
