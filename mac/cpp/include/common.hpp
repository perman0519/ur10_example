#pragma once
#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <numbers>
#include <optional>
#include <utility>
#include <Eigen/Core>
#include <nlohmann/json.hpp>

namespace ur10 {
using Json = nlohmann::json;
using Joints = Eigen::Matrix<double, 6, 1>;

inline constexpr double pi = std::numbers::pi;

inline double radians(double degrees) { return degrees * pi / 180; }
inline double degrees(double radians) { return radians * 180 / pi; }

inline double wallTime() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// Angle of a line or rectangle, which looks the same after half a turn: result in [-pi/2, pi/2).
inline double halfTurn(double angle) {
    const double shifted = std::fmod(angle + pi / 2, pi);
    return (shifted < 0 ? shifted + pi : shifted) - pi / 2;
}

template <class Value>
class Mailbox {
public:
    void push(Value value) {
        std::lock_guard lock(mutex_);
        values_.push_back(std::move(value));
    }

    std::optional<Value> pop() {
        std::lock_guard lock(mutex_);
        if (values_.empty()) return std::nullopt;
        std::optional<Value> value(std::move(values_.front()));
        values_.pop_front();
        return value;
    }

private:
    std::mutex mutex_;
    std::deque<Value> values_;
};
}
