#pragma once
#include <array>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>

namespace ur10 {
// Reads a ROS 2 message (little-endian CDR). Every value is aligned to its own size.
class Cdr {
public:
    explicit Cdr(std::string_view data) {
        if (data.size() < 4 || !(data[1] & 1)) throw std::runtime_error("not a little-endian CDR message");
        data_ = data.substr(4);
    }

    template <class Value>
    Value get() {
        static_assert(std::is_arithmetic_v<Value>);
        position_ = (position_ + sizeof(Value) - 1) / sizeof(Value) * sizeof(Value);
        Value value;
        std::memcpy(&value, take(sizeof(Value)).data(), sizeof(Value));
        return value;
    }

    template <class Value, size_t count>
    std::array<Value, count> get() {
        std::array<Value, count> values;
        for (auto &value : values) value = get<Value>();
        return values;
    }

    std::string string() {
        auto text = take(get<uint32_t>());
        while (!text.empty() && text.back() == '\0') text.remove_suffix(1);
        return std::string(text);
    }

    struct Header {
        int64_t stamp;  // ns
        std::string frame;
    };

    Header header() {
        const int64_t seconds = get<int32_t>();
        const int64_t stamp = seconds * 1'000'000'000 + get<uint32_t>();
        return {stamp, string()};
    }

private:
    std::string_view take(size_t size) {
        if (position_ > data_.size() || size > data_.size() - position_)
            throw std::runtime_error("CDR message too short");
        const auto part = data_.substr(position_, size);
        position_ += size;
        return part;
    }

    std::string_view data_;
    size_t position_ = 0;
};
}
