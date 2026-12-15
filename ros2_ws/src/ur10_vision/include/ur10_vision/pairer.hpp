#pragma once
#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <stdexcept>
#include <utility>

namespace vision {
template<class Payload>
class Pairer {
public:
    struct Frame {
        int64_t stamp;
        Payload data;
    };
    using Pair = std::pair<Frame, Frame>;

    Pairer(int64_t skew, int64_t age, size_t capacity)
        : skew_(skew), age_(age), capacity_(capacity) {
        if (skew < 0 || age <= skew || capacity < 2 || capacity > 30)
            throw std::invalid_argument("invalid sync limits");
    }

    void push(size_t stream, int64_t stamp, Payload data, int64_t now) {
        expire(now);
        auto &queue = streams_.at(stream);
        if (stamp <= 0 || stamp > now || now - stamp > age_ || stamp <= last_[stream]) {
            ++dropped[stream];
            return;
        }
        last_[stream] = stamp;
        if (queue.size() == capacity_) discard(stream);
        queue.push_back({stamp, std::move(data)});
    }

    std::optional<Pair> take(int64_t now) {
        expire(now);
        auto &anchors = streams_[0];
        auto &choices = streams_[1];
        while (!anchors.empty() && !choices.empty()) {
            const auto target = anchors.front().stamp;
            while (!choices.empty() && choices.front().stamp < target - skew_) discard(1);
            if (choices.empty()) break;
            if (choices.front().stamp > target + skew_) {
                discard(0);
                continue;
            }
            if (choices.back().stamp < target) break;
            while (choices.size() > 1 &&
                   std::abs(choices[1].stamp - target) < std::abs(choices[0].stamp - target))
                discard(1);
            Pair result{std::move(anchors.front()), std::move(choices.front())};
            anchors.pop_front();
            choices.pop_front();
            return result;
        }
        return std::nullopt;
    }

    std::array<uint64_t, 2> dropped{};

private:
    int64_t skew_, age_, previous_now_ = 0;
    size_t capacity_;
    std::array<std::deque<Frame>, 2> streams_;
    std::array<int64_t, 2> last_{};

    void discard(size_t stream) {
        streams_[stream].pop_front();
        ++dropped[stream];
    }

    void expire(int64_t now) {
        if (now < previous_now_) {
            streams_ = {};
            last_ = {};
        }
        previous_now_ = now;
        for (size_t stream = 0; stream < 2; ++stream)
            while (!streams_[stream].empty() && now - streams_[stream].front().stamp > age_)
                discard(stream);
    }
};
}
