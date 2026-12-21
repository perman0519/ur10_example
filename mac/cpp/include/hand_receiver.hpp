#pragma once
#include <cstdint>
#include <optional>
#include <string_view>

namespace ur10 {
double monotonicSeconds();

struct HandSample {
    uint64_t seq = 0, track = 0, camera_session = 0;
    double timestamp = 0, confidence = 0;
    bool tracking = false;
    double x = 0, y = 0, scale = 0, roll = 0, pinch = 0;
};

std::optional<HandSample> parseHand(std::string_view packet);

struct HandInput {
    std::optional<HandSample> latest;
    bool interrupted = false;  // Loss anywhere in the batch must disarm the controller.
};

class HandReceiver {
public:
    HandReceiver(int port, double timeout, double confidence);
    ~HandReceiver();
    HandReceiver(const HandReceiver &) = delete;
    HandReceiver &operator=(const HandReceiver &) = delete;
    int port() const;
    HandInput poll(double now);

private:
    int socket_;
    double timeout_, confidence_, received_ = 0;
    std::optional<HandSample> last_;
};
}
