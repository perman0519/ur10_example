#pragma once
#include <cstdint>
#include <memory>
#include <optional>
#include <stop_token>
#include <string>
#include <string_view>

namespace ur10 {
#ifdef UR10_ROS2
inline constexpr const char *default_url = "";  // native ROS 2 unless a Foxglove URL is supplied
#else
inline constexpr const char *default_url = "ws://127.0.0.1:8765";
#endif
inline constexpr const char *string_schema = "std_msgs/msg/String";

// One WebSocket connection to foxglove_bridge. One thread calls receive(), any thread may send.
class WebSocket {
public:
    struct Message {
        bool text;
        std::string data;
    };

    explicit WebSocket(const std::string &url);  // throws if the connection fails
    ~WebSocket();
    Message receive();  // throws when the connection is lost or silent for 5 s
    void sendText(std::string data);
    void sendBinary(std::string data);
    void cancel();  // receive() throws

private:
    struct State;
    std::unique_ptr<State> state_;
};

// Data of a subscribed topic inside a binary message.
struct TopicData {
    uint32_t subscription;
    std::string_view cdr;
};

struct ServiceResponse {
    uint32_t call;
    std::string_view cdr;
};

std::optional<TopicData> topicData(const std::string &message);
std::optional<ServiceResponse> serviceResponse(const std::string &message);
std::string subscribeRequest(uint32_t subscription, uint64_t channel);
std::string unsubscribeRequest(uint32_t subscription);
std::string publishString(uint32_t channel, const std::string &text);
std::string callTrigger(uint32_t service, uint32_t call);

void sleepUnlessStopped(std::stop_token stop, double seconds);
}
