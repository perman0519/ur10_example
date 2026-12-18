#include "hand_receiver.hpp"
#include "common.hpp"
#include <cerrno>
#include <ctime>
#include <netinet/in.h>
#include <sys/socket.h>
#include <system_error>
#include <unistd.h>

namespace ur10 {
double monotonicSeconds() {
    // Match Python time.monotonic() (mach_absolute_time on macOS).
    // libc++ steady_clock may include time asleep on Apple platforms.
#ifdef __APPLE__
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) * 1e-9;
#else
    timespec value{};
    clock_gettime(CLOCK_MONOTONIC, &value);
    return value.tv_sec + value.tv_nsec * 1e-9;
#endif
}

std::optional<HandSample> parseHand(std::string_view packet) {
    if (packet.find('\0') != std::string_view::npos) return {};
    try {
        const auto json = Json::parse(packet);
        if (json.at("version") != 1 || !json.at("version").is_number_integer() ||
            !json.at("seq").is_number_unsigned() || !json.at("tracking").is_boolean() ||
            (json.contains("track") && !json.at("track").is_number_unsigned())) return {};
        auto number = [](const Json &object, const char *key) {
            const auto &value = object.at(key);
            return value.is_number() ? value.get<double>() : std::numeric_limits<double>::quiet_NaN();
        };
        HandSample h;
        if (json.contains("camera_session")) {
            if (!json.at("camera_session").is_number_unsigned()) return {};
            h.camera_session = json.at("camera_session");
        }
        h.seq = json.at("seq");
        h.track = json.value("track", uint64_t{0});
        h.timestamp = number(json, "timestamp");
        h.confidence = number(json, "confidence");
        h.tracking = json.at("tracking");
        if (!(h.timestamp >= 0 && h.confidence >= 0 && h.confidence <= 1)) return {};
        if (!h.tracking) return h;
        const auto &hand = json.at("hand");
        h.x = number(hand, "x");
        h.y = number(hand, "y");
        h.scale = number(hand, "palm_scale");
        h.roll = number(hand, "roll");
        h.pinch = number(hand, "pinch_ratio");
        if (!(h.x >= 0 && h.x <= 1 && h.y >= 0 && h.y <= 1 && h.scale >= 0.025 && h.scale <= 0.65 &&
              std::abs(h.roll) <= pi && h.pinch >= 0 && h.pinch <= 3)) return {};
        return h;
    } catch (const Json::exception &) {
        return {};
    }
}

HandReceiver::HandReceiver(int port, double timeout, double confidence)
    : socket_(-1), timeout_(timeout), confidence_(confidence) {
    if (port < 0 || port > 65535 || !(timeout > 0 && confidence >= 0 && confidence <= 1))
        throw std::invalid_argument("invalid hand receiver settings");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(port);
    socket_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_ < 0) throw std::system_error(errno, std::generic_category(), "UDP socket");
    if (bind(socket_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
        const int error = errno;
        close(socket_);
        throw std::system_error(error, std::generic_category(), "bind 127.0.0.1:" + std::to_string(port));
    }
}

HandReceiver::~HandReceiver() { close(socket_); }

int HandReceiver::port() const {
    sockaddr_in address{};
    socklen_t length = sizeof(address);
    if (getsockname(socket_, reinterpret_cast<sockaddr *>(&address), &length) < 0)
        throw std::system_error(errno, std::generic_category(), "UDP port");
    return ntohs(address.sin_port);
}

HandInput HandReceiver::poll(double now) {
    bool interrupted = last_ && now - received_ >= timeout_;
    // Bound the work even if a sender floods the loopback socket.
    for (int count = 0; count < 512; ++count) {
        char bytes[2049];
        const auto size = recv(socket_, bytes, sizeof(bytes), MSG_DONTWAIT);
        if (size < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            if (errno == EINTR) continue;
            throw std::system_error(errno, std::generic_category(), "UDP receive");
        }
        if (size == sizeof(bytes)) continue;
        auto sample = parseHand({bytes, static_cast<size_t>(size)});
        if (!sample || now - sample->timestamp >= timeout_ || sample->timestamp > now + 0.005 ||
            (last_ && (sample->seq <= last_->seq || sample->timestamp <= last_->timestamp))) continue;
        if (sample->confidence < confidence_) sample->tracking = false;
        if (!sample->tracking || (last_ && (last_->track != sample->track ||
            sample->timestamp - last_->timestamp >= timeout_))) interrupted = true;
        last_ = sample;
        received_ = now;
    }
    if (!last_ || now - received_ >= timeout_ || now - last_->timestamp >= timeout_) return {{}, true};
    return {last_, interrupted};
}
}
