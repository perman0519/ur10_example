#include "ur10_bridge/network.hpp"
#include <cctype>
#include <cerrno>
#include <chrono>
#include <format>
#include <system_error>
#include <thread>
#include <vector>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

namespace bridge {
namespace {
constexpr int dashboard_port = 29999;

void check(ssize_t result, const char *action) {
    if (result < 0) throw std::system_error(errno, std::generic_category(), action);
}

const sockaddr *generic(const sockaddr_in &address) {
    return reinterpret_cast<const sockaddr *>(&address);
}
}

Socket::Socket(int type, double timeout_s) : fd_(::socket(AF_INET, type, 0)) {
    check(fd_, "socket");
    timeval timeout{};
    timeout.tv_sec = static_cast<time_t>(timeout_s);
    timeout.tv_usec = static_cast<suseconds_t>((timeout_s - timeout.tv_sec) * 1e6);
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    ::setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
}

Socket::~Socket() {
    ::close(fd_);
}

void Socket::bind(const sockaddr_in &address) {
    check(::bind(fd_, generic(address), sizeof(address)), "bind");
}

void Socket::connect(const sockaddr_in &address) {
    check(::connect(fd_, generic(address), sizeof(address)), "connect");
}

void Socket::send(const std::string &text) {
    check(::send(fd_, text.data(), text.size(), MSG_NOSIGNAL), "send");
}

void Socket::sendTo(const std::string &text, const sockaddr_in &address) {
    ::sendto(fd_, text.data(), text.size(), 0, generic(address), sizeof(address));
}

std::optional<std::string> Socket::receive() {
    std::vector<char> buffer(65535);
    const ssize_t size = ::recv(fd_, buffer.data(), buffer.size(), 0);
    if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return std::nullopt;
    check(size, "receive");
    return std::string(buffer.data(), size);
}

sockaddr_in resolve(const std::string &host, int port, int tries) {
    addrinfo hints{};
    hints.ai_family = AF_INET;
    for (int attempt = 0; attempt < tries; ++attempt) {
        if (attempt) std::this_thread::sleep_for(std::chrono::seconds(1));
        addrinfo *found = nullptr;
        if (::getaddrinfo(host.c_str(), nullptr, &hints, &found) != 0) continue;
        sockaddr_in address = *reinterpret_cast<sockaddr_in *>(found->ai_addr);
        ::freeaddrinfo(found);
        address.sin_port = htons(static_cast<uint16_t>(port));
        return address;
    }
    throw std::runtime_error("cannot resolve " + host);
}

std::pair<bool, std::string> startPendantProgram(const std::string &ip) {
    auto ask = [&](const std::string &command) {
        Socket dashboard(SOCK_STREAM, 2.0);
        dashboard.connect(resolve(ip, dashboard_port));
        dashboard.receive();
        dashboard.send(command + "\n");
        auto reply = dashboard.receive();
        if (!reply) throw std::runtime_error("no answer to " + command);
        while (!reply->empty() && std::isspace(static_cast<unsigned char>(reply->back()))) reply->pop_back();
        return *reply;
    };
    try {
        const auto mode = ask("robotmode"), safety = ask("safetymode");
        if (mode.find("RUNNING") == std::string::npos)
            return {false, std::format("robot not ready ({}): power on + release brakes on the pendant", mode)};
        if (safety.find("NORMAL") == std::string::npos)
            return {false, safety + ": clear the stop on the pendant"};
        ask("close popup");
        const auto reply = ask("play");
        if (reply.starts_with("Starting") || reply.starts_with("starting"))
            return {true, "pendant program started"};
        return {false, std::format("play failed: {} (press Play on the pendant)", reply)};
    } catch (const std::exception &error) {
        return {false, std::format("dashboard server {}:{} not reachable ({})", ip, dashboard_port, error.what())};
    }
}
}
