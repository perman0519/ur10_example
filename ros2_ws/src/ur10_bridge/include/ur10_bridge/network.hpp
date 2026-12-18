#pragma once
#include <netinet/in.h>
#include <optional>
#include <string>
#include <utility>

namespace bridge {
class Socket {
public:
    explicit Socket(int type, double timeout_s);
    ~Socket();
    Socket(const Socket &) = delete;
    Socket &operator=(const Socket &) = delete;

    void bind(const sockaddr_in &address);
    void connect(const sockaddr_in &address);
    void send(const std::string &text);
    void sendTo(const std::string &text, const sockaddr_in &address);
    std::optional<std::string> receive();  // empty after the timeout

private:
    int fd_;
};

sockaddr_in resolve(const std::string &host, int port, int tries = 1);
std::pair<bool, std::string> startPendantProgram(const std::string &ip);
}
