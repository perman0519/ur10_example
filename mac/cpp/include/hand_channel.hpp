#pragma once
#include "common.hpp"
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/write.hpp>

namespace ur10 {
// One client over a loopback SSH forward. Bound the work per tick and disconnect
// on backpressure instead of building a queue of stale robot commands.
class HandChannel {
    using Tcp = boost::asio::ip::tcp;
public:
    static constexpr unsigned short port = 9877;
    explicit HandChannel(Tcp::socket socket) : socket_(std::move(socket)) {
        socket_.set_option(Tcp::no_delay(true));
        socket_.non_blocking(true);
    }

    void send(const Json &message) {
        const std::string bytes = message.dump() + "\n";
        boost::asio::write(socket_, boost::asio::buffer(bytes));
    }

    std::optional<Json> latest() {
        char bytes[8192];
        boost::system::error_code error;
        const auto count = socket_.read_some(boost::asio::buffer(bytes), error);
        if (error == boost::asio::error::would_block || error == boost::asio::error::try_again) return {};
        if (error) throw boost::system::system_error(error);
        pending_.append(bytes, count);
        if (pending_.size() > sizeof(bytes) || socket_.available() >= sizeof(bytes))
            throw std::runtime_error("hand link backlog");
        std::optional<Json> latest;
        size_t begin = 0;
        for (;;) {
            const auto end = pending_.find('\n', begin);
            if (end == std::string::npos) break;
            auto frame = Json::parse(pending_.begin() + begin, pending_.begin() + end);
            // A stop in a coalesced batch must take precedence over all motion.
            if (!latest || (latest->value("op", "") != "halt" &&
                (latest->value("op", "") != "stop" || frame.value("op", "") == "halt")))
                latest = std::move(frame);
            begin = end + 1;
        }
        pending_.erase(0, begin);
        return latest;
    }

private:
    Tcp::socket socket_;
    std::string pending_;
};
}
