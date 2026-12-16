#include "foxglove.hpp"
#include "common.hpp"
#include <condition_variable>
#include <deque>
#include <boost/asio/connect.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/post.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>

namespace ur10 {
namespace {
namespace asio = boost::asio;
namespace beast = boost::beast;
namespace websocket = beast::websocket;
using boost::system::error_code;

constexpr auto timeout = std::chrono::seconds(5);

template <class Value>
void append(std::string &packet, Value value) {
    packet.append(reinterpret_cast<const char *>(&value), sizeof(value));
}

uint32_t number(const std::string &message, size_t offset) {
    uint32_t value;
    std::memcpy(&value, message.data() + offset, sizeof(value));
    return value;
}
}

struct WebSocket::State {
    asio::io_context context;
    websocket::stream<beast::tcp_stream> stream{context};
    std::deque<Message> outgoing;

    void finish(const std::optional<error_code> &result) {
        while (!result)
            if (!context.run_one()) throw std::runtime_error("connection canceled");
        if (*result) throw std::runtime_error(result->message());
    }

    void send(Message message) {
        asio::post(context, [this, message = std::move(message)]() mutable {
            outgoing.push_back(std::move(message));
            if (outgoing.size() == 1) write();
        });
    }

    void write() {
        stream.text(outgoing.front().text);
        stream.async_write(asio::buffer(outgoing.front().data), [this](error_code error, size_t) {
            outgoing.pop_front();
            if (!error && !outgoing.empty()) write();
        });
    }
};

WebSocket::WebSocket(const std::string &url) : state_(std::make_unique<State>()) {
    constexpr std::string_view scheme = "ws://";
    if (!url.starts_with(scheme)) throw std::invalid_argument("expected ws://host:port, got " + url);
    const std::string address = url.substr(scheme.size(), url.find('/', scheme.size()) - scheme.size());
    const size_t colon = address.rfind(':');
    const std::string host = address.substr(0, colon);
    const std::string port = colon == std::string::npos ? "80" : address.substr(colon + 1);

    auto &stream = state_->stream;
    const auto endpoints = asio::ip::tcp::resolver(state_->context).resolve(host, port);
    std::optional<error_code> result;
    beast::get_lowest_layer(stream).expires_after(timeout);
    beast::get_lowest_layer(stream).async_connect(
        endpoints, [&](error_code error, const asio::ip::tcp::endpoint &) { result = error; });
    state_->finish(result);
    beast::get_lowest_layer(stream).expires_never();
    beast::get_lowest_layer(stream).socket().set_option(asio::ip::tcp::no_delay(true));

    stream.set_option(websocket::stream_base::timeout{timeout, timeout, false});
    stream.set_option(websocket::stream_base::decorator([](websocket::request_type &request) {
        request.set(beast::http::field::sec_websocket_protocol, "foxglove.sdk.v1");
    }));
    stream.read_message_max(64 << 20);
    result.reset();
    stream.async_handshake(address, "/", [&](error_code error) { result = error; });
    state_->finish(result);
}

WebSocket::~WebSocket() = default;

WebSocket::Message WebSocket::receive() {
    beast::flat_buffer buffer;
    std::optional<error_code> result;
    state_->stream.async_read(buffer, [&](error_code error, size_t) { result = error; });
    state_->finish(result);
    return {state_->stream.got_text(), beast::buffers_to_string(buffer.data())};
}

void WebSocket::sendText(std::string data) {
    state_->send({true, std::move(data)});
}

void WebSocket::sendBinary(std::string data) {
    state_->send({false, std::move(data)});
}

void WebSocket::cancel() {
    state_->context.stop();
}

std::optional<TopicData> topicData(const std::string &message) {
    if (message.size() < 13 || message[0] != 1) return std::nullopt;
    return TopicData{number(message, 1), std::string_view(message).substr(13)};
}

std::optional<ServiceResponse> serviceResponse(const std::string &message) {
    if (message.size() < 13 || message[0] != 3) return std::nullopt;
    const size_t encoding = number(message, 9);
    if (message.size() - 13 < encoding) return std::nullopt;
    return ServiceResponse{number(message, 5), std::string_view(message).substr(13 + encoding)};
}

std::string subscribeRequest(uint32_t subscription, uint64_t channel) {
    const Json entry{{"id", subscription}, {"channelId", channel}};
    return Json{{"op", "subscribe"}, {"subscriptions", Json::array({entry})}}.dump();
}

std::string unsubscribeRequest(uint32_t subscription) {
    return Json{{"op", "unsubscribe"}, {"subscriptionIds", Json::array({subscription})}}.dump();
}

std::string publishString(uint32_t channel, const std::string &text) {
    std::string packet(1, '\x01');
    append(packet, channel);
    packet.append("\x00\x01\x00\x00", 4);
    append(packet, static_cast<uint32_t>(text.size() + 1));
    packet += text;
    packet += '\0';
    return packet;
}

std::string callTrigger(uint32_t service, uint32_t call) {
    std::string packet(1, '\x02');
    append(packet, service);
    append(packet, call);
    append(packet, uint32_t(3));
    packet += "cdr";
    packet.append("\x00\x01\x00\x00\x00", 5);
    return packet;
}

void sleepUnlessStopped(std::stop_token stop, double seconds) {
    std::mutex mutex;
    std::condition_variable_any wake;
    std::unique_lock lock(mutex);
    wake.wait_for(lock, stop, std::chrono::duration<double>(seconds), [] { return false; });
}
}
