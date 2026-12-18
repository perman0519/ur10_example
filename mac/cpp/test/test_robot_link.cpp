// RobotLink against a small server that speaks like foxglove_bridge.
#include "cdr.hpp"
#include "robot_link.hpp"
#include <atomic>
#include <cstring>
#include <gtest/gtest.h>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>

using namespace ur10;
namespace asio = boost::asio;
namespace beast = boost::beast;

class Link : public testing::Test {
protected:
    using Socket = beast::websocket::stream<asio::ip::tcp::socket>;
    static constexpr uint32_t service = 7;

    void SetUp() override {
        link = std::make_unique<RobotLink>("ws://127.0.0.1:" + std::to_string(acceptor.local_endpoint().port()));
        connect();
        sendText({{"op", "advertise"}, {"channels", Json::array({{{"id", 3}, {"topic", "/mujoco/state"}, {"encoding", "cdr"},
                                                                  {"schemaName", string_schema}}})}});
        sendText({{"op", "advertiseServices"}, {"services", Json::array({{{"id", service}, {"name", "/mujoco/start_program"}}})}});
        ASSERT_EQ(Json::parse(receive())["op"], "advertise");
        ASSERT_EQ(Json::parse(receive())["op"], "subscribe");
        sendStatus({});
        ASSERT_TRUE(pollUntil([&] { return status.has_value(); }));
    }

    void connect() {
        socket = std::make_unique<Socket>(context);
        acceptor.accept(socket->next_layer());
        socket->accept();
    }

    std::string receive() {
        beast::flat_buffer buffer;
        socket->read(buffer);
        return beast::buffers_to_string(buffer.data());
    }

    void sendText(const Json &message) {
        socket->text(true);
        socket->write(asio::buffer(message.dump()));
    }

    void sendBinary(const std::string &packet) {
        socket->text(false);
        socket->write(asio::buffer(packet));
    }

    void sendStatus(Json fields) {
        Json values{{"goal", "idle"}, {"last_id", nullptr}, {"reply", nullptr}};
        values.update(fields.is_null() ? Json::object() : fields);
        std::string packet = publishString(1, Json{{"status", values}, {"now", 100.0}}.dump());
        packet.insert(5, 8, '\0');  // time stamp
        sendBinary(packet);
    }

    void sendReply(int64_t id, bool accepted, const std::string &reason) {
        sendStatus({{"last_id", id}, {"reply", {{"id", id}, {"accepted", accepted}, {"reason", reason}}}});
    }

    Json receiveCommand() {
        const std::string packet = receive();
        return Json::parse(Cdr(std::string_view(packet).substr(5)).string());
    }

    int64_t move() {
        EXPECT_EQ(link->send(motion), std::nullopt);
        return receiveCommand().at("id");
    }

    uint32_t startCall() {
        EXPECT_EQ(link->startProgram(), std::nullopt);
        const std::string packet = receive();
        uint32_t numbers[3];
        std::memcpy(numbers, packet.data() + 1, sizeof(numbers));
        EXPECT_EQ(packet[0], 2);
        EXPECT_EQ(numbers[0], service);
        EXPECT_EQ(packet.substr(13, numbers[2]), "cdr");
        return numbers[1];
    }

    void sendStarted(uint32_t call, bool started, const std::string &text) {
        const uint32_t numbers[] = {service, call, 3}, size = text.size() + 1;
        std::string packet(1, '\3');
        packet.append(reinterpret_cast<const char *>(numbers), sizeof(numbers)).append("cdr").append("\0\1\0\0", 4);
        packet.append({char(started), 0, 0, 0}).append(reinterpret_cast<const char *>(&size), 4).append(text).append(1, '\0');
        sendBinary(packet);
    }

    bool pollUntil(const std::function<bool()> &done, double seconds = 4) {
        for (const double end = wallTime() + seconds; wallTime() < end;) {
            if (auto update = link->poll(); update.status) status = update.status;
            if (done()) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return false;
    }

    std::string nextAnswer() {
        std::optional<std::string> answer;
        pollUntil([&] { return (answer = link->answer()).has_value(); });
        return answer.value_or("nothing");
    }

    const Json motion{{"cmd", "move"}, {"q", {0, 0, 0, 0, 0, 0}}};
    asio::io_context context;
    asio::ip::tcp::acceptor acceptor{context, {asio::ip::make_address("127.0.0.1"), 0}};
    std::unique_ptr<Socket> socket;
    std::unique_ptr<RobotLink> link;
    std::optional<Json> status;
};

TEST_F(Link, ReadsTheGripperOpening) {
    std::string packet = publishString(1, Json{{"q", {0, 0, 0, 0, 0, 0}}, {"grip", 0.042}, {"now", 100.0}}.dump());
    packet.insert(5, 8, '\0');
    sendBinary(packet);
    std::optional<double> grip;
    for (const double end = wallTime() + 4; !grip && wallTime() < end;) grip = link->poll().grip;
    EXPECT_EQ(grip, 0.042);
}

TEST_F(Link, RejectedMoveTellsWhy) {
    const int64_t id = move();
    EXPECT_TRUE(link->waiting());
    sendReply(id, false, "too fast");
    EXPECT_EQ(nextAnswer(), "REJECTED: too fast");
    EXPECT_FALSE(link->waiting());
}

TEST_F(Link, HandledIsNotAccepted) {
    const int64_t id = move();
    status.reset();
    sendStatus({{"last_id", id}, {"reply", {{"id", id - 1}, {"accepted", true}, {"reason", "older one"}}}});
    ASSERT_TRUE(pollUntil([&] { return status.has_value(); }));
    EXPECT_TRUE(link->waiting());
    EXPECT_NE(link->send(motion), std::nullopt);
    sendReply(id, true, "moving");
    EXPECT_EQ(nextAnswer(), "accepted: moving");
}

TEST_F(Link, MissingAnswerIsReported) {
    move();
    EXPECT_EQ(nextAnswer(), "NO ANSWER from the Jetson: the robot may still move");
    EXPECT_FALSE(link->waiting());
}

TEST_F(Link, StopIsRepeatedUntilConfirmed) {
    move();
    EXPECT_EQ(link->send({{"cmd", "stop"}}), std::nullopt);
    const Json first = receiveCommand();
    EXPECT_EQ(first["cmd"], "stop");
    EXPECT_TRUE(pollUntil([&] { return link->stopFailing(); }));
    EXPECT_EQ(receiveCommand()["id"], first["id"]);
    EXPECT_NE(link->send(motion), std::nullopt);
    sendStatus({{"last_id", first["id"]}});
    EXPECT_TRUE(pollUntil([&] { return !link->stopFailing(); }));
}

TEST_F(Link, StartsThePendantProgram) {
    sendStarted(startCall(), true, "pendant program started");
    EXPECT_EQ(nextAnswer(), "pendant program started -> press Enter again");
    const uint32_t call = startCall();
    EXPECT_NE(link->startProgram(), std::nullopt);
    sendStarted(call, false, "robot not ready");
    EXPECT_EQ(nextAnswer(), "pendant program NOT started: robot not ready");
    sendText({{"op", "serviceCallFailure"}, {"callId", startCall()}, {"message", "gone"}});
    EXPECT_EQ(nextAnswer(), "pendant program NOT started: gone");
}

TEST_F(Link, NothingIsSentWithoutAConnection) {
    startCall();
    socket->next_layer().close();
    EXPECT_EQ(nextAnswer(), "pendant program: connection lost before the answer");
    EXPECT_NE(link->send(motion), std::nullopt);
    EXPECT_NE(link->startProgram(), std::nullopt);
}

TEST_F(Link, StopSurvivesAReconnect) {
    socket->next_layer().close();
    ASSERT_TRUE(pollUntil([&] { return link->send(motion) != std::nullopt; }));
    EXPECT_NE(link->send({{"cmd", "stop"}}), std::nullopt);
    connect();
    ASSERT_EQ(Json::parse(receive())["op"], "advertise");
    link->poll();
    EXPECT_EQ(receiveCommand()["cmd"], "stop");
}
