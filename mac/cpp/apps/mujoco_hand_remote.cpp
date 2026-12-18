#include "hand_channel.hpp"
#include "hand_control.hpp"
#include "viewer.hpp"
#include <cstdlib>
#include <format>
#include <fstream>
#include <iostream>
#include <thread>
#include <GLFW/glfw3.h>

using namespace ur10;

namespace {
std::string xyz(const Vector3 &v) {
    return std::format("{:+.3f} {:+.3f} {:+.3f}", v.x(), v.y(), v.z());
}

void run(bool mock, uint64_t session) {
    const auto settings = HandSettings::read(Json::parse(std::ifstream(HAND_CONFIG)));
    HandReceiver receiver(settings.port, 0.1, std::max(0.6, settings.confidence));
    Controller robot(0.05, true, true);
    auto &model = robot.model();
    const int marker = findId(model, mjOBJ_BODY, "ik_target");
    model.geom_size[3 * model.body_geomadr[marker]] = 0.017;
    Viewer viewer(model, robot.data(), {GLFW_KEY_SPACE, 'G', 'X', 'T', 'D', 'R', 'C', GLFW_KEY_ESCAPE});
    viewer.run([&] {
        viewer.setCamera({-0.3, 0, 0.5}, 2.65, -60, -20);
        boost::asio::io_context io;
        boost::asio::ip::tcp::socket socket(io);
        socket.connect({boost::asio::ip::address_v4::loopback(), HandChannel::port});
        HandChannel link(std::move(socket));
        Json state;
        bool grip = true, armed = false;
        uint64_t epoch = 0, sent_seq = 0;
        double sent_tick = -1;
        double received = monotonicSeconds(), paint = 0;
        while (viewer.running()) {
            const double now = monotonicSeconds();
            auto update = link.latest();
            if (update) {
                state = std::move(*update);
                if (state.at("mock") != mock) throw std::runtime_error("Jetson / Mac mode mismatch");
                received = now;
                if (state.at("epoch") != epoch) armed = false;
                epoch = state.at("epoch");
            }
            if (now - received > (state.empty() ? 2.0 : 0.12)) throw std::runtime_error("no fresh Jetson feedback; check stop locally");
            const auto input = receiver.poll(now);
            const auto &h = input.latest;
            const bool tracking = h && h->tracking && !input.interrupted && h->camera_session == session;
            bool press = false, released = false, halt = false, quit = false;
            while (auto key = viewer.nextKey()) {
                if (*key == GLFW_KEY_ESCAPE) quit = true;
                if (*key == 'X') halt = true;
                if (*key == 'G' && !armed && !viewer.spaceHeld()) grip = !grip;
                if (*key == GLFW_KEY_SPACE) press = true;
                if (*key == -GLFW_KEY_SPACE) released = true;
            }
            const bool feedback_late = now - received > 0.08;
            if (halt || quit || released || !tracking || !viewer.spaceHeld() || feedback_late) {
                if (armed || halt || quit)
                    link.send({{"op", halt ? "halt" : "stop"}, {"lost", !tracking}, {"feedback_late", feedback_late}});
                armed = false;
                if (quit) break;
            } else if (press && !state.empty() && state.at("ready") == true && state.at("active") == false) {
                armed = true;
            }
            // Use each echo once. If a new frame arrives between feedback ticks,
            // send it immediately using the latest unused echo.
            if (armed && h->seq != sent_seq && state.at("tick").get<double>() > sent_tick) {
                sent_tick = state.at("tick");
                sent_seq = h->seq;
                link.send({{"op", state.at("active") == true ? "follow" : "arm"}, {"epoch", epoch},
                           {"mock", mock}, {"tick", sent_tick}, {"age", std::max(0.0, now - h->timestamp)},
                           {"seq", h->seq}, {"track", h->track}, {"grip", grip}, {"x", h->x}, {"y", h->y},
                           {"pinch", h->pinch}});
            }
            if (update) {
                const bool synced = state.contains("q");
                const bool active = state.at("active");
                Vector3 goal = Vector3::Zero();
                if (synced) {
                    const auto lock = viewer.lock();
                    robot.setTarget(Joints(state.at("q").get<std::array<double, 6>>().data()));
                    robot.setTargetWidth(state.at("width"));
                    robot.apply();
                    robot.snapMarker();
                    goal = state.contains("goal") ? Vector3(state.at("goal").get<std::array<double, 3>>().data())
                                                  : robot.tool();
                    mju_copy3(robot.data().mocap_pos + 3 * model.body_mocapid[marker], goal.data());
                    mj_kinematics(&model, &robot.data());
                }
                viewer.sync();
                if (now >= paint) {
                    Panel panel{Corner::top_left, {
                        {"HAND 2D", mock ? "JETSON MOCK" : "REAL ROBOT"},
                        {tracking ? "TRACKING" : "LOST", state.at("locked") == true ? "STOP LOCKED" :
                            active ? "FOLLOWING" : state.at("ready") == true ? "READY" : "WAIT"},
                        {"TCP m", synced ? xyz(robot.tool()) : "no feedback"},
                        {"Target m", synced ? xyz(goal) : "-"},
                        {"RG2", std::format("{:.1f} mm  {}", 1000 * robot.targetWidth(), grip ? "ON" : "HOLD")},
                        {"Pinch", tracking ? std::format("{:.1f} mm", 100 * std::clamp((h->pinch - 0.12) / 0.93, 0., 1.)) : "-"},
                        {"IK mm", std::format("{:.3f}", 1000 * state.at("ik").get<double>())}
                    }};
                    for (const auto &line : wrap(state.at("reason").get<std::string>(), 32))
                        panel.rows.emplace_back("Jetson", line);
                    viewer.showPanels({panel, {Corner::bottom_left, {{"Space", "hold to move / release to stop"},
                        {"X", "latch stop   G grip   Esc quit"}}}});
                    paint = now + 0.08;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        link.send({{"op", "stop"}});
    });
}
}

int main(int argc, char **argv) {
    try {
        if (argc != 2 || (std::string_view(argv[1]) != "--jetson-mock" && std::string_view(argv[1]) != "--jetson-real"))
            throw std::runtime_error("choose --jetson-mock or --jetson-real");
        const bool mock = std::string_view(argv[1]) == "--jetson-mock";
        const char *value = std::getenv("HAND_CAMERA_SESSION");
        const uint64_t session = value ? std::stoull(value) : 0;
        if (!mock && !session) throw std::runtime_error("use run_hand_teleop.sh --jetson-real");
        run(mock, session);
    } catch (const std::exception &error) {
        std::cerr << "mujoco_hand_remote: " << error.what() << "\n";
        return 2;
    }
}
