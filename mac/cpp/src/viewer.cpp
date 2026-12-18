#include "viewer.hpp"
#include <algorithm>
#include <array>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <GLFW/glfw3.h>
#include <glfw_adapter.h>
#include <simulate.h>

namespace ur10 {
namespace {
constexpr double frame_period = 1.0 / 30;
constexpr double draw_gap = 0.004;  // s per frame in which the lock is free: enough to start one redraw
constexpr int gap = 12;             // px around the panels
constexpr int max_shapes = 200;

int64_t millis() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

class KeyAdapter : public mujoco::GlfwAdapter {
public:
    KeyAdapter(Mailbox<int> &keys, const std::vector<int> &reserved, std::atomic<int64_t> &heartbeat)
        : keys_(keys), reserved_(reserved), heartbeat_(heartbeat) {}

    void PollEvents() override {
        GlfwAdapter::PollEvents();
        if (holding_) heartbeat_ = millis();
    }

protected:
    void OnKey(int key, int scancode, int action) override {
        if (std::ranges::find(reserved_, key) != reserved_.end()) {
            if (key == GLFW_KEY_SPACE) {
                if (action == GLFW_REPEAT) return;
                holding_ = action == GLFW_PRESS;
                // GLFW synthesizes key releases when a window loses focus.
                heartbeat_ = holding_ ? millis() : 0;
                if (!holding_) keys_.push(-key);
            }
            if (IsKeyDownEvent(action)) keys_.push(key);
            return;
        }
        GlfwAdapter::OnKey(key, scancode, action);
        if (IsKeyDownEvent(action)) keys_.push(last_key_);
    }

private:
    Mailbox<int> &keys_;
    std::vector<int> reserved_;
    std::atomic<int64_t> &heartbeat_;
    bool holding_ = false;
};

void sleepFor(double seconds) {
    if (seconds > 0) std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

bool sameArea(const mjrRect &first, const mjrRect &second) {
    return std::memcmp(&first, &second, sizeof(mjrRect)) == 0;
}
}

Viewer::Viewer(mjModel &model, mjData &data, const std::vector<int> &reserved_keys)
    : model_(model), data_(data) {
    if (!glfwInit()) throw std::runtime_error("cannot open a window (GLFW)");
    mjv_defaultPerturb(&perturb);
    mjv_defaultCamera(&camera_);
    mjv_defaultOption(&options_);
    mjv_defaultScene(&scene);
    mjv_makeScene(&model_, &scene, max_shapes);
    simulate_ = std::make_unique<mujoco::Simulate>(std::make_unique<KeyAdapter>(keys_, reserved_keys, space_heartbeat_), &camera_, &options_,
                                                   &perturb, true);
    simulate_->user_scn = &scene;
}

Viewer::~Viewer() {
    simulate_.reset();
    mjv_freeScene(&scene);
    glfwTerminate();
}

void Viewer::run(const std::function<void()> &program) {
    std::exception_ptr failure;
    std::thread thread([&] {
        try {
            simulate_->Load(&model_, &data_, "");
            program();
        } catch (...) {
            failure = std::current_exception();
        }
        int running = 0;
        simulate_->exitrequest.compare_exchange_strong(running, 1);
    });
    simulate_->RenderLoop();
    thread.join();
    if (failure) std::rethrow_exception(failure);
}

bool Viewer::spaceHeld() const {
    const int64_t stamp = space_heartbeat_;
    return stamp && millis() - stamp < 100;
}

bool Viewer::running() const {
    return simulate_->exitrequest.load() == 0;
}

std::unique_lock<std::recursive_mutex> Viewer::lock() {
    return std::unique_lock<std::recursive_mutex>(simulate_->mtx);
}

void Viewer::sync() {
    const auto guard = lock();
    if (running()) simulate_->Sync();
}

void Viewer::pace(double started) {
    {
        const auto guard = lock();
        sleepFor(frame_period - draw_gap - (wallTime() - started));
    }
    sleepFor(draw_gap);
}

void Viewer::setCamera(const std::array<double, 3> &look_at, double distance, double azimuth, double elevation) {
    const auto guard = lock();
    std::ranges::copy(look_at, camera_.lookat);
    camera_.distance = distance;
    camera_.azimuth = azimuth;
    camera_.elevation = elevation;
}

void Viewer::showPanels(const std::vector<Panel> &panels) {
    const mjrRect area = simulate_->uistate.rect[3];
    if (area.width < 100 || (sameArea(area, shown_area_) && panels == shown_)) return;
    while (simulate_->newimagerequest.load() != 0) {
        if (!running()) return;
        std::this_thread::yield();
    }
    placeImages(area, panels);
    simulate_->newimagerequest.store(1);
    shown_ = panels;
    shown_area_ = area;
}

void Viewer::placeImages(const mjrRect &area, const std::vector<Panel> &panels) {
    if (area.height != shown_area_.height) images_.clear();
    painter_.setSize(std::max(12, static_cast<int>(std::lround(area.height / 52.0))));
    std::vector<std::pair<Panel, Image>> images;
    std::vector<mjrRect> top;
    for (const auto &panel : panels) {
        const auto known = std::ranges::find(images_, panel, &std::pair<Panel, Image>::first);
        images.emplace_back(panel, known != images_.end() ? std::move(known->second) : painter_.paint(panel));
        const Image &image = images.back().second;

        mjrRect place;
        place.width = std::min(image.width, area.width - 2 * gap);
        place.height = std::min(image.height, area.height - 2 * gap);
        if (place.width <= 0 || place.height <= 0) continue;
        place.left = panel.corner == Corner::top_right ? area.width - place.width - gap : gap;
        place.bottom = panel.corner == Corner::bottom_left ? gap : area.height - place.height - gap;
        if (panel.corner != Corner::bottom_left) {
            for (const auto &other : top)
                if (place.left < other.left + other.width + gap && other.left < place.left + place.width + gap)
                    place.bottom = std::min(place.bottom, other.bottom - place.height - gap);
            place.bottom = std::max(place.bottom, 0);
            top.push_back(place);
        }
        const size_t row_size = 3 * static_cast<size_t>(place.width);
        auto pixels = std::make_unique<unsigned char[]>(row_size * place.height);
        for (int row = 0; row < place.height; ++row)  // OpenGL wants the bottom row first
            std::copy_n(&image.rgb[3 * static_cast<size_t>(image.width) * row], row_size,
                        &pixels[row_size * (place.height - 1 - row)]);
        place.left += area.left;
        place.bottom += area.bottom;
        simulate_->user_images_new_.emplace_back(place, std::move(pixels));
    }
    images_ = std::move(images);
}
}
