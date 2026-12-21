#pragma once
#include "common.hpp"
#include "text_panel.hpp"
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>
#include <mujoco/mujoco.h>

namespace mujoco {
class Simulate;
}

namespace ur10 {
// The MuJoCo window (the same one as mujoco.viewer.launch_passive in Python).
// macOS draws on the main thread only: run() draws there and calls the program on a second thread.
class Viewer {
public:
    Viewer(mjModel &model, mjData &data, const std::vector<int> &reserved_keys = {});
    ~Viewer();

    void run(const std::function<void()> &program);

    // For the program thread:
    bool running() const;
    std::unique_lock<std::recursive_mutex> lock();  // hold it while changing the model or data
    void sync();                                    // show the data, take over slider and mouse input
    void pace(double started);                      // wait until the next frame is due
    void showPanels(const std::vector<Panel> &panels);
    std::optional<int> nextKey() { return keys_.pop(); }
    bool spaceHeld() const;
    void pressKey(int key) { keys_.push(key); }
    void setCamera(const std::array<double, 3> &look_at, double distance, double azimuth, double elevation);

    mjvPerturb perturb{};
    mjvScene scene{};  // extra shapes to draw

private:
    void placeImages(const mjrRect &area, const std::vector<Panel> &panels);

    mjModel &model_;
    mjData &data_;
    mjvCamera camera_{};
    mjvOption options_{};
    Mailbox<int> keys_;
    std::atomic<int64_t> space_heartbeat_{0};
    std::unique_ptr<mujoco::Simulate> simulate_;

    PanelPainter painter_;
    std::vector<Panel> shown_;
    mjrRect shown_area_{};
    std::vector<std::pair<Panel, Image>> images_;
};
}
