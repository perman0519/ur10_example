#pragma once
#include "control_options.hpp"
#include "controller.hpp"
#include "object_memory.hpp"
#include "object_stream.hpp"
#include "pick_plan.hpp"
#include "robot_link.hpp"
#include "viewer.hpp"
#include <optional>
#include <thread>

namespace ur10 {
// The control program: shows the robot, previews the motion and sends it when Enter is pressed.
class ControlApp {
public:
    explicit ControlApp(ControlOptions options);
    void run() { viewer_.run([this] { loop(); }); }
    Viewer &viewer() { return viewer_; }

private:
    using Problem = std::optional<std::string>;

    struct RobotStatus {
        std::optional<bool> program_running;
        std::string goal = "-", message = "-";
        bool require_program = true, frozen = false;
        double max_velocity = 0.26;  // rad/s
        Json gripper;

        bool moving() const { return goal == "accepted" || goal == "executing"; }
    };

    void loop();
    void step();

    void readRobot();
    void readTerminal(std::stop_token stop);
    void chooseTarget(std::string text);
    void readObjects();
    Problem missingObject() const;

    void updateTarget();
    void followPlan();
    void drawObjects();
    Plan makePlan(const Joints &start);
    bool objectMoved();
    const Detection *findBox() const;
    std::vector<Footprint> obstacles(bool with_box) const;

    void handleKeys();
    Problem robotProblem();
    Problem sendPlan();
    void continueSequence();
    Problem sendTarget();
    Problem sendGrip();
    Problem gripperProblem() const;
    std::string gripperText() const;

    std::vector<Panel> panels() const;
    Panel statusPanel() const;
    Panel modePanel() const;
    Panel objectPanel() const;
    void moveBody(int mocap, const Vector3 &position, const std::array<double, 4> &rotation);

    bool planned() const { return options_.mode != Mode::manual; }
    bool vision() const { return options_.mode == Mode::vision; }
    bool fresh() const { return received_ && now_ - *received_ < 0.5; }
    bool objectFresh() const { return object_ && now_ - object_seen_ < 1.0; }
    bool listFresh() const { return now_ - listed_at_ < 1.0; }
    bool busy() const { return status_.moving() || link_.waiting(); }

    const ControlOptions options_;
    Controller controller_;
    PickPlanner planner_;
    Viewer viewer_;
    RobotLink link_;
    std::optional<ObjectStream> stream_;
    ObjectMemory memory_;

    double now_ = 0;
    std::optional<double> received_;
    RobotStatus status_;
    std::string note_ = "waiting for robot data...";
    bool initialized_ = false, dragging_ = false;
    double ik_error_ = 0;  // m
    double painted_ = 0;

    std::optional<Plan> plan_;
    std::optional<BoxMotion> box_motion_;
    double plan_started_ = 0;
    std::optional<double> measuring_;  // s, since when the robot rests above the object, 0 on the way
    std::string phase_ = "-";
    struct Place { Vector3 position; std::array<double, 4> rotation; };
    std::optional<Place> carried_;  // the object while the plan moves it

    std::vector<Detection> listed_;
    double listed_at_ = 0;
    std::string wanted_;                // class name or "any"
    std::optional<int64_t> chosen_;     // number of the chosen object
    std::optional<Detection> object_;   // what the robot goes to
    double object_seen_ = 0;

    int box_, box_geom_, object_marker_, object_geom_;
    std::array<int, 2> pads_;

    Mailbox<std::string> typed_;
    std::jthread terminal_;
};
}
