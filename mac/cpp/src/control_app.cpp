#include "control_app.hpp"
#include <algorithm>
#include <cctype>
#include <format>
#include <iostream>
#include <poll.h>
#include <unistd.h>

namespace ur10 {
namespace {
constexpr int key_enter = 257, key_keypad_enter = 335, key_space = 32, key_backtick = 96;
constexpr double panel_period = 0.2;  // s
constexpr double settle_time = 1.0, measure_time = 8.0;  // s
const std::string frozen_text = "robot data frozen (brakes on? driver lost RTDE -> ./restart_robot.sh)";

std::string describe(const Detection &object) {
    if (object.name) return std::format("{} {:.2f}", *object.name, object.confidence);
    return object.judged ? "unknown" : "?";
}

double millimetres(double metres) {
    return metres * 1000;
}
}

ControlApp::ControlApp(ControlOptions options)
    : options_(std::move(options)), controller_(options_.lowest, options_.gripper),
      planner_(controller_, {Vector3(options_.pick.data()), radians(options_.turn), options_.lift, options_.cycles,
                             options_.cart_speed, options_.object}),
      viewer_(controller_.model(), controller_.data()), link_(options_.url), wanted_(options_.target) {
    controller_.setRealWidth(options_.opening);
    const mjModel &model = controller_.model();
    auto mocap = [&](const char *name) { return model.body_mocapid[findId(model, mjOBJ_BODY, name)]; };
    box_ = mocap("demo_box");
    box_geom_ = model.body_geomadr[findId(model, mjOBJ_BODY, "demo_box")];
    pads_ = {mocap("demo_pad_a"), mocap("demo_pad_b")};
    object_marker_ = mocap("vision_obj");
    object_geom_ = findId(model, mjOBJ_GEOM, "vision_obj");
    if (!vision()) return;
    stream_.emplace(options_.url);
    terminal_ = std::jthread([this](std::stop_token stop) { readTerminal(stop); });
    std::cout << "choose the target: type a number (list at the top right of the window), a class name or \"any\", "
                 "then Return" << std::endl;
}

void ControlApp::loop() {
    viewer_.setCamera({-0.3, 0, 0.6}, 3.2, -60, -20);
    while (viewer_.running()) step();
}

void ControlApp::step() {
    now_ = wallTime();
    readRobot();
    while (auto text = typed_.pop()) chooseTarget(*text);
    readObjects();
    {
        const auto guard = viewer_.lock();
        if (fresh() && !initialized_) {
            controller_.resetTarget();
            initialized_ = true;
            note_ = planned() ? "DEMO preview from current pose: Enter = play on robot"
                              : "ready: move sliders or drag the orange ball, Enter = send";
        }
        if (vision()) drawObjects();
        updateTarget();
        handleKeys();
        continueSequence();
    }
    viewer_.sync();
    if (now_ - painted_ >= panel_period) {
        painted_ = now_;
        viewer_.showPanels(panels());
    }
    viewer_.pace(now_);
}

// ---------------- input ----------------
void ControlApp::readRobot() {
    const auto [joints, grip, status] = link_.poll();
    if (joints) {
        controller_.setReal(*joints);
        received_ = now_;
    }
    if (grip) controller_.setRealWidth(*grip);
    if (status) {
        const Json running = status->value("program_running", Json());
        status_.program_running = running.is_boolean() ? std::optional(running.get<bool>()) : std::nullopt;
        status_.goal = status->value("goal", "-");
        status_.message = status->value("msg", "-");
        status_.require_program = status->value("require_program", true);
        status_.frozen = status->value("frozen", false);
        status_.max_velocity = status->value("max_joint_vel", 0.26);
        status_.gripper = status->value("gripper", Json());
    }
    while (auto answer = link_.answer()) {
        note_ = *answer;
        std::cout << note_ << std::endl;
    }
    if (link_.stopFailing()) note_ = "STOP NOT CONFIRMED by the Jetson: USE THE E-STOP";
}

void ControlApp::readTerminal(std::stop_token stop) {
    std::string line;
    while (!stop.stop_requested()) {
        pollfd input{STDIN_FILENO, POLLIN, 0};
        if (::poll(&input, 1, 200) <= 0) continue;
        char buffer[256];
        const ssize_t size = ::read(STDIN_FILENO, buffer, sizeof(buffer));
        if (size <= 0) return;
        for (char letter : std::string_view(buffer, size)) {
            if (letter == '\n') typed_.push(std::exchange(line, {}));
            else line += static_cast<char>(std::tolower(static_cast<unsigned char>(letter)));
        }
    }
}

void ControlApp::chooseTarget(std::string text) {
    std::erase_if(text, [](unsigned char letter) { return letter == '\r' || letter == '\t'; });
    text.erase(0, std::min(text.find_first_not_of(' '), text.size()));
    text.erase(text.find_last_not_of(' ') + 1);
    const bool digits = !text.empty() && std::ranges::all_of(text, [](unsigned char letter) { return std::isdigit(letter); });
    const auto found = std::ranges::find_if(listed_, [&](const Detection &object) {
        return listFresh() && std::to_string(object.id) == text;
    });
    if (found != listed_.end()) {
        chosen_ = found->id;
        object_ = *found;
        object_seen_ = now_;
        note_ = std::format("target: #{} ({:.0f}, {:.0f}) mm", text, millimetres(found->x), millimetres(found->y));
    } else if (digits) {
        note_ = "no object #" + text + " (see the list at the top right)";
    } else if (!text.empty()) {
        wanted_ = text == "all" ? "any" : text;
        chosen_.reset();
        object_.reset();
        note_ = "target: " + wanted_;
    }
    std::cout << note_ << std::endl;
}

void ControlApp::readObjects() {
    if (!stream_) return;
    const auto found = stream_->poll();
    if (!found) return;
    const ObjectMemory::View view{
        .hidden = [&](const Footprint &object) {
            return controller_.hides(stream_->camera(depth_camera_frame), object);
        },
        .clear = [&](const Outline &outline) {
            const auto camera = stream_->camera(outline.camera == "C920" ? webcam_frame : depth_camera_frame);
            return camera && !controller_.blocks(*camera, outline);
        },
        .labelled = stream_->labelled(), .depth_live = stream_->depthLive()};
    const auto renamed = memory_.update(*found, view, now_);
    listed_ = memory_.objects();
    listed_at_ = now_;
    auto rename = [&](int64_t &number) {
        if (const auto entry = renamed.find(number); entry != renamed.end()) number = entry->second;
    };
    if (chosen_) rename(*chosen_);
    if (object_) rename(object_->id);

    const auto keep = chosen_ ? chosen_ : object_ ? std::optional(object_->id) : std::nullopt;
    const Detection *best = nullptr;
    for (const auto &object : listed_) {
        if (!chosen_ && wanted_ != "any" && object.name != wanted_) continue;
        if (object.id == keep) {
            best = &object;
            break;
        }
        if (!chosen_ && (!best || object.observations > best->observations)) best = &object;
    }
    if (!best) return;
    object_ = *best;
    object_seen_ = now_;
}

ControlApp::Problem ControlApp::missingObject() const {
    if (!vision() || objectFresh()) return std::nullopt;
    if (!listFresh()) return "no detections (" + stream_->note() + ")";
    if (chosen_) return std::format("object #{} not seen (type another number)", *chosen_);
    if (listed_.empty() || wanted_ == "any") return "no object on the table";
    if (stream_->labelled()) return std::format("no {} among {} object(s)", wanted_, listed_.size());
    return "no " + wanted_ + ": classifier not running (./run_vision.sh on the Jetson), or type \"any\"";
}

// ---------------- scene ----------------
void ControlApp::moveBody(int mocap, const Vector3 &position, const std::array<double, 4> &rotation) {
    mju_copy3(controller_.data().mocap_pos + 3 * mocap, position.data());
    std::ranges::copy(rotation, controller_.data().mocap_quat + 4 * mocap);
}

// Boxes of the measured size: pink = target, grey = the other objects, faint = hidden.
void ControlApp::drawObjects() {
    std::optional<Detection> shown;
    if (busy() && plan_) shown = plan_->object;
    else if (objectFresh()) shown = object_;
    if (shown) {
        mjModel &model = controller_.model();
        const double size[] = {shown->length / 2, shown->width / 2, shown->z / 2};
        mju_copy3(model.geom_size + 3 * object_geom_, size);
        model.geom_rgba[4 * object_geom_ + 3] = shown->hidden ? 0.4f : 0.85f;
        if (carried_) moveBody(object_marker_, carried_->position, carried_->rotation);
        else moveBody(object_marker_, {shown->x, shown->y, shown->z / 2},
                      {std::cos(shown->yaw / 2), 0, 0, std::sin(shown->yaw / 2)});
    } else {
        moveBody(object_marker_, {0, 0, -5}, {1, 0, 0, 0});
    }
    mjvScene &scene = viewer_.scene;
    scene.ngeom = 0;
    if (listFresh())
        for (const auto &object : listed_) {
            if ((shown && object.id == shown->id) || scene.ngeom == scene.maxgeom) continue;
            const double cosine = std::cos(object.yaw), sine = std::sin(object.yaw);
            const double size[] = {object.length / 2, object.width / 2, object.z / 2};
            const double position[] = {object.x, object.y, object.z / 2};
            const double rotation[] = {cosine, -sine, 0, sine, cosine, 0, 0, 0, 1};
            const float color[] = {0.6f, 0.6f, 0.65f, object.hidden ? 0.3f : 0.8f};
            mjv_initGeom(&scene.geoms[scene.ngeom++], mjGEOM_BOX, size, position, rotation, color);
        }
    if (!busy() && !objectFresh()) {
        plan_.reset();
        if (controller_.real()) controller_.setTarget(*controller_.real());
    }
}

void ControlApp::updateTarget() {
    const bool dragging = controller_.markerSelected(viewer_.perturb);
    if (planned()) {
        followPlan();
        controller_.apply();
    } else if (controller_.slidersMoved()) {
        controller_.applySliders();
    } else if (dragging) {
        mjv_applyPerturbPose(&controller_.model(), &controller_.data(), &viewer_.perturb, 1);
        ik_error_ = controller_.followMarker();
    } else {
        if (dragging_) controller_.snapMarker();
        controller_.apply();
    }
    dragging_ = dragging;
}

// While idle the plan follows the robot and the object. After Enter it is frozen and runs along with the robot.
void ControlApp::followPlan() {
    const auto &real = controller_.real();
    if (real && (!vision() || objectFresh()) && (!plan_ || !busy())) {
        const bool outdated = !plan_ || (*real - plan_->path.front()).cwiseAbs().maxCoeff() > radians(0.5);
        if (outdated || (vision() && objectMoved())) {
            plan_ = makePlan(*real);
            plan_started_ = now_;
        }
    }
    if (!plan_) return;
    const Path &path = plan_->path;
    const double position = std::fmod(now_ - plan_started_, plan_->seconds()) / plan_->step;
    const size_t index = std::min(static_cast<size_t>(position), path.size() - 2);
    controller_.setTarget(path[index] + (path[index + 1] - path[index]) * (position - index));
    const auto &width = plan_->width;
    controller_.setTargetWidth(width.empty() ? controller_.realWidth()
                                             : width[index] + (width[index + 1] - width[index]) * (position - index));
    if (!plan_->phases.empty()) phase_ = plan_->phases[index];
    if (plan_->box) {
        const auto held = std::ranges::find(plan_->grip, true) - plan_->grip.begin();
        carried_.reset();
        if (plan_->grip[index]) {
            controller_.placeTarget(controller_.target());
            const Rotation turn = controller_.toolRotation();
            carried_ = {controller_.tool() + turn * plan_->held, quaternion(turn.data())};
        } else if (static_cast<long>(index) > held) {
            const double yaw = plan_->box->yaw, half = plan_->object->length / 2;
            Rotation upright;
            upright << 0, -std::sin(yaw), std::cos(yaw), 0, std::cos(yaw), std::sin(yaw), -1, 0, 0;
            carried_ = {{plan_->box->x, plan_->box->y, half}, quaternion(upright.data())};
        }
    } else {
        carried_.reset();
    }
    if (!box_motion_) return;
    moveBody(box_, box_motion_->box[index].position, box_motion_->box[index].rotation);
    for (size_t pad = 0; pad < pads_.size(); ++pad) moveBody(pads_[pad], box_motion_->pads[pad], {1, 0, 0, 0});
}

Plan ControlApp::makePlan(const Joints &start) {
    planner_.setMaxVelocity(options_.speed * status_.max_velocity);
    if (options_.into_box) {
        const Detection *box = findBox();
        if (object_->views < 3 || !planner_.isAbove(start, *object_)) {
            Plan plan = planner_.lookAt(start, *object_, obstacles(true));
            return plan;
        }
        if (!box) {
            Plan plan;
            plan.path = {start, start};
            plan.phases = {"-", "-"};
            plan.object = *object_;
            plan.problem = "no box on the table";
            return plan;
        }
        return planner_.intoBox(start, *object_, *box, {!gripperProblem(), options_.go_back, obstacles(false)});
    }
    if (vision()) return planner_.pointAt(start, *object_, {options_.approach, options_.hover, options_.go_back});
    if (options_.mode == Mode::pick) {
        Plan plan = planner_.pickAndPlace(start);
        box_motion_ = planner_.boxMotion(plan);
        std::fill_n(controller_.model().geom_size + 3 * box_geom_, 3, box_motion_->size / 2);
        return plan;
    }
    Plan plan;
    plan.step = demo_step;
    plan.path = demoPath(start, options_.amplitude, options_.duration);
    return plan;
}

const Detection *ControlApp::findBox() const {
    const Detection *best = nullptr;
    for (const auto &object : listed_)
        if (object.name == "box" && (!best || object.observations > best->observations)) best = &object;
    return best;
}

std::vector<Footprint> ControlApp::obstacles(bool with_box) const {
    std::vector<Footprint> result;
    const Detection *box = findBox();
    for (const auto &object : listed_)
        if (object.id != object_->id && (&object != box || with_box)) result.push_back(object);
    return result;
}

bool ControlApp::objectMoved() {
    if (!object_ || !plan_->object) return object_.has_value() != plan_->object.has_value();
    if (options_.into_box) {
        const Detection *box = findBox();
        const bool ready = box && object_->views == 3 && controller_.real() && planner_.isAbove(*controller_.real(), *object_);
        if (ready != plan_->box.has_value()) return true;
        if (!ready) return distance(*object_, *plan_->object) > 0.02;
        return distance(*box, *plan_->box) > 0.005 || distance(*object_, *plan_->object) > 0.003 ||
               std::abs(std::remainder(box->yaw - plan_->box->yaw, pi / 2)) > radians(4) ||
               std::abs(halfTurn(object_->yaw - plan_->object->yaw)) > radians(4);
    }
    return distance(*object_, *plan_->object) > 0.01 ||
           std::abs(halfTurn(object_->yaw - plan_->object->yaw)) > radians(5);
}

// ---------------- keys ----------------
void ControlApp::handleKeys() {
    while (const auto key = viewer_.nextKey()) {
        if (key == key_space) {
            measuring_.reset();
            const auto problem = link_.send({{"cmd", "stop"}});
            note_ = problem ? "STOP NOT SENT: USE THE E-STOP (" + *problem + ")" : "STOP sent";
        } else if (key == key_backtick && !planned()) {
            controller_.resetTarget();
            note_ = "target reset to real pose";
        } else if (key == key_enter || key == key_keypad_enter) {
            if (const auto problem = planned() ? sendPlan() : sendTarget())
                note_ = problem->starts_with("pendant program") ? *problem : "NOT sent: " + *problem;
        }
    }
}

ControlApp::Problem ControlApp::robotProblem() {
    if (!fresh()) return "no live robot data";
    if (status_.frozen) return frozen_text;
    if (status_.require_program && status_.program_running != true) {
        if (const auto problem = link_.startProgram()) return problem;
        return "pendant program stopped -> asking the Jetson to start it ...";
    }
    return std::nullopt;
}

ControlApp::Problem ControlApp::sendPlan() {
    if (const auto problem = robotProblem()) return problem;
    if (busy()) return "robot is still moving (Space = stop)";
    if (const auto problem = missingObject()) return problem;

    Plan plan = makePlan(*controller_.real());
    if (plan.problem) return plan.problem;
    if (plan.peakVelocity() > 0.95 * status_.max_velocity)
        return std::format("demo peak {:.1f} deg/s > limit {:.1f} deg/s: use a smaller --amp / --speed",
                           degrees(plan.peakVelocity()), degrees(status_.max_velocity));
    if (const auto problem = controller_.checkPath(plan.path, plan.step, plan.width)) return problem;
    if (!plan.events.empty())
        if (const auto problem = gripperProblem()) return problem;

    Json points = Json::array();
    for (const auto &joints : plan.path) {
        Json point = Json::array();
        for (double angle : joints) point.push_back(std::nearbyint(angle * 1e5) / 1e5);
        points.push_back(std::move(point));
    }
    Json grips = Json::array();
    for (const auto &event : plan.events)
        grips.push_back({{"index", event.index}, {"width", event.width}, {"force", options_.force}});
    if (const auto problem = link_.send({{"cmd", "traj"}, {"dt", plan.step}, {"points", std::move(points)},
                                         {"grips", std::move(grips)}}))
        return problem;
    note_ = std::format("demo sent: {:.0f} s, peak {:.1f} deg/s, waiting for the answer ...", plan.seconds(),
                        degrees(plan.peakVelocity()));
    measuring_ = options_.into_box && !plan.box ? std::optional(0.0) : std::nullopt;
    plan_ = std::move(plan);
    plan_started_ = now_;
    return std::nullopt;
}

// Above the object the wrist camera measures it, then the robot grips it without another Enter.
void ControlApp::continueSequence() {
    if (!measuring_ || busy()) return;
    if (*measuring_ == 0) {
        if (now_ - plan_started_ < settle_time) return;
        if (status_.goal != "succeeded") {
            measuring_.reset();
            return;
        }
        measuring_ = now_;
    }
    if (now_ - *measuring_ < settle_time) return;
    if (objectFresh() && object_->views == 3) {
        measuring_.reset();
        if (const auto problem = sendPlan()) note_ = "NOT sent: " + *problem;
    } else if (now_ - *measuring_ > measure_time) {
        measuring_.reset();
        note_ = "the wrist camera could not measure the object: Enter = try again";
    }
}

ControlApp::Problem ControlApp::gripperProblem() const {
    if (!status_.gripper.is_object()) return "the Jetson has no gripper (GRIPPER_IP in .env, ./run_robot.sh bridge)";
    const std::string problem = status_.gripper.value("problem", "");
    return problem.empty() ? std::nullopt : Problem(problem);
}

ControlApp::Problem ControlApp::sendGrip() {
    if (const auto problem = gripperProblem()) return problem;
    if (const auto problem = link_.send({{"cmd", "grip"}, {"width", controller_.targetWidth()},
                                         {"force", options_.force}})) return problem;
    note_ = std::format("gripper to {:.0f} mm, waiting for the answer ...", millimetres(controller_.targetWidth()));
    return std::nullopt;
}

ControlApp::Problem ControlApp::sendTarget() {
    if (!fresh()) return "no live robot data";
    const Joints &real = *controller_.real(), &target = controller_.target();
    if ((target - real).cwiseAbs().maxCoeff() < radians(0.2)) {
        if (controller_.hasGripper() && std::abs(controller_.targetWidth() - controller_.realWidth()) > 0.001)
            return sendGrip();
        return "target equals current pose";
    }
    if (const auto problem = robotProblem()) return problem;
    if (const auto problem = controller_.checkMove(real, target)) return problem;
    const std::vector<double> joints(target.begin(), target.end());
    if (const auto problem = link_.send({{"cmd", "move"}, {"q", joints}})) return problem;
    note_ = "move sent, waiting for the answer ...";
    return std::nullopt;
}

// ---------------- text panels ----------------
std::vector<Panel> ControlApp::panels() const {
    std::vector<Panel> result{statusPanel()};
    if (options_.mode != Mode::pick || plan_) result.push_back(modePanel());
    if (vision()) result.push_back(objectPanel());
    return result;
}

Panel ControlApp::statusPanel() const {
    const auto &real = controller_.real();
    const Joints offset = real ? Joints(controller_.target() - *real) : Joints(Joints::Zero());
    std::string offsets;
    for (double angle : offset) offsets += std::format("{:+.1f} ", degrees(angle));
    const double *tool = controller_.toolPosition();
    const auto running = status_.program_running;
    Panel panel{Corner::top_left, {
        {"robot", !fresh() ? "NO DATA - " + link_.note() : status_.frozen ? "FROZEN - ./restart_robot.sh" : "LIVE"},
        {"program", !running ? "unknown" : *running ? "RUNNING" : "stopped"},
        {"bridge", status_.message},
        {"goal", status_.goal},
        {"gripper", gripperText()},
        {"", ""},
        {"target TCP mm", std::format("({:.0f}, {:.0f}, {:.0f})", millimetres(tool[0]), millimetres(tool[1]),
                                      millimetres(tool[2]))},
        {"target - real deg", offsets}}};
    if (dragging_) panel.rows.emplace_back("IK error mm", std::format("{:.1f}", millimetres(ik_error_)));
    panel.rows.emplace_back("", "");
    panel.rows.emplace_back("", note_);
    return panel;
}

std::string ControlApp::gripperText() const {
    if (!controller_.hasGripper()) return "none (--no-gripper)";
    if (const auto problem = gripperProblem()) return *problem;
    return std::format("{:.0f} mm{}", millimetres(controller_.realWidth()),
                       status_.gripper.value("busy", false) ? ", moving"
                       : status_.gripper.value("detected", false) ? ", object held" : "");
}

Panel ControlApp::modePanel() const {
    Panel panel{Corner::bottom_left, {}};
    auto add = [&](const std::string &label, const std::string &text) { panel.rows.emplace_back(label, text); };
    switch (options_.mode) {
        case Mode::demo:
            add("DEMO", std::format("+/-{:.0f} deg, {:.0f} s around current pose", options_.amplitude, options_.duration));
            add("Enter", "play demo on robot");
            add("Space", "STOP");
            break;
        case Mode::pick:
            add("PICK DEMO", std::format("A {:.2f},{:.2f},{:.2f}  turn {:.0f} deg  x{}", options_.pick[0],
                                         options_.pick[1], options_.pick[2], options_.turn, options_.cycles));
            add("length", std::format("{:.1f} min", plan_->seconds() / 60));
            add("now", phase_);
            add("Enter", "play demo on robot");
            add("Space", "STOP");
            break;
        case Mode::vision: {
            add("VISION", "");
            if (objectFresh()) {
                const Detection &object = *object_;
                const std::string source = object.hidden ? std::format("hidden {:.0f} s", now_ - object.seen)
                    : object.views == 3 ? "wrist camera"
                    : object.source != "depth" ? object.source + " only" : std::format("{} cam", object.views);
                add("object", std::format("#{} {}  ({:.0f}, {:.0f}) mm  h {:.0f}  {:.0f} deg  {}", object.id,
                                          describe(object), millimetres(object.x), millimetres(object.y),
                                          millimetres(object.z), degrees(object.yaw), source));
            } else {
                add("object", missingObject().value_or("-"));
            }
            add("motion", plan_ ? std::format("{:.0f} s, hover {:.0f} mm", plan_->seconds(),
                                              millimetres(options_.hover)) : "-");
            add("now", plan_ ? phase_ : "-");
            if (options_.into_box) {
                const Detection *box = findBox();
                add("box", box ? std::format("({:.0f}, {:.0f}) mm  {:.0f} deg", millimetres(box->x), millimetres(box->y),
                                             degrees(box->yaw)) : "not seen");
                if (plan_ && plan_->problem) add("problem", *plan_->problem);
            }
            add("Enter", !options_.into_box ? "go above it and point"
                : objectFresh() && object_->views == 3 ? "put it into the box" : "measure it, then put it into the box");
            add("Space", "STOP");
            break;
        }
        case Mode::manual:
            add("Enter", controller_.hasGripper() ? "send the arm target, then the \"grip mm\" slider" : "send target");
            add("Space", "STOP");
            add("`", "target = real");
            add("double-click ball", "select IK target");
            add("Ctrl + right-drag", "move (+Shift: horizontal)");
            add("Ctrl + left-drag", "rotate");
    }
    return panel;
}

Panel ControlApp::objectPanel() const {
    Panel panel{Corner::top_right, {{"type in terminal", "target: " + (chosen_ ? std::format("#{}", *chosen_) : wanted_)}}};
    if (!listFresh()) return panel;
    for (const auto &object : listed_)
        panel.rows.emplace_back(std::format("#{}", object.id), std::format(
            "{}{}  ({:.0f}, {:.0f})  {:.0f}x{:.0f}x{:.0f} mm{}", objectFresh() && object.id == object_->id ? "> " : "",
            describe(object), millimetres(object.x), millimetres(object.y), millimetres(object.length),
            millimetres(object.width), millimetres(object.z), object.hidden ? " hidden" : ""));
    return panel;
}
}
