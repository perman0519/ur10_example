#include "controller.hpp"
#include <algorithm>
#include <format>
#include <set>
#include <stdexcept>
#include <Eigen/LU>

namespace ur10 {
namespace {
constexpr const char *height_checked[] = {"forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"};
constexpr const char *control_scene = "ur10_control_scene.xml";
constexpr const char *hand[] = {"wrist_1_link", "wrist_2_link", "wrist_3_link"};
constexpr double hand_low = 0.30, hand_radius = 0.10;  // m
constexpr int real_group = 5;                          // geom group of the real robot's collision meshes
constexpr float ghost_color[] = {0.2f, 0.9f, 0.35f, 0.35f}, ghost_bad_color[] = {1.0f, 0.15f, 0.1f, 0.45f};
constexpr double finger_clearance = 0.003, lowest_fingertip = -0.004;  // m to the table top, m
constexpr int move_samples = 40;
constexpr double check_step = 2 * pi / 180;  // largest joint step between two checked poses
constexpr double demo_frequencies[] = {0.5, 0.4, 0.6, 0.7, 0.8, 0.9};
constexpr double demo_ramp = 3.0;  // s
constexpr int most_obstacles = 8;
constexpr double largest_obstacle = 0.2, obstacle_clearance = 0.006;  // m, half side, m

using Jacobian = Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::RowMajor>;
}

ModelPointer loadModel(const std::string &scene, const std::vector<std::string> &grippers) {
    char error[1000] = "";
    const std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXML((std::string(MODELS_DIR "/") + scene).c_str(), nullptr, error, sizeof(error)), &mj_deleteSpec);
    if (!spec) throw std::runtime_error(std::string("cannot load ") + scene + ": " + error);
    for (const auto &robot : grippers) {
        attachGripper(*spec, robot);
        if (robot == "target_") addGripperSlider(*spec, robot);
    }
    for (int index = 0; scene == control_scene && index < most_obstacles; ++index) {
        mjsBody *body = mjs_addBody(mjs_findBody(spec.get(), "world"), nullptr);
        mjs_setName(body->element, ("object_" + std::to_string(index)).c_str());
        body->mocap = 1;
        body->pos[2] = -5;
        mjsGeom *geom = mjs_addGeom(body, nullptr);
        mjs_setName(geom->element, ("object_" + std::to_string(index)).c_str());
        geom->type = mjGEOM_BOX;
        std::fill_n(geom->size, 3, largest_obstacle);
        geom->margin = obstacle_clearance;
        geom->group = 4;
        geom->contype = geom->conaffinity = 2;
    }
    ModelPointer model(mj_compile(spec.get(), nullptr));
    if (!model) throw std::runtime_error(std::string("cannot load ") + scene + ": " + mjs_getError(spec.get()));
    return model;
}

// Measured with the wrist camera on 2026-12-18, see ur10_vision/config/wrist_camera.yaml.
double tableHeight(double x, double y) {
    return -0.0071 - 0.0068 * (x + 0.4) - 0.0011 * y;
}

int findId(const mjModel &model, mjtObj type, const std::string &name) {
    const int id = mj_name2id(&model, type, name.c_str());
    if (id < 0) throw std::runtime_error("not in the model: " + name);
    return id;
}

std::array<double, 4> quaternion(const double *matrix) {
    std::array<double, 4> result;
    mju_mat2Quat(result.data(), matrix);
    return result;
}

// Sine motion around the start pose, faded in and out so that it starts and ends there at rest.
Path demoPath(const Joints &start, double amplitude_deg, double duration, double step) {
    const double ramp = std::min(demo_ramp, duration / 2);
    const auto count = static_cast<size_t>(std::ceil((duration + 1e-9) / step));
    Path path;
    for (size_t index = 0; index < count; ++index) {
        const double time = index * step;
        const double x = std::clamp(std::min(time, duration - time) / ramp, 0.0, 1.0);
        Joints joints = start;
        for (int joint = 0; joint < 6; ++joint)
            joints[joint] += radians(amplitude_deg) * x * x * (3 - 2 * x) *
                             std::sin(time * 0.3 * demo_frequencies[joint]);
        path.push_back(joints);
    }
    path.back() = start;
    return path;
}

// The motion between the points as the robot runs it: cubic, with the velocities of the robot bridge.
std::vector<Pose> interpolate(const Path &path, double step) {
    std::vector<Joints> velocities(path.size(), Joints::Zero());
    for (size_t index = 1; index + 1 < path.size(); ++index)
        velocities[index] = (path[index + 1] - path[index - 1]) / (2 * step);
    std::vector<Pose> result{{path.front(), 0}};
    for (size_t index = 1; index < path.size(); ++index) {
        const Joints &from = path[index - 1], &to = path[index];
        const Joints leaving = velocities[index - 1] * step, arriving = velocities[index] * step;
        const int count = std::max(1, static_cast<int>(std::ceil((to - from).cwiseAbs().maxCoeff() / check_step)));
        for (int sample = 1; sample <= count; ++sample) {
            const double s = static_cast<double>(sample) / count, s2 = s * s, s3 = s2 * s;
            result.push_back({(2*s3 - 3*s2 + 1) * from + (s3 - 2*s2 + s) * leaving +
                              (3*s2 - 2*s3) * to + (s3 - s2) * arriving, index});
        }
    }
    return result;
}

Controller::Controller(double lowest, bool gripper, bool single_robot)
    : model_(loadModel(control_scene,
                       gripper ? std::vector<std::string>{"real_", "target_"} : std::vector<std::string>{})),
      data_(mj_makeData(model_.get())), lowest_(lowest) {
    const mjModel &m = *model_;
    for (int joint = 0; joint < 6; ++joint) {
        const int real = findId(m, mjOBJ_JOINT, "real_" + joint_names[joint]);
        const int target = findId(m, mjOBJ_JOINT, "target_" + joint_names[joint]);
        real_address_[joint] = m.jnt_qposadr[real];
        target_address_[joint] = m.jnt_qposadr[target];
        target_dof_[joint] = m.jnt_dofadr[target];
        lower_[joint] = m.jnt_range[2 * target];
        upper_[joint] = m.jnt_range[2 * target + 1];
    }
    if (gripper) {
        real_gripper_.emplace(m, "real_");
        target_gripper_.emplace(m, "target_");
    }
    tool_ = findId(m, mjOBJ_SITE, gripper ? "target_rg2_tcp" : "target_tool0");
    real_tool_ = findId(m, mjOBJ_SITE, gripper ? "real_rg2_tcp" : "real_tool0");
    marker_body_ = findId(m, mjOBJ_BODY, "ik_target");
    marker_ = m.body_mocapid[marker_body_];
    for (const char *name : height_checked)
        height_bodies_.push_back(findId(m, mjOBJ_BODY, std::string("target_") + name));
    for (const char *name : hand) hand_bodies_.push_back(findId(m, mjOBJ_BODY, std::string("real_") + name));
    // In local teleoperation only the collision-checked target is visible, in its original materials.
    if (single_robot) {
        for (int geom = 0; geom < m.ngeom; ++geom)
            if (bodyName(geom).starts_with("real_")) model_->geom_rgba[4 * geom + 3] = 0;
        for (int site = 0; site < m.nsite; ++site) {
            const char *name = mj_id2name(&m, mjOBJ_SITE, site);
            if (name && std::string_view(name).starts_with("real_")) model_->site_rgba[4 * site + 3] = 0;
        }
    } else {
        for (int geom = 0; geom < m.ngeom; ++geom)
            if (bodyName(geom).starts_with("target_") && m.geom_group[geom] == 2) {
                model_->geom_matid[geom] = -1;
                ghost_geoms_.push_back(geom);
            }
    }
    for (int index = 0; index < most_obstacles; ++index)
        obstacles_.push_back(findId(m, mjOBJ_GEOM, "object_" + std::to_string(index)));
    filterCollisions();
    target_ << 0, -pi / 2, 0, -pi / 2, 0, 0;
    apply();
    snapMarker();
}

// Only the target robot collides: with itself (bit 1) and with the obstacles (bit 2, contype 2 in workspace.xml).
// The gripper (bit 4) collides with both, but not with its own parts.
void Controller::filterCollisions() {
    mjModel &m = *model_;
    for (int geom = 0; geom < m.ngeom; ++geom) {
        const std::string body = bodyName(geom);
        if (m.geom_contype[geom] != 2) {
            const bool collides = m.geom_group[geom] == 3 && body.starts_with("target_");
            m.geom_contype[geom] = !collides ? 0 : body.starts_with("target_rg2_") ? 4 : 1;
            m.geom_conaffinity[geom] = collides ? 3 : 0;
        }
        if (m.geom_group[geom] == 3 && body.starts_with("real_")) m.geom_group[geom] = real_group;
    }
    std::fill_n(m.body_contype, m.nbody, 0);
    std::fill_n(m.body_conaffinity, m.nbody, 0);
    for (int geom = 0; geom < m.ngeom; ++geom) {
        m.body_contype[m.geom_bodyid[geom]] |= m.geom_contype[geom];
        m.body_conaffinity[m.geom_bodyid[geom]] |= m.geom_conaffinity[geom];
    }
}

std::string Controller::bodyName(int geom) const {
    const char *name = mj_id2name(model_.get(), mjOBJ_BODY, model_->geom_bodyid[geom]);
    return name ? name : "";
}

// ---------------- state ----------------
void Controller::apply() {
    for (int joint = 0; joint < 6; ++joint) {
        if (real_) data_->qpos[real_address_[joint]] = (*real_)[joint];
        data_->qpos[target_address_[joint]] = target_[joint];
        data_->ctrl[joint] = target_[joint];
    }
    if (hasGripper()) {
        real_gripper_->place(*data_, real_width_);
        target_gripper_->place(*data_, target_width_);
        data_->ctrl[6] = target_width_ * 1000;
    }
    sliders_.assign(data_->ctrl, data_->ctrl + model_->nu);
    mj_forward(model_.get(), data_.get());
    const float *color = checkTarget() ? ghost_bad_color : ghost_color;
    for (int geom : ghost_geoms_) std::copy_n(color, 4, model_->geom_rgba + 4 * geom);
}

void Controller::snapMarker() {
    mju_copy3(data_->mocap_pos + 3 * marker_, toolPosition());
    mju_mat2Quat(data_->mocap_quat + 4 * marker_, data_->site_xmat + 9 * tool_);
}

void Controller::resetTarget() {
    if (!real_) return;
    target_ = *real_;
    target_width_ = real_width_;
    apply();
    snapMarker();
}

bool Controller::slidersMoved() const {
    for (size_t index = 0; index < sliders_.size(); ++index)
        if (std::abs(data_->ctrl[index] - sliders_[index]) > 1e-9) return true;
    return false;
}

void Controller::applySliders() {
    target_ = Joints(data_->ctrl).cwiseMax(lower_).cwiseMin(upper_);
    if (hasGripper()) target_width_ = data_->ctrl[6] / 1000;
    apply();
    snapMarker();
}

// ---------------- inverse kinematics: damped least squares ----------------
void Controller::placeTarget(const Joints &joints) {
    for (int joint = 0; joint < 6; ++joint) data_->qpos[target_address_[joint]] = joints[joint];
    mj_kinematics(model_.get(), data_.get());
}

Controller::IkResult Controller::solve(const Joints &seed, const Vector3 &position,
                                       const std::array<double, 4> &rotation, const IkOptions &options) {
    using Matrix6 = Eigen::Matrix<double, 6, 6>;
    Jacobian linear(3, model_->nv), angular(3, model_->nv);
    Joints joints = seed, error = Joints::Zero();
    for (int iteration = 0; iteration < options.iterations; ++iteration) {
        placeTarget(joints);
        mj_comPos(model_.get(), data_.get());
        const auto current = quaternion(data_->site_xmat + 9 * tool_);
        Vector3 turn;
        mju_subQuat(turn.data(), rotation.data(), current.data());  // in the flange frame
        error.head<3>() = position - tool();
        error.tail<3>() = toolRotation() * turn;
        if (error.head<3>().norm() < options.position_tolerance &&
            error.tail<3>().norm() < options.rotation_tolerance) break;
        mj_jacSite(model_.get(), data_.get(), linear.data(), angular.data(), tool_);
        Matrix6 jacobian;
        for (int joint = 0; joint < 6; ++joint) {
            jacobian.col(joint).head<3>() = linear.col(target_dof_[joint]);
            jacobian.col(joint).tail<3>() = angular.col(target_dof_[joint]);
        }
        const Matrix6 damped = jacobian * jacobian.transpose() + options.damping * Matrix6::Identity();
        joints = options.advance(joints, jacobian.transpose() * damped.partialPivLu().solve(error));
    }
    return {joints, error.head<3>().norm()};
}

double Controller::followMarker(double position_tolerance, double rotation_tolerance) {
    Vector3 position(data_->mocap_pos + 3 * marker_);
    std::array<double, 4> rotation;
    std::copy_n(data_->mocap_quat + 4 * marker_, 4, rotation.begin());
    const auto result = solve(target_, position, rotation, {20, position_tolerance, rotation_tolerance, 0.05 * 0.05, [this](const Joints &joints, const Joints &step) {
        const double scale = std::min(1.0, 0.1 / std::max(step.norm(), 1e-12));
        return Joints((joints + scale * step).cwiseMax(lower_).cwiseMin(upper_));
    }});
    target_ = result.joints;
    apply();
    return result.error;
}

// ---------------- safety checks before sending ----------------
std::vector<std::string> Controller::collisions() const {
    std::set<std::string> result;
    auto name = [&](int geom) {
        const std::string body = bodyName(geom);
        if (body.starts_with("target_")) return body.substr(7);
        const char *own = mj_id2name(model_.get(), mjOBJ_GEOM, geom);
        return own && *own ? std::string(own) : body;
    };
    for (int index = 0; index < data_->ncon; ++index) {
        const mjContact &contact = data_->contact[index];
        if (contact.dist >= contact.includemargin) continue;
        auto [first, second] = std::minmax({name(contact.geom[0]), name(contact.geom[1])});
        if (first.starts_with("rg2_") && first.ends_with("_finger") && second == "table_top" &&
            contact.dist > finger_clearance) continue;
        result.insert(first + " / " + second);
    }
    return {result.begin(), result.end()};
}

void Controller::setObstacles(const std::vector<Footprint> &objects, std::optional<double> last_clearance) {
    for (size_t index = 0; index < obstacles_.size(); ++index) {
        const int body = model_->geom_bodyid[obstacles_[index]], mocap = model_->body_mocapid[body];
        double *position = data_->mocap_pos + 3 * mocap, *rotation = data_->mocap_quat + 4 * mocap;
        if (index >= objects.size()) {
            position[2] = -5;
            continue;
        }
        const Footprint &object = objects[index];
        model_->geom_margin[obstacles_[index]] = model_->body_margin[body] =
            index + 1 == objects.size() ? last_clearance.value_or(obstacle_clearance) : obstacle_clearance;
        const double size[] = {object.length / 2, object.width / 2, object.z / 2};
        for (int axis = 0; axis < 3; ++axis) model_->geom_size[3 * obstacles_[index] + axis] = std::min(size[axis], largest_obstacle);
        const double place[] = {object.x, object.y, tableHeight(object.x, object.y) + object.z / 2};
        const double turn[] = {std::cos(object.yaw / 2), 0, 0, std::sin(object.yaw / 2)};
        std::copy_n(place, 3, position);
        std::copy_n(turn, 4, rotation);
    }
}

Controller::Problem Controller::checkTarget() const {
    const double fingertip = hasGripper() ? toolPosition()[2] + fingertipRise(target_width_) * -toolRotation()(2, 2) : INFINITY;
    if (fingertip < lowest_fingertip)
        return std::format("fingertips too low: {:.0f} mm < {:.0f} mm", fingertip * 1000, lowest_fingertip * 1000);
    double lowest = INFINITY;
    for (int body : height_bodies_) lowest = std::min(lowest, data_->xpos[3 * body + 2]);
    if (lowest < lowest_)
        return std::format("target too low: {:.0f} mm < zmin {:.0f} mm", lowest * 1000, lowest_ * 1000);
    if ((target_.array() < lower_.array()).any() || (target_.array() > upper_.array()).any())
        return "target outside joint limits";
    const auto pairs = collisions();
    if (pairs.empty()) return std::nullopt;
    std::string text = "collision: " + pairs[0];
    for (size_t index = 1; index < std::min<size_t>(pairs.size(), 3); ++index) text += ", " + pairs[index];
    return text;
}

Controller::Problem Controller::checkMove(const Joints &from, const Joints &to) {
    const Joints keep = target_;
    const double width = std::exchange(target_width_, real_width_);
    Problem problem;
    for (int sample = 1; sample <= move_samples && !problem; ++sample) {
        target_ = from + (to - from) * (static_cast<double>(sample) / move_samples);
        apply();
        if (const auto reason = checkTarget())
            problem = std::format("{:.0f}% of the way: {}", 100.0 * sample / move_samples, *reason);
    }
    target_ = keep;
    target_width_ = width;
    apply();
    return problem;
}

Controller::Problem Controller::checkPath(const Path &path, double step, const std::vector<double> &widths) {
    const Joints keep = target_;
    const double width = std::exchange(target_width_, real_width_);
    Problem problem;
    for (const auto &[joints, point] : interpolate(path, step)) {
        target_ = joints;
        if (!widths.empty()) target_width_ = widths[point];
        apply();
        if (const auto reason = checkTarget()) {
            problem = std::format("point {} ({:.1f} s): {}", point, point * step, *reason);
            break;
        }
    }
    target_ = keep;
    target_width_ = width;
    apply();
    return problem;
}

Controller::WallClearance::WallClearance(Controller &controller, std::optional<double> clearance)
    : model_(controller.model()), geoms_(model_.geom_margin, model_.geom_margin + model_.ngeom),
      bodies_(model_.body_margin, model_.body_margin + model_.nbody) {
    if (!clearance) return;
    for (int geom = 0; geom < model_.ngeom; ++geom) {
        const char *name = mj_id2name(&model_, mjOBJ_GEOM, geom);
        if (model_.geom_contype[geom] != 2 || !name || !std::string_view(name).ends_with("_wall")) continue;
        model_.geom_margin[geom] = *clearance;
        model_.body_margin[model_.geom_bodyid[geom]] = *clearance;
    }
}

Controller::WallClearance::~WallClearance() {
    std::ranges::copy(geoms_, model_.geom_margin);
    std::ranges::copy(bodies_, model_.body_margin);
}

// ---------------- line of sight of the cameras ----------------
// The hand is low over the object: the cameras may measure the robot, not the object.
bool Controller::covers(const Footprint &object) const {
    const double reach = object.length / 2 + hand_radius;
    auto above = [&](const double *point) {
        return point[2] < hand_low && std::hypot(point[0] - object.x, point[1] - object.y) < reach;
    };
    return above(data_->site_xpos + 3 * real_tool_) ||
           std::ranges::any_of(hand_bodies_, [&](int body) { return above(data_->xpos + 3 * body); });
}

// The robot is between the camera and the middle or a top corner of the object.
bool Controller::blocks(const Position &camera, const Footprint &object) const {
    const double cosine = std::cos(object.yaw), sine = std::sin(object.yaw);
    mjtByte groups[mjNGROUP] = {};
    groups[real_group] = 1;
    for (auto [a, b] : {std::pair{0.0, 0.0}, {0.5, 0.5}, {0.5, -0.5}, {-0.5, 0.5}, {-0.5, -0.5}}) {
        const double along = a * object.length, across = b * object.width;
        const double ray[] = {object.x + cosine * along - sine * across - camera[0],
                              object.y + sine * along + cosine * across - camera[1], object.z - camera[2]};
        int geom;
        const double hit = mj_ray(model_.get(), data_.get(), camera.data(), ray, groups, 1, -1, &geom, nullptr);
        if (hit >= 0 && hit < 1) return true;
    }
    return false;
}

bool Controller::hides(const std::optional<Position> &camera, const Footprint &object) const {
    return covers(object) || (camera && blocks(*camera, object));
}
}
