#include "object_stream.hpp"
#include "cdr.hpp"
#ifdef UR10_ROS2
#include "ros_transport.hpp"
#endif
#include <algorithm>

namespace ur10 {
namespace {
constexpr const char *objects_topic = "/objects/detections";
constexpr const char *objects_schema = "ur10_vision/msg/TabletopObjects";
constexpr const char *labels_topic = "/objects/labels";
constexpr double labels_live = 3.0, depth_live = 2.0;  // s
constexpr double same_object = 0.05;                   // m between the two cameras' centres of one object
constexpr int judged_looks = 5;                        // after this many looks "no name" means: not a known class
constexpr double camera_period = 10.0;                 // s, /tf also carries the robot at 125 Hz: read it now and then
constexpr double max_lag = 0.7;                        // s, later than the fastest message: backlog of the network

std::optional<std::string> optionalName(const Json &object) {
    const auto found = object.find("name");
    if (found == object.end() || found->is_null()) return std::nullopt;
    return found->get<std::string>();
}
}

DetectionMessage parseDetections(std::string_view data) {
    Cdr cdr(data);
    const auto [stamp, frame] = cdr.header();
    DetectionMessage message{stamp, frame, {}};
    const uint32_t count = cdr.get<uint32_t>();
    for (uint32_t index = 0; index < count; ++index) {
        Detection object;
        object.id = cdr.get<uint32_t>();
        const auto pose = cdr.get<double, 7>();
        const auto size = cdr.get<double, 3>();
        const auto [yaw, height, top, table] = cdr.get<double, 4>();
        object.x = pose[0];
        object.y = pose[1];
        object.z = height;
        object.yaw = radians(yaw);
        object.length = size[0];
        object.width = size[1];
        object.views = cdr.get<uint8_t>();
        object.gap_mm = cdr.get<double>();
        object.observations = cdr.get<uint32_t>();
        if (std::isfinite(object.x + object.y + object.z + object.yaw + object.length + object.width))
            message.objects.push_back(object);
    }
    return message;
}

CameraPositions parseCameras(std::string_view data) {
    Cdr cdr(data);
    CameraPositions result;
    const uint32_t count = cdr.get<uint32_t>();
    for (uint32_t index = 0; index < count; ++index) {
        const auto parent = cdr.header().frame, child = cdr.string();
        const auto pose = cdr.get<double, 7>();
        if (parent == "base" && (child == depth_camera_frame || child == webcam_frame))
            result[child] = {pose[0], pose[1], pose[2]};
    }
    return result;
}

Labels parseLabels(const std::string &text) {
    const Json message = Json::parse(text);
    Labels labels;
    for (const auto &object : message.at("objects"))
        labels.objects[object.at("id")] = {optionalName(object), object.value("conf", 0.0), object.value("looks", 0)};
    for (const auto &entry : message.value("webcam", Json::array())) {
        Outline outline;
        outline.id = entry.at("id");
        outline.camera = entry.value("camera", "C920");
        if (entry.contains("match") && !entry.at("match").is_null()) outline.match = entry.at("match").get<int64_t>();
        outline.name = optionalName(entry);
        outline.confidence = entry.at("conf");
        outline.x = entry.at("x");
        outline.y = entry.at("y");
        outline.z = entry.at("z");
        outline.yaw = entry.at("yaw");
        outline.length = entry.at("length");
        outline.width = entry.at("width");
        labels.outlines.push_back(outline);
    }
    return labels;
}

// Adds class names and outlines to the measured objects. An outline without one becomes an object without depth.
std::vector<Detection> combine(std::vector<Detection> objects, const Labels &labels) {
    for (auto &object : objects) {
        const auto label = labels.objects.find(object.id);
        if (label == labels.objects.end()) continue;
        object.name = label->second.name;
        object.confidence = label->second.confidence;
        object.judged = object.name || label->second.looks >= judged_looks;
    }
    auto outlines = labels.outlines;
    std::ranges::stable_sort(outlines, std::greater(), &Outline::confidence);
    for (const auto &outline : outlines) {
        auto near = [&](const Detection &object) { return distance(outline, object) < same_object; };
        auto found = std::ranges::find_if(objects, [&](const Detection &object) {
            return object.depth && outline.match == object.id && near(object);
        });
        if (found == objects.end()) found = std::ranges::find_if(objects, near);
        if (found == objects.end()) {
            Detection object;
            static_cast<Footprint &>(object) = outline;
            object.id = outline.id;
            object.name = outline.name;
            object.confidence = outline.confidence;
            object.judged = true;
            object.depth = false;
            found = objects.insert(objects.end(), std::move(object));
        }
        found->outlines.push_back(outline);
    }
    return objects;
}

ObjectStream::ObjectStream(std::string url)
    : url_(std::move(url)), note_("connecting to " + url_) {
#ifdef UR10_ROS2
    if (url_.empty()) {
        note_ = "waiting for /objects/detections (ur10_vision running and calibrated?)";
        ros_ = std::make_unique<RosObjects>(
            [this](DetectionMessage message) {
                try {
                    handleDetections(std::move(message), ros_fastest_);
                } catch (const std::exception &error) {
                    setNote(error.what());
                }
            },
            [this](const std::string &text) {
                try {
                    handleLabels(text);
                } catch (const std::exception &error) {
                    setNote(std::string(labels_topic) + ": " + error.what());
                }
            },
            [this](const CameraPositions &cameras) {
                std::lock_guard lock(mutex_);
                for (const auto &[frame, position] : cameras) cameras_[frame] = position;
            });
        return;
    }
#endif
    thread_ = std::jthread([this](std::stop_token stop) { run(stop); });
}

ObjectStream::~ObjectStream() {
#ifdef UR10_ROS2
    ros_.reset();
#endif
    thread_.request_stop();
    std::lock_guard lock(mutex_);
    if (socket_) socket_->cancel();
}

std::optional<std::vector<Detection>> ObjectStream::poll() {
    std::unique_lock lock(mutex_);
    if (!objects_) return std::nullopt;
    auto objects = std::move(*objects_);
    objects_.reset();
    const Labels labels = wallTime() - labels_received_ < labels_live ? labels_ : Labels();
    lock.unlock();
    return combine(std::move(objects), labels);
}

bool ObjectStream::depthLive() const {
    std::lock_guard lock(mutex_);
    return wallTime() - depth_received_ < depth_live;
}

bool ObjectStream::labelled() const {
    std::lock_guard lock(mutex_);
    return wallTime() - labels_received_ < labels_live;
}

std::optional<Position> ObjectStream::camera(const std::string &frame) const {
    std::lock_guard lock(mutex_);
    const auto found = cameras_.find(frame);
    if (found == cameras_.end()) return std::nullopt;
    return found->second;
}

std::string ObjectStream::note() const {
    std::lock_guard lock(mutex_);
    return note_;
}

void ObjectStream::setNote(std::string note) {
    std::lock_guard lock(mutex_);
    note_ = std::move(note);
}

// ---------------- receiving thread ----------------
void ObjectStream::run(std::stop_token stop) {
    while (!stop.stop_requested()) {
        try {
            receive(std::make_shared<WebSocket>(url_), stop);
        } catch (const std::exception &error) {
            std::lock_guard lock(mutex_);
            note_ = std::string(objects_topic) + ": " + error.what();
            socket_.reset();
        }
        sleepUnlessStopped(stop, 1.0);
    }
}

void ObjectStream::receive(const std::shared_ptr<WebSocket> &socket, std::stop_token stop) {
    Subscriptions active;
    {
        std::lock_guard lock(mutex_);
        note_ = std::string(objects_topic) + " not advertised (ur10_vision running?)";
        socket_ = socket;
    }
    while (!stop.stop_requested()) {
        const auto message = socket->receive();
        if (active.transforms_channel && !active.transforms && wallTime() - active.cameras_updated > camera_period) {
            active.transforms = ++active.last;
            active.cameras_asked = wallTime();
            socket->sendText(subscribeRequest(*active.transforms, *active.transforms_channel));
        }
        if (message.text) {
            handleText(*socket, active, message.data);
            continue;
        }
        const auto data = topicData(message.data);
        if (!data) continue;
        if (active.transforms == data->subscription) handleTransforms(*socket, active, data->cdr);
        else if (active.labels == data->subscription) handleLabels(Cdr(data->cdr).string());
        else if (active.objects == data->subscription) handleDetections(parseDetections(data->cdr), active.fastest);
    }
}

void ObjectStream::handleText(WebSocket &socket, Subscriptions &active, const std::string &text) {
    const Json message = Json::parse(text);
    if (message.at("op") == "unadvertise") {
        for (const auto &id : message.at("channelIds"))
            if (active.objects_channel && *active.objects_channel == id.get<uint64_t>()) {
                active.objects_channel.reset();
                setNote(std::string(objects_topic) + " stopped");
            }
    }
    if (message.at("op") != "advertise") return;
    for (const auto &channel : message.at("channels")) {
        if (channel.at("encoding") != "cdr") continue;
        const uint64_t id = channel.at("id");
        const std::string topic = channel.at("topic"), schema = channel.at("schemaName");
        if (topic == objects_topic && schema == objects_schema) {
            active.objects_channel = id;
            active.objects = ++active.last;
            active.fastest.reset();
            socket.sendText(subscribeRequest(*active.objects, id));
            setNote(std::string("waiting for ") + objects_topic + " (calibration valid?)");
        } else if (topic == labels_topic && schema == string_schema) {
            active.labels = ++active.last;
            socket.sendText(subscribeRequest(*active.labels, id));
        } else if (topic == "/tf") {
            active.transforms_channel = id;
            active.transforms.reset();
        }
    }
}

void ObjectStream::handleTransforms(WebSocket &socket, Subscriptions &active, std::string_view cdr) {
    for (const auto &[frame, position] : parseCameras(cdr)) active.cameras[frame] = position;
    const bool waited = wallTime() - active.cameras_asked > 1.0;
    if (active.cameras.size() < 2 && !(waited && !active.cameras.empty())) return;
    {
        std::lock_guard lock(mutex_);
        cameras_ = std::exchange(active.cameras, {});
    }
    active.cameras_updated = wallTime();
    socket.sendText(unsubscribeRequest(*active.transforms));
    active.transforms.reset();
}

void ObjectStream::handleLabels(const std::string &text) {
    auto labels = parseLabels(text);
    std::lock_guard lock(mutex_);
    labels_ = std::move(labels);
    labels_received_ = wallTime();
    if (wallTime() - depth_received_ >= depth_live) {
        objects_.emplace();
        note_ = "only the C920";
    }
}

void ObjectStream::handleDetections(DetectionMessage message, std::optional<double> &fastest) {
    if (message.frame != "base") throw std::runtime_error("frame \"" + message.frame + "\", expected \"base\"");
    const double lag = wallTime() - message.stamp * 1e-9;  // includes the offset between the two clocks
    fastest = std::min(fastest.value_or(lag), lag);
    std::lock_guard lock(mutex_);
    if (lag - *fastest > max_lag) {
        note_ = "detections arrive late";
        return;
    }
    objects_ = std::move(message.objects);
    depth_received_ = wallTime();
    note_ = "no new messages, calibration valid?";
}
}
