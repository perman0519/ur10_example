#include "ur10_vision/objects.hpp"
#include "ur10_vision/msg/synced_rgbd.hpp"
#include "ur10_vision/msg/tabletop_objects.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <algorithm>
#include <chrono>

namespace vision {
using Rgbd = ur10_vision::msg::SyncedRgbd;
using Info = sensor_msgs::msg::CameraInfo;
using Text = std_msgs::msg::String;
using ObjectsMessage = ur10_vision::msg::TabletopObjects;
using ObjectMessage = ur10_vision::msg::TabletopObject;
using Marker = visualization_msgs::msg::Marker;
using Markers = visualization_msgs::msg::MarkerArray;

class ObjectNode : public rclcpp::Node {
    struct Calibration {
        int64_t heartbeat = 0, epoch = 0;
        bool valid = false;
    };
    tf2_ros::Buffer buffer{get_clock()};
    tf2_ros::TransformListener listener{buffer};
    std::optional<ObjectLocalizer> localizer;
    std::optional<ObjectTracker> tracker;
    std::map<std::string, Calibration> calibrations;
    Info::ConstSharedPtr depth_info, webcam_info;
    Rgbd::ConstSharedPtr latest;
    bool use_c920;
    int64_t age, processed = 0, epoch = 0;
    double preview_hz, last_preview = 0, min_period, last_update = 0;
    rclcpp::Subscription<Rgbd>::SharedPtr input;
    rclcpp::Subscription<Info>::SharedPtr depth_infos, webcam_infos;
    rclcpp::Subscription<Text>::SharedPtr calibration, label_input;
    std::map<unsigned, std::string> names;
    struct Outline { std::string name, title; bool webcam; std::vector<cv::Point> points; unsigned match; std::optional<Object> box; };
    std::map<unsigned, std::string> kinds;
    std::map<std::string, std::array<double,3>> known_sizes;
    struct Refined { Eigen::Vector2d fixed; double x, y, yaw; };
    std::map<std::string, Refined> refined;      // place seen by the wrist camera and where the fixed cameras saw it then
    struct Above { double x, y, yaw, time; };
    std::map<std::string, Above> above;          // newest places from the wrist camera
    rclcpp::Subscription<Text>::SharedPtr wrist_input;
    std::map<unsigned, Object> placed;           // track -> box of known size where YOLO sees it
    std::map<unsigned, std::string> identified;  // track -> name, kept as long as the track
    std::vector<Outline> outlines;
    double labelled = 0;
    rclcpp::Publisher<ObjectsMessage>::SharedPtr output;
    rclcpp::Publisher<Markers>::SharedPtr markers;
    rclcpp::Publisher<Text>::SharedPtr status;
    image_transport::Publisher preview;
    rclcpp::TimerBase::SharedPtr timer;

    void updateCalibration(const Text &message) {
        try {
            const auto data = YAML::Load(message.data);
            const auto stamp = data["stamp_ns"].as<int64_t>();
            for (const std::string name : {"d435i", "c920"}) {
                const auto camera = data[name];
                calibrations[name] = {stamp, camera["calibrated_ros_ns"].as<int64_t>(), camera["valid"].as<bool>()};
            }
        } catch (const YAML::Exception &) {
            calibrations.clear();
        }
    }

    void updateLabels(const Text &message) {
        try {
            const auto data = YAML::Load(message.data);
            auto title = [](const YAML::Node &entry) {
                return entry["name"].as<std::string>() + cv::format(" %.2f", entry["conf"].as<double>());
            };
            names.clear();
            kinds.clear();
            outlines.clear();
            for (const auto &entry : data["objects"]) {
                if (entry["name"].IsNull()) continue;
                names[entry["id"].as<unsigned>()] = title(entry);
                kinds[entry["id"].as<unsigned>()] = entry["name"].as<std::string>();
            }
            for (const auto &entry : data["webcam"]) {
                std::vector<cv::Point> outline;
                for (const auto &point : entry["outline"]) outline.emplace_back(point[0].as<int>(), point[1].as<int>());
                if (outline.size() >= 3)
                    outlines.push_back({entry["name"].as<std::string>(), title(entry), entry["camera"].as<std::string>("C920") == "C920", outline,
                                        entry["match"].IsNull() ? 0u : entry["match"].as<unsigned>(), knownBox(entry)});
            }
            labelled = now().seconds();
        } catch (const YAML::Exception &) {
            names.clear();
            kinds.clear();
            outlines.clear();
        }
    }

    static Object resized(Object object, const std::array<double,3> &size) {
        object.size = {size[0], size[1], size[2]};
        object.height = size[2];
        object.center.z() = size[2] / 2;
        return object;
    }

    std::optional<Object> knownBox(const YAML::Node &entry) const {
        const auto size = known_sizes.find(entry["name"].as<std::string>());
        if (size == known_sizes.end()) return std::nullopt;
        Object object;
        object.center = {entry["x"].as<double>(), entry["y"].as<double>(), 0};
        object.yaw = entry["yaw"].as<double>();
        return resized(object, size->second);
    }

    // By the name YOLO gave it, else a tall object is compared with the known tall ones.
    void identify(const std::vector<Track> &tracks) {
        std::map<unsigned, std::string> current;
        for (const auto &track : tracks) {
            const auto named = kinds.find(track.id);
            const auto before = identified.find(track.id);
            if (labelsFresh() && named != kinds.end()) current[track.id] = named->second;
            else if (before != identified.end()) current[track.id] = before->second;
            else
                for (const auto &[name, size] : known_sizes)
                    if (size[2] > 0.06 && std::abs(track.object.height - size[2]) < 0.04 &&
                        track.object.size.x() > 0.6 * size[0] && track.object.size.x() < 2 * size[0])
                        current[track.id] = name;
        }
        identified = std::move(current);
        placed.clear();
        for (const auto &track : tracks) {
            const auto name = identified.find(track.id);
            if (name == identified.end()) continue;
            const auto size = known_sizes.find(name->second);
            if (size == known_sizes.end()) continue;
            if (labelsFresh())
                if (const auto place = yoloPlace(name->second, track.object.center, size->second)) placed[track.id] = *place;
            refine(track.id, name->second, size->second, shown(track));
        }
    }

    // Mean of the cameras that see an object of this name near the place.
    std::optional<Object> yoloPlace(const std::string &name, const Eigen::Vector3d &near, const std::array<double,3> &size) const {
        std::optional<Object> result;
        const double turn = std::abs(size[0] - size[1]) < 1e-3 ? CV_PI / 2 : CV_PI;
        for (const auto &found : outlines) {
            if (!found.box || found.name != name || (found.box->center - near).head<2>().norm() > 0.12) continue;
            if (!result) {
                result = *found.box;
                continue;
            }
            result->view_gap = (found.box->center - result->center).head<2>().norm();
            result->views = 2;
            if (result->view_gap < 0.03) {
                result->center = (result->center + found.box->center) / 2;
                result->yaw += std::remainder(found.box->yaw - result->yaw, turn) / 2;
            }
            break;
        }
        return result;
    }

    // Objects of known size that YOLO sees but the depth picture does not separate from their neighbour.
    void addUnmeasured(std::vector<Track> &tracks) {
        if (!labelsFresh()) return;
        unsigned id = 1000000;
        for (const auto &[name, size] : known_sizes) {
            ++id;
            const bool measured = std::any_of(tracks.begin(), tracks.end(), [&, &wanted = name](const Track &track) {
                const auto found = identified.find(track.id);
                return found != identified.end() && found->second == wanted;
            });
            const auto seen = std::find_if(outlines.begin(), outlines.end(), [&, &wanted = name](const Outline &found) {
                return found.box && found.name == wanted;
            });
            if (measured || seen == outlines.end()) continue;
            const auto place = yoloPlace(name, seen->box->center, size);
            if (!place) continue;
            Track track;
            track.id = id;
            track.object = *place;
            track.observations = 1;
            track.confirmed = true;
            identified[id] = name;
            placed[id] = *place;
            refine(id, name, size, *place);
            tracks.push_back(track);
        }
    }

    // Pieces of an object that already stands at its place.
    void mergePieces(std::vector<Track> &tracks) const {
        std::vector<Track> kept;
        for (const auto &track : tracks) {
            const bool piece = std::any_of(tracks.begin(), tracks.end(), [&](const Track &other) {
                const auto place = placed.find(other.id);
                if (other.id == track.id || place == placed.end()) return false;
                const double distance = (place->second.center - shown(track).center).head<2>().norm();
                const bool unnamed = identified.find(track.id) == identified.end();
                const bool twin = placed.count(track.id) && identified.at(track.id) == identified.at(other.id) && other.id < track.id;
                return distance < place->second.size.head<2>().norm() / 2 && (unnamed || twin);
            });
            if (!piece) kept.push_back(track);
        }
        tracks = std::move(kept);
    }

    Object shown(const Track &track) const {
        if (const auto place = placed.find(track.id); place != placed.end()) {
            Object object = track.object;
            object.center = place->second.center;
            object.yaw = place->second.yaw;
            object.size = place->second.size;
            object.height = place->second.height;
            object.views = place->second.views;
            object.view_gap = place->second.view_gap;
            return object;
        }
        const auto name = identified.find(track.id);
        const auto size = name == identified.end() ? known_sizes.end() : known_sizes.find(name->second);
        return size == known_sizes.end() ? track.object : resized(track.object, size->second);
    }

    void updateWrist(const Text &message) {
        try {
            for (const auto &entry : YAML::Load(message.data)["objects"])
                if (entry["x"]) above[entry["name"].as<std::string>()] =
                    {entry["x"].as<double>(), entry["y"].as<double>(), entry["yaw"].as<double>(), now().seconds()};
        } catch (const YAML::Exception &) {
        }
    }

    // The wrist camera looks straight down, so its place counts until the fixed cameras see the object move.
    void refine(unsigned id, const std::string &name, const std::array<double,3> &size, const Object &seen) {
        const Eigen::Vector2d fixed = seen.center.head<2>();
        const auto view = above.find(name);
        if (view != above.end() && std::abs(now().seconds() - view->second.time) < 0.7 &&
            (fixed - Eigen::Vector2d(view->second.x, view->second.y)).norm() < 0.04)
            refined[name] = {fixed, view->second.x, view->second.y, view->second.yaw};
        const auto known = refined.find(name);
        if (known == refined.end()) return;
        if ((known->second.fixed - fixed).norm() > 0.008) {
            refined.erase(known);
            return;
        }
        Object object = seen;
        object.center.x() = known->second.x;
        object.center.y() = known->second.y;
        object.yaw = known->second.yaw;
        object.views = 3;
        placed[id] = resized(object, size);
    }

    bool calibrated(const std::string &name, int64_t stamp) const {
        const auto found = calibrations.find(name);
        if (found == calibrations.end()) return false;
        const auto &state = found->second;
        const auto time = now().nanoseconds();
        return state.valid && state.epoch > 0 && stamp >= state.epoch &&
            std::abs(time - state.heartbeat) <= age;
    }

    View view(const sensor_msgs::msg::Image &image, const Info &info, int64_t calibrated_at) {
        if (info.binning_x > 1 || info.binning_y > 1 || info.roi.x_offset || info.roi.y_offset)
            throw std::runtime_error("unsupported CameraInfo crop or binning");
        View result;
        result.lens = {{int(info.width), int(info.height)}, cv::Matx33d(info.k.data()), info.d, info.distortion_model};
        const auto transform = buffer.lookupTransform("base", image.header.frame_id, tf2::TimePointZero);
        const auto published = rclcpp::Time(transform.header.stamp).nanoseconds();
        if (published < calibrated_at || std::abs(now().nanoseconds() - published) > age)
            throw std::runtime_error("camera TF predates calibration or expired");
        result.pose = tf2::transformToEigen(transform);
        result.color = cv_bridge::toCvCopy(image, "bgr8")->image;
        return result;
    }

    bool labelsFresh() const { return std::abs(now().seconds() - labelled) < 2; }

    std::string describe(const Track &track) const {
        const auto object = shown(track);
        const auto name = names.find(track.id);
        // named objects go without the number: it counts up with every loss of sight, the Mac keeps its own
        const std::string title = labelsFresh() && name != names.end() ? name->second : cv::format("#%u ?", track.id);
        return cv::format("%s X%+.0f Y%+.0f H%.0f mm yaw%+.0f", title.c_str(), object.center.x()*1000,
                          object.center.y()*1000, object.height*1000, object.yaw*180/CV_PI);
    }

    void publishMarkers(const std::vector<Track> &tracks, const rclcpp::Time &stamp) {
        Markers array;
        Marker clear;
        clear.header.frame_id = "base";
        clear.header.stamp = stamp;
        clear.action = Marker::DELETEALL;
        array.markers.push_back(clear);
        for (const auto &track : tracks) {
            const auto object = shown(track);
            Marker marker;
            marker.header = clear.header;
            marker.ns = "box";
            marker.id = int(track.id);
            marker.type = Marker::CUBE;
            marker.lifetime = rclcpp::Duration::from_seconds(1.0);
            marker.pose.position.x = object.center.x();
            marker.pose.position.y = object.center.y();
            marker.pose.position.z = object.center.z();
            marker.pose.orientation.z = std::sin(object.yaw/2);
            marker.pose.orientation.w = std::cos(object.yaw/2);
            marker.scale.x = object.size.x();
            marker.scale.y = object.size.y();
            marker.scale.z = object.size.z();
            marker.color.r = 1;
            marker.color.g = 0.6;
            marker.color.b = 0.1;
            marker.color.a = 0.6;
            array.markers.push_back(marker);
            marker.ns = "axis";
            marker.type = Marker::ARROW;
            marker.pose.position.z = object.height + 0.005;
            marker.scale.x = object.size.x() * 0.7;
            marker.scale.y = marker.scale.z = 0.006;
            marker.color.g = marker.color.b = 0.1;
            marker.color.a = 1;
            array.markers.push_back(marker);
            marker.ns = "label";
            marker.type = Marker::TEXT_VIEW_FACING;
            marker.pose.position.z = object.height + 0.05;
            marker.pose.orientation = geometry_msgs::msg::Quaternion();
            marker.scale.x = marker.scale.y = 0;
            marker.scale.z = 0.022;
            marker.color.r = marker.color.g = marker.color.b = 1;
            marker.text = describe(track);
            array.markers.push_back(marker);
        }
        markers->publish(array);
    }

    static void caption(cv::Mat &image, const std::string &label, const cv::Rect &box, const cv::Scalar &color) {
        const auto extent = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, nullptr);
        cv::Point text(std::clamp(box.x, 0, std::max(0, image.cols - extent.width)), std::max(16, box.y - 8));
        cv::rectangle(image, text + cv::Point(-2, 4), text + cv::Point(extent.width+2, -extent.height-3),
                      {16,16,16}, -1);
        cv::putText(image, label, text, cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);
    }

    void drawOutlines(cv::Mat &image, bool webcam) const {
        if (!labelsFresh()) return;
        for (const auto &found : outlines) {
            if (found.webcam != webcam) continue;
            cv::polylines(image, std::vector<std::vector<cv::Point>>{found.points}, true, {80,255,80}, 2, cv::LINE_AA);
            const auto box = cv::boundingRect(found.points);
            caption(image, "YOLO " + found.title, {box.x, box.br().y + 28, box.width, 1}, {80,255,80});
        }
    }

    static std::vector<cv::Point> drawBox(cv::Mat &image, const View &view, const Object &object) {
        std::vector<cv::Point> corners;
        for (const auto &pixel : projectPoints(boxCorners(object), view)) corners.emplace_back(pixel);
        if (corners.size() != 8) return {};
        for (int index = 0; index < 4; ++index) {
            cv::line(image, corners[index], corners[(index+1)%4], {0,140,255}, 1, cv::LINE_AA);
            cv::line(image, corners[index+4], corners[(index+1)%4+4], {0,140,255}, 2, cv::LINE_AA);
            cv::line(image, corners[index], corners[index+4], {0,140,255}, 1, cv::LINE_AA);
        }
        return corners;
    }

    void draw(cv::Mat &image, const View &view, const std::vector<Track> &tracks, bool second) const {
        if (labelsFresh())
            for (const auto &found : outlines)
                if (found.webcam == second && found.box && std::none_of(tracks.begin(), tracks.end(), [&](const Track &track) {
                        return track.id == found.match; })) drawBox(image, view, *found.box);
        for (const auto &track : tracks) {
            const auto &outline = second ? track.object.second_outline : track.object.outline;
            if (!outline.empty())
                cv::polylines(image, std::vector<std::vector<cv::Point>>{outline}, true, {0,255,255}, 1, cv::LINE_AA);
            const auto corners = drawBox(image, view, shown(track));
            if (corners.empty()) continue;
            const auto center = shown(track).center;
            const auto mark = projectPoints({{center.x(), center.y(), center.z()}}, view);
            if (mark.size() == 1) cv::drawMarker(image, mark[0], {0,0,255}, cv::MARKER_CROSS, 14, 2);
            caption(image, describe(track), cv::boundingRect(corners), {255,255,255});
        }
    }

    void show(const std_msgs::msg::Header &header, const View &primary, const std::optional<View> &secondary,
              const std::vector<Track> &tracks) {
        const double time = now().seconds();
        if (!preview_hz || !preview.getNumSubscribers() ||
            (time >= last_preview && time - last_preview < 1 / preview_hz)) return;
        last_preview = time;
        cv::Mat canvas = primary.color.clone();
        draw(canvas, primary, tracks, false);
        drawOutlines(canvas, false);
        if (secondary) {
            cv::Mat other = secondary->color.clone();
            draw(other, *secondary, tracks, true);
            drawOutlines(other, true);
            cv::resize(other, other, {}, double(canvas.rows)/other.rows, double(canvas.rows)/other.rows, cv::INTER_AREA);
            cv::hconcat(canvas, other, canvas);
        }
        preview.publish(cv_bridge::CvImage(header, "bgr8", canvas).toImageMsg());
    }

    void update() {
        Text message;
        try {
            if (!latest || !depth_info) throw std::runtime_error("waiting for RGB-D and CameraInfo");
            const auto frame = latest;
            const auto &depth = frame->aligned_depth;
            const rclcpp::Time time(depth.header.stamp);
            const auto stamp = time.nanoseconds();
            if (std::abs(now().nanoseconds() - stamp) > age) throw std::runtime_error("RGB-D expired");
            if (!calibrated("d435i", stamp)) throw std::runtime_error("D435i calibration invalid or expired");
            if (stamp == processed) return;
            processed = stamp;
            if (epoch != calibrations["d435i"].epoch) {
                epoch = calibrations["d435i"].epoch;
                tracker->clear();
            }
            if (depth.encoding != "16UC1" || depth.header.frame_id != frame->rgb.d435i.header.frame_id ||
                depth_info->header.frame_id != depth.header.frame_id)
                throw std::runtime_error("incompatible aligned depth");
            const auto start = std::chrono::steady_clock::now();
            const View primary = view(frame->rgb.d435i, *depth_info, epoch);
            std::optional<View> secondary;
            std::string reason = use_c920 ? "" : "disabled";
            if (use_c920) {
                try {
                    if (!webcam_info || !calibrated("c920", rclcpp::Time(frame->rgb.c920.header.stamp).nanoseconds()))
                        throw std::runtime_error("C920 calibration invalid or expired");
                    secondary = view(frame->rgb.c920, *webcam_info, calibrations["c920"].epoch);
                } catch (const std::exception &error) {
                    reason = error.what();
                }
            }
            const auto raw = cv_bridge::toCvShare(depth, frame);
            const auto objects = localizer->localize(raw->image, primary, secondary ? &*secondary : nullptr);
            std::vector<Track> tracks;
            for (const auto &track : tracker->update(objects, time.seconds()))
                if (track.confirmed && track.seen == time.seconds()) tracks.push_back(track);
            identify(tracker->latest());
            mergePieces(tracks);
            addUnmeasured(tracks);

            ObjectsMessage result;
            result.header.frame_id = "base";
            result.header.stamp = depth.header.stamp;
            YAML::Emitter yaml;
            yaml << YAML::BeginMap << YAML::Key << "state" << YAML::Value << (tracks.empty() ? "NO_OBJECTS" : "TRACKING")
                 << YAML::Key << "stamp_ns" << YAML::Value << stamp
                 << YAML::Key << "count" << YAML::Value << tracks.size()
                 << YAML::Key << "c920" << YAML::Value << (secondary ? "ok" : reason)
                 << YAML::Key << "objects" << YAML::Value << YAML::BeginSeq;
            for (const auto &track : tracks) {
                const auto object = shown(track);
                const auto name = identified.find(track.id);
                const cv::Rect box = cv::boundingRect(object.outline);
                ObjectMessage entry;
                entry.id = track.id;
                entry.pose.position.x = object.center.x();
                entry.pose.position.y = object.center.y();
                entry.pose.position.z = object.center.z();
                entry.pose.orientation.z = std::sin(object.yaw/2);
                entry.pose.orientation.w = std::cos(object.yaw/2);
                entry.size.x = object.size.x();
                entry.size.y = object.size.y();
                entry.size.z = object.size.z();
                entry.yaw_deg = object.yaw * 180 / CV_PI;
                entry.height_m = object.height;
                entry.top_z_m = object.top_z;
                entry.table_z_m = object.table_z;
                entry.views = uint8_t(object.views);
                entry.view_gap_mm = object.view_gap * 1000;
                entry.observations = track.observations;
                result.objects.push_back(entry);
                yaml << YAML::Flow << YAML::BeginMap
                     << YAML::Key << "id" << YAML::Value << track.id
                     << YAML::Key << "xyz_mm" << YAML::Value << cv::format("%.1f %.1f %.1f", object.center.x()*1000,
                            object.center.y()*1000, object.center.z()*1000)
                     << YAML::Key << "size_mm" << YAML::Value << cv::format("%.1f %.1f %.1f", object.size.x()*1000,
                            object.size.y()*1000, object.size.z()*1000)
                     << YAML::Key << "yaw_deg" << YAML::Value << cv::format("%.1f", entry.yaw_deg)
                     << YAML::Key << "box_px" << YAML::Value << cv::format("%d %d %d %d", box.x, box.y, box.width, box.height)
                     << YAML::Key << "views" << YAML::Value << object.views;
                if (name != identified.end()) yaml << YAML::Key << "name" << YAML::Value << name->second;
                yaml << YAML::EndMap;
            }
            const double elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            yaml << YAML::EndSeq << YAML::Key << "processing_ms" << YAML::Value << cv::format("%.1f", elapsed) << YAML::EndMap;
            output->publish(result);
            publishMarkers(tracks, time);
            show(frame->rgb.d435i.header, primary, secondary, tracks);
            message.data = yaml.c_str();
        } catch (const std::exception &error) {
            message.data = std::string("state: INVALID\nreason: ") + error.what();
        }
        status->publish(message);
    }

public:
    ObjectNode() : Node("object_localization_node") {
        ObjectOptions options;
        options.scale = declare_parameter("depth_scale_m", options.scale);
        options.min_excess_m = declare_parameter("min_excess_m", options.min_excess_m);
        options.min_height_m = declare_parameter("min_height_m", options.min_height_m);
        options.max_height_m = declare_parameter("max_height_m", options.max_height_m);
        options.min_size_m = declare_parameter("min_size_m", options.min_size_m);
        options.max_size_m = declare_parameter("max_size_m", options.max_size_m);
        options.border_m = declare_parameter("border_m", options.border_m);
        options.max_view_gap_m = declare_parameter("max_view_gap_m", options.max_view_gap_m);
        options.min_fill = declare_parameter("min_fill", options.min_fill);
        options.marker_height_m = declare_parameter("marker_height_m", options.marker_height_m);
        options.table_window_px = declare_parameter("table_window_px", options.table_window_px);
        options.max_objects = declare_parameter("max_objects", options.max_objects);
        use_c920 = declare_parameter("use_c920", true);
        const double rate = declare_parameter("rate_hz", 10.0);
        const double max_age = declare_parameter("max_age_ms", 700.0);
        preview_hz = declare_parameter("preview_hz", 10.0);
        if (!(rate > 0 && rate <= 15 && max_age > 0 && max_age <= 2000 && preview_hz >= 0 && preview_hz <= 15))
            throw std::invalid_argument("invalid rate or age");
        min_period = 0.8 / rate;
        age = std::llround(max_age * 1e6);
        tracker.emplace(declare_parameter("track_gate_m", 0.08), declare_parameter("still_m", 0.008),
                        declare_parameter("smoothing", 0.25), declare_parameter("confirm_frames", 4));
        const auto share = ament_index_cpp::get_package_share_directory("ur10_vision");
        const auto table = YAML::LoadFile(declare_parameter("table", share + "/config/table_markers.yaml"));
        if (table["frame"].as<std::string>() != "base") throw std::invalid_argument("table frame must be base");
        Points corners;
        for (const auto &entry : table["fit"]) {
            const auto xyz = entry.second.as<std::array<double,3>>();
            if (xyz[2] != 0) throw std::invalid_argument("expected mounting plane z=0");
            corners[entry.first.as<int>()] = {xyz[0], xyz[1], xyz[2]};
        }
        localizer.emplace(options, corners);
        known_sizes = YAML::LoadFile(declare_parameter("sizes", share + "/config/object_sizes.yaml"))
            .as<std::map<std::string, std::array<double,3>>>();
        input = create_subscription<Rgbd>("/camera_sync/rgbd", rclcpp::QoS(1),
            [this](Rgbd::ConstSharedPtr frame) {
                latest = frame;
                const double time = now().seconds();
                if (time >= last_update && time - last_update < min_period) return;
                last_update = time;
                update();
            });
        depth_infos = create_subscription<Info>("/camera/camera/aligned_depth_to_color/camera_info", rclcpp::QoS(5),
            [this](Info::ConstSharedPtr info) { depth_info = info; });
        webcam_infos = create_subscription<Info>("/webcam/camera_info", rclcpp::QoS(5),
            [this](Info::ConstSharedPtr info) { webcam_info = info; });
        calibration = create_subscription<Text>("/calibration/status", 1,
            [this](const Text &message) { updateCalibration(message); });
        label_input = create_subscription<Text>("/objects/labels", 1,
            [this](const Text &message) { updateLabels(message); });
        wrist_input = create_subscription<Text>("/wrist/objects/labels", 1, [this](const Text &message) { updateWrist(message); });
        output = create_publisher<ObjectsMessage>("/objects/detections", 1);
        markers = create_publisher<Markers>("/objects/markers", 1);
        status = create_publisher<Text>("/objects/status", 1);
        preview = image_transport::create_publisher(this, "/objects/preview", rclcpp::QoS(1).get_rmw_qos_profile());
        timer = create_wall_timer(std::chrono::milliseconds(500), [this] { update(); });
    }
};
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<vision::ObjectNode>());
    rclcpp::shutdown();
}
