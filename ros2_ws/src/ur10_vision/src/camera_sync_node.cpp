#include "ur10_vision/pairer.hpp"
#include "ur10_vision/msg/camera_pair.hpp"
#include "ur10_vision/msg/synced_rgbd.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <variant>

namespace vision {
using Image = sensor_msgs::msg::Image;
using CameraPair = ur10_vision::msg::CameraPair;
using Float = std_msgs::msg::Float64;
using Text = std_msgs::msg::String;
using Matcher = Pairer<Image::ConstSharedPtr>;
using DepthMatcher = Pairer<std::variant<Matcher::Pair, Image::ConstSharedPtr>>;
using SyncedRgbd = ur10_vision::msg::SyncedRgbd;

class CameraSync : public rclcpp::Node {
    int64_t limit(const std::string &name, double default_ms) {
        double value = declare_parameter(name, default_ms);
        if (!(value > 0 && value <= 2000)) throw std::invalid_argument(name);
        return std::llround(value * 1e6);
    }

    const int64_t skew = limit("max_skew_ms", 35);
    const int64_t age = limit("max_age_ms", 350);
    const size_t capacity = static_cast<size_t>(declare_parameter("queue_size", 6));
    Matcher matcher{skew, age, capacity};
    DepthMatcher aligned{0, age, capacity};
    double preview_hz = declare_parameter("preview_hz", 3.0);
    rclcpp::Subscription<Image>::SharedPtr cameras[2];
    rclcpp::Publisher<CameraPair>::SharedPtr pairs;
    rclcpp::Subscription<Image>::SharedPtr depth_input;
    rclcpp::Publisher<SyncedRgbd>::SharedPtr rgbd;
    rclcpp::Publisher<Float>::SharedPtr difference;
    rclcpp::Publisher<Text>::SharedPtr status;
    image_transport::Publisher preview, rgbd_preview;
    rclcpp::TimerBase::SharedPtr timer;
    std::deque<double> history;
    uint64_t total = 0, previous = 0;
    uint64_t triples = 0, previous_triples = 0, invalid_depth = 0;
    double last_preview = 0, last_rgbd_preview = 0;
    std::chrono::steady_clock::time_point reported = std::chrono::steady_clock::now();

    static cv::Mat thumbnail(const Image::ConstSharedPtr &frame) {
        auto input = cv_bridge::toCvShare(frame);
        cv::Mat color, resized;
        if (frame->encoding == "yuv422_yuy2")
            cv::cvtColor(input->image, color, cv::COLOR_YUV2BGR_YUY2);
        else if (frame->encoding == "yuv422")
            cv::cvtColor(input->image, color, cv::COLOR_YUV2BGR_UYVY);
        else color = cv_bridge::toCvShare(frame, "bgr8")->image;
        cv::resize(color, resized, {640, 360}, 0, 0, cv::INTER_AREA);
        return resized;
    }

    static void fill(CameraPair &message, const Matcher::Pair &pair) {
        message.c920 = *pair.first.data;
        message.d435i = *pair.second.data;
        message.d435i_minus_c920_ns = pair.second.stamp - pair.first.stamp;
    }

    void matchDepth() {
        while (auto match = aligned.take(now().nanoseconds())) {
            const auto &pair = std::get<Matcher::Pair>(match->first.data);
            const auto &depth = std::get<Image::ConstSharedPtr>(match->second.data);
            const auto &color = *pair.second.data;
            if (now().nanoseconds() - pair.first.stamp > age ||
                color.header.frame_id.empty() || depth->header.frame_id != color.header.frame_id ||
                depth->width != color.width || depth->height != color.height ||
                depth->encoding != "16UC1" || !depth->width || !depth->height ||
                depth->step < 2ULL * depth->width || depth->data.size() != size_t(depth->step) * depth->height) {
                ++invalid_depth;
                continue;
            }
            ++triples;
            if (rgbd->get_subscription_count()) {
                auto message = std::make_unique<SyncedRgbd>();
                fill(message->rgb, pair);
                message->aligned_depth = *depth;
                rgbd->publish(std::move(message));
            }
            show(pair, rgbd_preview, last_rgbd_preview, depth);
        }
    }

    void publish(const Matcher::Pair &pair) {
        auto delta = pair.second.stamp - pair.first.stamp;
        Float value;
        value.data = delta / 1e6;
        difference->publish(value);
        history.push_back(std::abs(value.data));
        if (history.size() > 100) history.pop_front();
        ++total;
        if (pairs->get_subscription_count()) {
            auto message = std::make_unique<CameraPair>();
            fill(*message, pair);
            pairs->publish(std::move(message));
        }
        aligned.push(0, pair.second.stamp, pair, now().nanoseconds());
        matchDepth();
        show(pair, preview, last_preview, nullptr);
    }

    void show(const Matcher::Pair &pair, image_transport::Publisher &publisher,
              double &last, const Image::ConstSharedPtr &depth) {
        double time = now().seconds();
        if (!publisher.getNumSubscribers() || preview_hz == 0 ||
            (time >= last && time - last < 1 / preview_hz)) return;
        last = time;
        try {
            cv::Mat combined;
            std::vector<cv::Mat> panels{thumbnail(pair.first.data), thumbnail(pair.second.data)};
            if (depth) {
                cv::Mat resized, intensity, colored;
                cv::resize(cv_bridge::toCvShare(depth)->image, resized, {640, 360}, 0, 0, cv::INTER_NEAREST);
                resized.convertTo(intensity, CV_8U, -255.0 / 3000, 255);
                cv::applyColorMap(intensity, colored, cv::COLORMAP_TURBO);
                colored.setTo(cv::Scalar::all(0), resized == 0);
                panels.push_back(colored);
            }
            cv::hconcat(panels, combined);
            cv::rectangle(combined, {0,0}, {combined.cols, 32}, {20,20,20}, -1);
            cv::putText(combined, "C920", {12,23}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {255,255,255});
            cv::putText(combined, cv::format("D435i   dt: %+.2f ms", (pair.second.stamp - pair.first.stamp) / 1e6),
                        {652,23}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {255,255,255});
            if (depth) cv::putText(combined, "Aligned depth   RGB dt: 0 ns", {1292,23},
                                   cv::FONT_HERSHEY_SIMPLEX, 0.6, {255,255,255});
            auto header = pair.first.data->header;
            header.frame_id.clear();
            publisher.publish(cv_bridge::CvImage(header, "bgr8", combined).toImageMsg());
        } catch (const std::exception &error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
        }
    }

    void report() {
        auto time = std::chrono::steady_clock::now();
        double seconds = std::chrono::duration<double>(time - reported).count();
        std::ostringstream output;
        output << "state: " << (total == previous ? "NO_PAIRS" : "PAIRING")
               << "\npairs: " << total << "\npairs_hz: " << (total - previous) / seconds
               << "\nrgbd_state: " << (triples == previous_triples ? "NO_TRIPLES" : "MATCHED")
               << "\nrgbd_count: " << triples << "\nrgbd_hz: " << (triples - previous_triples) / seconds
               << "\nrgb_without_depth: " << aligned.dropped[0]
               << "\ndepth_unused: " << aligned.dropped[1]
               << "\ninvalid_rgbd: " << invalid_depth
               << "\nlimit_ms: " << skew / 1e6
               << "\nc920_dropped: " << matcher.dropped[0]
               << "\nd435i_dropped: " << matcher.dropped[1];
        if (!history.empty() && total != previous) {
            auto sorted = history;
            std::sort(sorted.begin(), sorted.end());
            output << "\nwindow: " << sorted.size()
                   << "\np50_abs_ms: " << sorted[(sorted.size()-1)/2]
                   << "\np95_abs_ms: " << sorted[(95 * sorted.size() - 1)/100]
                   << "\nmax_abs_ms: " << sorted.back();
        }
        reported = time;
        previous = total;
        previous_triples = triples;
        Text message;
        message.data = output.str();
        status->publish(message);
    }

public:
    CameraSync() : Node("camera_sync_node") {
        if (!(preview_hz >= 0 && preview_hz <= 30)) throw std::invalid_argument("preview_hz");
        pairs = create_publisher<CameraPair>("/camera_sync/pair", rclcpp::QoS(1).reliable());
        rgbd = create_publisher<SyncedRgbd>("/camera_sync/rgbd", rclcpp::QoS(1).reliable());
        rgbd_preview = image_transport::create_publisher(this, "/camera_sync/rgbd_preview",
                                                        rclcpp::QoS(1).get_rmw_qos_profile());
        difference = create_publisher<Float>("/camera_sync/skew_ms", 1);
        status = create_publisher<Text>("/camera_sync/status", 1);
        preview = image_transport::create_publisher(this, "/camera_sync/preview",
                                                   rclcpp::QoS(1).get_rmw_qos_profile());
        const std::string topics[] = {"/webcam/image_raw", "/camera/camera/color/image_raw"};
        auto qos = rclcpp::QoS(2);
        if (!declare_parameter("reliable_inputs", true)) qos.best_effort();
        depth_input = create_subscription<Image>("/camera/camera/aligned_depth_to_color/image_raw", qos,
            [this](Image::ConstSharedPtr depth) {
                aligned.push(1, rclcpp::Time(depth->header.stamp).nanoseconds(), depth, now().nanoseconds());
                matchDepth();
            });
        for (size_t stream = 0; stream < 2; ++stream) {
            cameras[stream] = create_subscription<Image>(topics[stream], qos,
                [this, stream](Image::ConstSharedPtr image) {
                    auto time = now().nanoseconds();
                    auto stamp = rclcpp::Time(image->header.stamp).nanoseconds();
                    matcher.push(stream, stamp, image, time);
                    while (auto pair = matcher.take(now().nanoseconds())) publish(*pair);
                });
        }
        timer = create_wall_timer(std::chrono::seconds(1), [this] { report(); });
    }
};
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<vision::CameraSync>());
    rclcpp::shutdown();
}
