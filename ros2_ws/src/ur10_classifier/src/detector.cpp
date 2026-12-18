#include "ur10_classifier/detector.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>
#include <torch/script.h>
#include <torch/torch.h>

namespace classifier {
namespace {
using torch::indexing::Slice;
namespace functional = torch::nn::functional;

constexpr int stride = 32;         // the network input is a multiple of this
constexpr int mask_stride = 4;     // network pixels per mask pixel
constexpr float max_overlap = 0.5f;  // more than this is the same object
constexpr int64_t max_objects = 1000;

int rounded(double value) {
    return static_cast<int>(std::nearbyint(value));
}

// Where a picture lies after it was scaled to the network input and padded.
struct Letterbox {
    cv::Size input, content;
    int left, top;

    Letterbox(const cv::Size &image, int size) {
        const double scale = std::min(double(size) / image.height, double(size) / image.width);
        content = {std::max(rounded(image.width * scale), 1), std::max(rounded(image.height * scale), 1)};
        const double horizontal = ((size - content.width) % stride) / 2.0;
        const double vertical = ((size - content.height) % stride) / 2.0;
        left = rounded(horizontal - 0.1);
        top = rounded(vertical - 0.1);
        input = {content.width + left + rounded(horizontal + 0.1), content.height + top + rounded(vertical + 0.1)};
    }

    cv::Mat apply(const cv::Mat &image) const {
        cv::Mat resized, padded;
        if (image.size() == content) resized = image;
        else cv::resize(image, resized, content, 0, 0, cv::INTER_LINEAR);
        cv::copyMakeBorder(resized, padded, top, input.height - content.height - top, left,
                           input.width - content.width - left, cv::BORDER_CONSTANT, cv::Scalar::all(114));
        return padded;
    }
};

// Keeps the most confident of overlapping boxes of one class. Rows: x0, y0, x1, y1, confidence, class.
std::vector<int64_t> strongest(const torch::Tensor &rows) {
    const auto row = rows.accessor<float, 2>();
    std::vector<int64_t> order(rows.size(0)), kept;
    std::iota(order.begin(), order.end(), 0);
    std::ranges::stable_sort(order, [&](int64_t first, int64_t second) { return row[first][4] > row[second][4]; });
    auto box = [&](int64_t index) {
        return cv::Rect2f(cv::Point2f(row[index][0], row[index][1]), cv::Point2f(row[index][2], row[index][3]));
    };
    for (int64_t candidate : order) {
        const bool hidden = std::ranges::any_of(kept, [&](int64_t other) {
            return row[other][5] == row[candidate][5] && overlap(box(other), box(candidate)) > max_overlap;
        });
        if (hidden) continue;
        kept.push_back(candidate);
        if (int64_t(kept.size()) == max_objects) break;
    }
    return kept;
}

// Masks in the size of the picture from the mask coefficients of each object.
torch::Tensor drawMasks(const torch::Tensor &prototypes, const torch::Tensor &coefficients, const Letterbox &letterbox,
                        const cv::Size &image) {
    const int64_t height = prototypes.size(1), width = prototypes.size(2);
    auto masks = coefficients.matmul(prototypes.view({prototypes.size(0), -1})).view({1, -1, height, width});
    const int right = letterbox.input.width - letterbox.content.width, bottom = letterbox.input.height - letterbox.content.height;
    const int factor = mask_stride / std::gcd(mask_stride, letterbox.top | letterbox.left | right | bottom);
    auto resize = [](const torch::Tensor &source, int64_t rows, int64_t columns) {
        return functional::interpolate(source, functional::InterpolateFuncOptions().size(std::vector<int64_t>{rows, columns})
                                                   .mode(torch::kBilinear).align_corners(false));
    };
    if (factor > 1) masks = resize(masks, height * factor, width * factor);
    const int shrink = mask_stride / factor;
    const int left = letterbox.left / shrink, top = letterbox.top / shrink;
    masks = masks.index({Slice(), Slice(), Slice(top, top + letterbox.content.height / shrink),
                         Slice(left, left + letterbox.content.width / shrink)});
    return resize(masks, image.height, image.width)[0].gt(0).to(torch::kUInt8).mul(255).cpu().contiguous();
}

void trace(const cv::Mat &mask, Found &found) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) return;
    for (const auto &contour : contours) found.outline.insert(found.outline.end(), contour.begin(), contour.end());
    const auto largest = std::ranges::max_element(contours, {}, [](const auto &contour) { return cv::contourArea(contour); });
    found.body.assign(largest->begin(), largest->end());
}
}

struct Detector::Network {
    torch::Device device;
    torch::jit::Module module;
    std::vector<std::string> names;

    Network(const std::string &model, const std::string &name) : device(name == "cpu" ? "cpu" : "cuda:" + name) {
        torch::jit::ExtraFilesMap files{{"config.txt", ""}};
        module = torch::jit::load(model, device, files);
        module.eval();
        const auto classes = nlohmann::json::parse(files.at("config.txt")).at("names");
        names.resize(classes.size());
        for (const auto &[index, text] : classes.items()) names.at(std::stoul(index)) = text.get<std::string>();
    }
};

Detector::Detector(const std::string &model, const std::string &device) {
    torch::jit::setGraphExecutorOptimize(false);  // would recompile for every new image size
    network_ = std::make_unique<Network>(model, device);
}

Detector::~Detector() = default;

std::vector<std::vector<Found>> Detector::detect(const std::vector<cv::Mat> &images, int size, float confidence) {
    if (images.empty()) return {};
    const c10::InferenceMode guard;
    const Letterbox letterbox(images[0].size(), size);
    std::vector<torch::Tensor> batch;
    for (const auto &image : images) {
        if (image.size() != images[0].size() || image.type() != CV_8UC3) throw std::invalid_argument("images of one size and BGR expected");
        cv::Mat input = letterbox.apply(image);
        batch.push_back(torch::from_blob(input.data, {input.rows, input.cols, 3}, torch::kUInt8).clone());
    }
    const auto input = torch::stack(batch).to(network_->device).permute({0, 3, 1, 2}).flip(1).to(torch::kFloat32).div(255);
    const auto output = network_->module.forward({input}).toTuple()->elements();
    const auto predictions = output.at(0).toTensor(), prototypes = output.at(1).toTensor();

    const int64_t classes = static_cast<int64_t>(network_->names.size());
    const cv::Size image = images[0].size();
    const cv::Rect2f whole(0, 0, image.width, image.height);
    const double scale_x = double(letterbox.content.width) / image.width, scale_y = double(letterbox.content.height) / image.height;
    std::vector<std::vector<Found>> result(images.size());
    for (size_t index = 0; index < images.size(); ++index) {
        auto rows = predictions[index].transpose(0, 1);  // x, y, width, height, class scores, mask coefficients
        const auto scores = rows.index({Slice(), Slice(4, 4 + classes)});
        rows = rows.index({std::get<0>(scores.max(1)) > confidence});
        if (!rows.size(0)) continue;
        const auto [best, kind] = rows.index({Slice(), Slice(4, 4 + classes)}).max(1, true);
        const auto middle = rows.index({Slice(), Slice(0, 2)}), half = rows.index({Slice(), Slice(2, 4)}) / 2;
        const auto boxes = torch::cat({middle - half, middle + half, best, kind.to(torch::kFloat32)}, 1).cpu();
        const auto kept = strongest(boxes);
        const auto selected = torch::tensor(kept).to(network_->device);
        const auto masks = drawMasks(prototypes[index], rows.index_select(0, selected).index({Slice(), Slice(4 + classes)}),
                                     letterbox, image);
        const auto box = boxes.accessor<float, 2>();
        for (size_t entry = 0; entry < kept.size(); ++entry) {
            const auto row = box[kept[entry]];
            auto corner = [&](int column) {
                return cv::Point2f((row[column] - letterbox.left) / scale_x, (row[column + 1] - letterbox.top) / scale_y);
            };
            Found found{network_->names.at(static_cast<size_t>(row[5])), row[4], cv::Rect2f(corner(0), corner(2)) & whole, {}};
            const cv::Mat mask(image, CV_8U, const_cast<uint8_t *>(masks[entry].data_ptr<uint8_t>()));
            const cv::Point first(std::ceil(found.box.x), std::ceil(found.box.y));
            const cv::Point last(std::ceil(found.box.br().x), std::ceil(found.box.br().y));
            cv::Mat inside = cv::Mat::zeros(image, CV_8U);
            const cv::Rect area(first, last);
            mask(area).copyTo(inside(area));
            trace(inside, found);
            if (!found.outline.empty()) result[index].push_back(std::move(found));
        }
    }
    return result;
}
}
