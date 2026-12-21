#pragma once
#include "object_stream.hpp"
#include <functional>

namespace ur10 {
class RosRobot {
public:
    using State = std::function<void(const std::string &)>;
    using StartReply = std::function<void(bool, const std::string &)>;

    explicit RosRobot(State state);
    ~RosRobot();

    bool send(std::string text);
    bool startReady() const;
    int64_t start(StartReply reply);
    void cancelStart(int64_t request);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

class RosObjects {
public:
    using Objects = std::function<void(DetectionMessage)>;
    using Labels = std::function<void(const std::string &)>;
    using Cameras = std::function<void(const CameraPositions &)>;

    RosObjects(Objects objects, Labels labels, Cameras cameras);
    ~RosObjects();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
