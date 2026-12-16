#pragma once
#include "detection.hpp"
#include <functional>
#include <map>
#include <utility>

namespace ur10 {
// One steady number per object: survives the robot hiding it, people moving it and taking it away for a while.
// The ids of the Jetson change whenever it loses an object, so they only link one message to the next.
class ObjectMemory {
public:
    struct View {
        std::function<bool(const Footprint &)> hidden;  // the robot blocks the depth camera's view
        std::function<bool(const Outline &)> clear;     // nothing is between the outline and its camera
        bool labelled = true;                           // the classifier runs
        bool depth_live = true;                         // the depth camera works
    };
    using Renamed = std::map<int64_t, int64_t>;  // number -> older number of the same object

    Renamed update(const std::vector<Detection> &found, const View &view, double now);
    std::vector<Detection> objects() const;  // sorted by number

private:
    using Numbers = std::vector<int64_t>;

    Detection *find(int64_t number);
    const Detection *find(int64_t number) const;
    void store(Detection object);
    void erase(int64_t number);
    int64_t freeNumber(const Numbers &here) const;
    void drop(int64_t number, bool remember = true);
    Renamed recognise(const Numbers &here, bool labelled);

    std::vector<Detection> objects_;                     // in the order they appeared
    std::map<int64_t, int64_t> numbers_;                 // id of the Jetson -> number
    std::map<int64_t, double> missing_;                  // number -> since when it should be visible but is not
    std::vector<std::pair<int64_t, std::string>> gone_;  // number, class of objects taken away, latest last
};

std::vector<Detection> trusted(const std::vector<Detection> &found, const ObjectMemory::View &view);
}
