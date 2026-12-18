#include "object_memory.hpp"
#include <algorithm>
#include <cmath>
#include <ranges>

namespace ur10 {
namespace {
constexpr double same_place = 0.03;    // m, something this close to a missing object is that object
constexpr double same_size = 0.25;     // relative difference allowed between objects without a class
constexpr double gone_after = 1.5;     // s in plain view without a detection
constexpr double forget_hidden = 60;   // s
constexpr double sure = 0.6;           // confidence of an outline that has to do without depth

bool contains(const auto &values, const auto &wanted) {
    return std::ranges::find(values, wanted) != std::ranges::end(values);
}

bool sameSize(const Detection &first, const Detection &second) {
    for (auto side : {&Footprint::length, &Footprint::width, &Footprint::z})
        if (std::abs(first.*side - second.*side) > same_size * std::max(first.*side, second.*side)) return false;
    return true;
}

// The class decides. Size only counts where a class is missing: a half hidden object measures too small.
bool sameObject(const Detection &newer, const Detection &older, bool labelled) {
    if (newer.name && older.name) return newer.name == older.name;
    return sameSize(newer, older) && (!older.name || !labelled);
}
}

double distance(const Footprint &first, const Footprint &second) {
    return std::hypot(first.x - second.x, first.y - second.y);
}

// One camera that sees an object well is enough. The depth pose counts where the depth camera has a free view of it,
// elsewhere the outline of a camera with a free view.
std::vector<Detection> trusted(const std::vector<Detection> &found, const ObjectMemory::View &view) {
    std::vector<Detection> result;
    for (Detection object : found) {
        const auto outline = std::ranges::find_if(object.outlines, view.clear);
        const bool clear = outline != object.outlines.end();
        if (object.depth && object.views == 3) {
            object.source = "depth";
            result.push_back(std::move(object));
        } else if (object.depth && !view.hidden(object) && (!clear || !view.hidden(*outline))) {
            if (clear && outline->confidence >= sure && !object.name) {
                object.name = outline->name;
                object.confidence = outline->confidence;
                object.judged = true;
            }
            object.source = "depth";
            result.push_back(std::move(object));
        } else if (clear && (object.depth || !view.depth_live || view.hidden(*outline) || outline->confidence >= sure)) {
            static_cast<Footprint &>(object) = *outline;
            object.source = outline->camera;
            object.name = outline->name;
            object.confidence = outline->confidence;
            result.push_back(std::move(object));
        }
    }
    return result;
}

ObjectMemory::Renamed ObjectMemory::update(const std::vector<Detection> &found, const View &view, double now) {
    Numbers here;
    std::vector<std::pair<int64_t, Detection>> visible;
    std::vector<Detection> waiting;
    auto assign = [&](int64_t number, Detection object) {
        here.push_back(number);
        visible.emplace_back(number, std::move(object));
    };
    for (auto &object : trusted(found, view)) {
        const auto number = numbers_.find(object.id);
        if (number != numbers_.end() && find(number->second) && !contains(here, number->second))
            assign(number->second, std::move(object));
        else
            waiting.push_back(std::move(object));
    }
    for (auto &object : waiting) {
        const Detection *nearest = nullptr;
        for (const auto &known : objects_)
            if (!contains(here, known.id) && distance(object, known) < same_place &&
                (!nearest || distance(object, known) < distance(object, *nearest))) nearest = &known;
        assign(nearest ? nearest->id : freeNumber(here), std::move(object));
    }
    for (auto &[number, object] : visible) {
        std::erase_if(numbers_, [&](const auto &entry) { return entry.second == number; });
        numbers_[object.id] = number;
        const Detection *old = find(number);
        object.id = number;
        object.first = old ? old->first : now;
        object.seen = now;
        object.hidden = false;
        object.settled = old && old->settled;
        if (old && !object.judged) {
            object.name = old->name;
            object.confidence = old->confidence;
        }
        store(object);
        missing_.erase(number);
    }
    Numbers absent;
    for (const auto &object : objects_)
        if (!contains(here, object.id)) absent.push_back(object.id);
    for (int64_t number : absent) {
        Detection &object = *find(number);
        if (std::ranges::any_of(here, [&](int64_t other) { return distance(*find(other), object) < same_place; })) {
            drop(number, false);
        } else if (view.hidden(object)) {
            object.hidden = true;
            missing_.erase(number);
            if (now - object.seen > forget_hidden) drop(number);
        } else if (now - missing_.try_emplace(number, now).first->second > gone_after) {
            drop(number);
        }
    }
    return recognise(here, view.labelled);
}

// What the camera sees beats what is remembered: something of the same class that turned up after an object was hidden
// or taken away is that object.
ObjectMemory::Renamed ObjectMemory::recognise(const Numbers &here, bool labelled) {
    std::vector<std::pair<int64_t, int64_t>> merged;
    auto isNew = [&](int64_t number) { return contains(merged | std::views::keys, number); };
    auto isOld = [&](int64_t number) { return contains(merged | std::views::values, number); };

    std::vector<const Detection *> remembered;
    for (const auto &object : objects_)
        if (object.hidden && !contains(here, object.id)) remembered.push_back(&object);
    std::ranges::stable_sort(remembered, std::greater(), &Detection::seen);
    for (const Detection *old : remembered) {
        Numbers candidates;
        for (int64_t number : here)
            if (!isNew(number) && find(number)->first > old->seen && sameObject(*find(number), *old, labelled))
                candidates.push_back(number);
        if (candidates.size() == 1) merged.emplace_back(candidates[0], old->id);
    }
    for (int64_t number : here) {
        Detection &object = *find(number);
        if (isNew(number) || contains(gone_ | std::views::keys, number) || !object.name || object.settled) continue;
        const auto back = std::find_if(gone_.rbegin(), gone_.rend(), [&](const auto &entry) {
            return entry.second == *object.name && !isOld(entry.first);
        });
        if (back != gone_.rend()) merged.emplace_back(number, back->first);
        else object.settled = true;
    }
    auto forgetGone = [&](int64_t number) {
        std::erase_if(gone_, [&](const auto &entry) { return entry.first == number; });
    };
    for (const auto &[number, old] : merged) {
        Detection object = *find(number);
        erase(number);
        object.id = old;
        object.settled = true;
        store(std::move(object));
        for (auto &entry : numbers_)
            if (entry.second == number) entry.second = old;
        missing_.erase(old);
        forgetGone(old);
    }
    for (int64_t number : here)
        if (const Detection *object = find(number); object && object->settled) forgetGone(number);
    return Renamed(merged.begin(), merged.end());
}

std::vector<Detection> ObjectMemory::objects() const {
    auto result = objects_;
    std::ranges::sort(result, {}, &Detection::id);
    return result;
}

Detection *ObjectMemory::find(int64_t number) {
    const auto found = std::ranges::find(objects_, number, &Detection::id);
    return found == objects_.end() ? nullptr : &*found;
}

const Detection *ObjectMemory::find(int64_t number) const {
    const auto found = std::ranges::find(objects_, number, &Detection::id);
    return found == objects_.end() ? nullptr : &*found;
}

void ObjectMemory::store(Detection object) {
    if (Detection *known = find(object.id)) *known = std::move(object);
    else objects_.push_back(std::move(object));
}

void ObjectMemory::erase(int64_t number) {
    std::erase_if(objects_, [&](const Detection &object) { return object.id == number; });
}

int64_t ObjectMemory::freeNumber(const Numbers &here) const {
    int64_t number = 1;
    while (find(number) || contains(gone_ | std::views::keys, number) || contains(here, number)) ++number;
    return number;
}

void ObjectMemory::drop(int64_t number, bool remember) {
    const auto name = find(number)->name;
    erase(number);
    missing_.erase(number);
    if (!remember || !name) return;
    std::erase_if(gone_, [&](const auto &entry) { return entry.first == number; });
    gone_.emplace_back(number, *name);
}
}
