#pragma once
#include "ur10_classifier/table_search.hpp"

namespace classifier {
// The objects measured with the depth camera: text of /objects/status.
struct Status {
    std::optional<int64_t> stamp;  // ns, picture the objects were measured in
    std::vector<Measured> objects;
};

Status parseStatus(const std::string &text);  // throws std::exception if it is malformed
}
