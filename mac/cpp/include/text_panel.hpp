#pragma once
#include <memory>
#include <string>
#include <vector>

namespace ur10 {
struct Image {
    int width = 0, height = 0;
    std::vector<unsigned char> rgb;  // top row first
};

enum class Corner { top_left, top_right, bottom_left };

struct Panel {
    Corner corner;
    std::vector<std::pair<std::string, std::string>> rows;  // two columns

    bool operator==(const Panel &) const = default;
};

std::vector<std::string> wrap(const std::string &text, size_t width);

// Draws text as images: one draw call per panel, while MuJoCo's own text needs one per character.
class PanelPainter {
public:
    PanelPainter();
    ~PanelPainter();
    void setSize(int pixels);
    Image paint(const Panel &panel);

private:
    struct Font;
    std::unique_ptr<Font> font_;
};
}
