#include "text_panel.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#define STB_TRUETYPE_IMPLEMENTATION
#include <stb_truetype.h>

namespace ur10 {
namespace {
constexpr const char *font_files[] = {"/System/Library/Fonts/Menlo.ttc",
                                      "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"};
constexpr size_t longest_line = 80;
constexpr int padding = 10;  // px
using Color = std::array<int, 3>;
constexpr Color background{24, 28, 34}, label_color{150, 165, 180}, text_color{240, 240, 240}, alarm_color{255, 120, 110};

struct Glyph {
    int width = 0, height = 0, left = 0, top = 0;
    std::vector<unsigned char> coverage;
};
}

struct PanelPainter::Font {
    std::vector<unsigned char> file;
    stbtt_fontinfo info{};
    int size = 0, ascent = 0;
    float scale = 0, advance = 0;
    std::map<char, Glyph> glyphs;

    const Glyph &glyph(char character) {
        auto [entry, added] = glyphs.try_emplace(character);
        Glyph &glyph = entry->second;
        if (added) {
            const int code = static_cast<unsigned char>(character) < 128 ? character : '?';
            unsigned char *bitmap = stbtt_GetCodepointBitmap(&info, scale, scale, code, &glyph.width, &glyph.height,
                                                             &glyph.left, &glyph.top);
            if (bitmap) glyph.coverage.assign(bitmap, bitmap + glyph.width * glyph.height);
            stbtt_FreeBitmap(bitmap, nullptr);
        }
        return glyph;
    }

    void draw(Image &image, int left, int top, const std::string &text, const Color &color) {
        for (size_t index = 0; index < text.size(); ++index) {
            const Glyph &shape = glyph(text[index]);
            const int x0 = left + std::lround(index * advance) + shape.left, y0 = top + ascent + shape.top;
            for (int row = 0; row < shape.height; ++row)
                for (int column = 0; column < shape.width; ++column) {
                    const int x = x0 + column, y = y0 + row;
                    if (x < 0 || y < 0 || x >= image.width || y >= image.height) continue;
                    const int weight = shape.coverage[row * shape.width + column];
                    unsigned char *pixel = &image.rgb[3 * (y * image.width + x)];
                    for (int channel = 0; channel < 3; ++channel)
                        pixel[channel] = (pixel[channel] * (255 - weight) + color[channel] * weight) / 255;
                }
        }
    }
};

std::vector<std::string> wrap(const std::string &text, size_t width) {
    if (text.size() <= width) return {text};
    std::vector<std::string> lines;
    std::string rest = text;
    while (rest.size() > width) {
        size_t cut = rest.rfind(' ', width);
        if (cut == std::string::npos || cut == 0) cut = width;
        lines.push_back(rest.substr(0, cut));
        rest.erase(0, cut);
        rest.erase(0, std::min(rest.find_first_not_of(' '), rest.size()));
    }
    if (!rest.empty()) lines.push_back(rest);
    return lines;
}

PanelPainter::PanelPainter() : font_(std::make_unique<Font>()) {
    for (const char *name : font_files) {
        std::ifstream file(name, std::ios::binary);
        if (!file) continue;
        font_->file.assign(std::istreambuf_iterator<char>(file), {});
        if (stbtt_InitFont(&font_->info, font_->file.data(), stbtt_GetFontOffsetForIndex(font_->file.data(), 0))) return;
    }
    throw std::runtime_error("no monospace font found");
}

PanelPainter::~PanelPainter() = default;

void PanelPainter::setSize(int pixels) {
    if (pixels == font_->size) return;
    font_->size = pixels;
    font_->glyphs.clear();
    font_->scale = stbtt_ScaleForMappingEmToPixels(&font_->info, static_cast<float>(pixels));
    int ascent, width;
    stbtt_GetFontVMetrics(&font_->info, &ascent, nullptr, nullptr);
    stbtt_GetCodepointHMetrics(&font_->info, 'M', &width, nullptr);
    font_->ascent = std::lround(ascent * font_->scale);
    font_->advance = width * font_->scale;
}

Image PanelPainter::paint(const Panel &panel) {
    std::vector<std::pair<std::string, std::string>> rows;
    for (const auto &[label, text] : panel.rows) {
        auto lines = wrap(text, longest_line);
        for (size_t index = 0; index < lines.size(); ++index) rows.emplace_back(index ? "" : label, lines[index]);
    }
    size_t label_width = 0, text_width = 0;
    for (const auto &[label, text] : rows) {
        label_width = std::max(label_width, label.size());
        text_width = std::max(text_width, text.size());
    }
    const int line = std::lround(font_->size * 1.3);
    const int second = std::lround(font_->advance * (label_width + 2));
    Image image;
    image.width = second + std::lround(font_->advance * text_width) + 2 * padding;
    image.height = line * static_cast<int>(rows.size()) + 2 * padding;
    image.rgb.resize(3 * static_cast<size_t>(image.width) * image.height);
    for (size_t index = 0; index < image.rgb.size(); ++index) image.rgb[index] = background[index % 3];
    for (size_t index = 0; index < rows.size(); ++index) {
        const auto &[label, text] = rows[index];
        const int top = padding + static_cast<int>(index) * line;
        font_->draw(image, padding, top, label, label_color);
        font_->draw(image, padding + second, top, text,
                    text.find("E-STOP") == std::string::npos ? text_color : alarm_color);
    }
    return image;
}
}
