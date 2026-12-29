#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

class GridMap {
public:
    GridMap(int width, int height, double resolution,
            double origin_x, double origin_y)
        : width_(width), height_(height), resolution_(resolution),
          origin_x_(origin_x), origin_y_(origin_y),
          cells_(width * height, -1) {}

    void addRay(double start_x, double start_y, double hit_x, double hit_y)
{
    int x = toCell(start_x, origin_x_);
    int y = toCell(start_y, origin_y_);
    const int end_x = toCell(hit_x, origin_x_);
    const int end_y = toCell(hit_y, origin_y_);

    const int dx = std::abs(end_x - x);
    const int dy = std::abs(end_y - y);
    const int step_x = x < end_x ? 1 : -1;
    const int step_y = y < end_y ? 1 : -1;

    const bool steep = dy > dx;
    const int main_distance = steep ? dy : dx;
    const int other_distance = steep ? dx : dy;

    int error = 2 * other_distance - main_distance;

    while (x >= 0 && x < width_ && y >= 0 && y < height_) {
        const bool at_hit = x == end_x && y == end_y;
        cells_[y * width_ + x] = at_hit ? 100 : 0;
        if (at_hit) {
            break;
        }

        const bool move_other_axis = error >= 0;

        if (steep) {
            y += step_y;
        } else {
            x += step_x;
        }

        if (move_other_axis) {
            if (steep) {
                x += step_x;
            } else {
                y += step_y;
            }
            error += 2 * other_distance - 2 * main_distance;
        } else {
            error += 2 * other_distance;
        }
    }
}

    const std::vector<std::int8_t>& cells() const { return cells_; }

private:
    int toCell(double position, double origin) const
    {
        return static_cast<int>(std::floor((position - origin) / resolution_));
    }

    int width_, height_;
    double resolution_, origin_x_, origin_y_;
    std::vector<std::int8_t> cells_;
};