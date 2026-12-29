#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <queue>
#include <string>
#include <tuple>
#include <vector>

struct Cell { int x, y; };
using Grid = std::vector<std::string>;

constexpr double cell_m = 0.05;
const double diagonal = std::sqrt(2.0);
const double infinity = std::numeric_limits<double>::infinity();

struct Result {
    std::vector<int> path;
    int expanded = 0;
};

std::vector<double> obstacle_distances(const Grid& grid)
{
    const int w = grid[0].size(), h = grid.size();
    std::vector<Cell> walls;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
            if (grid[y][x] == '#') walls.push_back({x, y});

    std::vector<double> distance(w * h, infinity);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
            for (Cell wall : walls)
                distance[y * w + x] = std::min(
                    distance[y * w + x], std::hypot(x - wall.x, y - wall.y));

    return distance;
}

Result search(const Grid& grid, Cell start, Cell goal, int version,
              const std::vector<double>& distance)
{
    const int w = grid[0].size(), h = grid.size();
    Result result;
    auto free = [&](Cell p) {
        return p.x >= 0 && p.x < w && p.y >= 0 && p.y < h
            && grid[p.y][p.x] != '#';
    };
    if (!free(start) || !free(goal)) return result;

    // D5 ① 根据版本选择曼哈顿或 Octile 距离。
    auto heuristic = [&](Cell p) {
        const int dx = std::abs(p.x - goal.x), dy = std::abs(p.y - goal.y);
        return version == 1 ? double(dx + dy)
            : std::max(dx, dy) + (diagonal - 1) * std::min(dx, dy);
    };

    const int start_id = start.y * w + start.x;
    const int goal_id = goal.y * w + goal.x;
    std::vector<double> g(w * h, infinity);
    std::vector<int> parent(w * h, -1);
    using Entry = std::tuple<double, double, int>;  // f, 入队时的 g, 下标
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pending;
    g[start_id] = 0;
    pending.emplace(heuristic(start), 0, start_id);

    const Cell moves[] = {
        {1,0}, {-1,0}, {0,1}, {0,-1}, {1,1}, {1,-1}, {-1,1}, {-1,-1}
    };
    const int move_count = version == 1 ? 4 : 8;

    while (!pending.empty()) {
        const auto [f, saved_g, current] = pending.top();
        pending.pop();
        if (saved_g > g[current]) continue;
        ++result.expanded;

        if (current == goal_id) {
            for (int i = current; i != -1; i = parent[i])
                result.path.push_back(i);
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        const Cell here{current % w, current / w};
        for (int i = 0; i < move_count; ++i) {
            const Cell next{here.x + moves[i].x, here.y + moves[i].y};
            if (!free(next)) continue;

            // D5 ② 斜走时，两侧的直走邻格也必须可通行。
            const bool slant = moves[i].x != 0 && moves[i].y != 0;
            if (slant && (!free({next.x, here.y}) || !free({here.x, next.y})))
                continue;

            // D5 ③ V3 进入靠墙格子时，额外付出代价。
            const int id = next.y * w + next.x;
            const double penalty = version == 3
                ? 2 * std::max(0.0, 3.0 - distance[id]) : 0.0;
            const double candidate = saved_g + (slant ? diagonal : 1.0) + penalty;
            if (candidate >= g[id]) continue;

            g[id] = candidate;
            parent[id] = current;
            pending.emplace(candidate + heuristic(next), candidate, id);
        }
    }
    return result;
}

int plan_from_stdin()
{
    int w, h;
    Cell start{}, goal{};
    if (!(std::cin >> w >> h >> start.x >> start.y >> goal.x >> goal.y)
        || w <= 0 || h <= 0) {
        return 2;
    }

    Grid grid(h);
    for (auto& row : grid) {
        std::cin >> row;
        if (static_cast<int>(row.size()) != w) return 2;
    }

    std::vector<double> distance(w * h);
    for (double& value : distance) {
        if (!(std::cin >> value)) return 2;
    }

    for (int id : search(grid, start, goal, 3, distance).path) {
        std::cout << id << '\n';
    }
    return 0;
}

int main(int argc, char** argv)
{

    if(argc == 2 && std::string(argv[1]) == "plan") return plan_from_stdin();

    // 墙角验收单独跑，第一张应绕两步，第二张应不可达。
    const Grid one_wall{".#", ".."}, two_walls{".#", "#."};
    for (int v : {2, 3}) {
        assert(search(one_wall, {0,0}, {1,1}, v, obstacle_distances(one_wall))
                   .path.size() == 3);
        assert(search(two_walls, {0,0}, {1,1}, v, obstacle_distances(two_walls))
                   .path.empty());
    }

    const Grid open(11, std::string(17, '.'));
    Grid clutter = open, narrow = open, u_shape = open, sealed = open;
    for (int x = 5; x <= 11; ++x) {
        clutter[5][x] = '#';
        u_shape[7][x] = '#';
    }
    clutter[1][4] = '#';
    clutter[9][12] = '#';
    for (int y = 0; y < 11; ++y) {
        narrow[y][8] = '#';
        sealed[y][8] = '#';
    }
    narrow[5][8] = '.';
    for (int y = 3; y <= 7; ++y) {
        u_shape[y][5] = '#';
        u_shape[y][11] = '#';
    }

    struct Case { const char* name; Grid grid; Cell start, goal; };
    const Case cases[] = {
        {"open", open, {1,1}, {15,9}},
        {"clutter", clutter, {1,5}, {15,5}},
        {"narrow", narrow, {1,5}, {15,5}},
        {"u_shape", u_shape, {8,5}, {8,9}},
        {"sealed", sealed, {1,5}, {15,5}}
    };

    std::cout << "map,version,success,length_m,min_clearance_m,expanded,median_ms\n";
    for (const auto& test : cases) {
        const auto distance = obstacle_distances(test.grid);
        const int w = test.grid[0].size();
        for (int v = 1; v <= 3; ++v) {
            std::vector<double> times;
            Result result;
            for (int i = 0; i < 20; ++i) {
                const auto begin = std::chrono::steady_clock::now();
                result = search(test.grid, test.start, test.goal, v, distance);
                const auto elapsed = std::chrono::steady_clock::now() - begin;
                times.push_back(std::chrono::duration<double, std::milli>(elapsed).count());
            }
            std::sort(times.begin(), times.end());

            double length = 0, clearance = infinity;
            for (std::size_t i = 0; i < result.path.size(); ++i) {
                const int p = result.path[i];
                clearance = std::min(clearance, distance[p]);
                if (i > 0) {
                    const int prev = result.path[i - 1];
                    length += std::hypot(p % w - prev % w, p / w - prev / w);
                }
            }

            const bool success = !result.path.empty();
            std::cout << test.name << ",V" << v << ',' << success << ',';
            if (success) std::cout << length * cell_m;
            std::cout << ',';
            if (std::isfinite(clearance)) std::cout << clearance * cell_m;
            std::cout << ',' << result.expanded << ',' << (times[9] + times[10]) / 2 << '\n';
        }
    }
}