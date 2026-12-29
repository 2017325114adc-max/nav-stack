#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <queue>
#include <string>
#include <tuple>
#include <vector>

struct Cell {
    int x, y;
};

using Grid = std::vector<std::string>;

struct Result {
    const char* status = "起点或终点无效";
    int cost = -1;
    int expanded = 0;
    std::vector<Cell> path;
};

Result search(const Grid& grid, Cell start, Cell goal, bool use_astar)
{
    Result result;
    if (grid.empty() || grid.front().empty()) {
        return result;
    }

    const int width = static_cast<int>(grid.front().size());
    const int height = static_cast<int>(grid.size());

    auto passable = [&](Cell p) {
        return p.x >= 0 && p.x < width && p.y >= 0 && p.y < height
            && grid[p.y][p.x] != '#';
    };
    if (!passable(start) || !passable(goal)) {
        return result;
    }

    auto index = [width](Cell p) { return p.y * width + p.x; };
    auto heuristic = [=](Cell p) {
        return use_astar ? std::abs(p.x - goal.x) + std::abs(p.y - goal.y) : 0;
    };

    const int start_id = index(start);
    const int goal_id = index(goal);
    std::vector<int> g(width * height, std::numeric_limits<int>::max());
    std::vector<int> parent(width * height, -1);

    // 先按 f 从小到大取。f 相同时，先取 h 较小的格子。
    using Entry = std::tuple<int, int, int>;  // f, h, 格子下标
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pending;
    g[start_id] = 0;
    pending.emplace(heuristic(start), heuristic(start), start_id);

    const Cell steps[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    result.status = "不可达";

    while (!pending.empty()) {
        const auto [f, h, current] = pending.top();
        pending.pop();

        if (f != g[current] + h) {
            continue;
        }
        ++result.expanded;
        

        if (current == goal_id) {
            result.status = "找到路径";
            result.cost = g[current];
            for (int p = goal_id; p != -1; p = parent[p]) {
                result.path.push_back({p % width, p / width});
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        const Cell here{current % width, current / width};
        for (Cell step : steps) {
            const Cell next{here.x + step.x, here.y + step.y};
            if (!passable(next)) {
                continue;
            }

            const int next_id = index(next);
            const int next_g = g[current] + 1;
            if (next_g >= g[next_id]) {
                continue;
            }

            g[next_id] = next_g;
            parent[next_id] = current;
            const int next_h = heuristic(next);
            pending.emplace(next_g + next_h, next_h, next_id);
        }
    }
    return result;
}

void compare(const Grid& grid, Cell start, Cell goal)
{
    for (bool use_astar : {false, true}) {
        const auto begin = std::chrono::steady_clock::now();
        const Result result = search(grid, start, goal, use_astar);
        const auto elapsed = std::chrono::steady_clock::now() - begin;
        const double ms = std::chrono::duration<double, std::milli>(elapsed).count();

        std::cout << (use_astar ? "A*" : "Dijkstra")
                  << "  " << result.status
                  << "  扩展=" << result.expanded
                  << "  耗时=" << ms << " ms\n";

        if (result.cost >= 0) {
            std::cout << "代价=" << result.cost << "\n路径 ";
            for (Cell p : result.path) {
                std::cout << '(' << p.x << ',' << p.y << ") ";
            }
            std::cout << '\n';
        }
    }
}

int main()
{
    Grid grid{
        "....#.....",
        "....#.....",
        "....#.....",
        "....#.....",
        "..........",
        "....#.....",
        "....#.....",
    };
    const Cell start{1, 1};
    const Cell goal{8, 1};

    std::cout << "墙上有缺口\n";
    compare(grid, start, goal);

    grid[4][4] = '#';
    std::cout << "\n封住缺口\n";
    compare(grid, start, goal);
}