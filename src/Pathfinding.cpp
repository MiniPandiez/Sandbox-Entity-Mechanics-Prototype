#include "Pathfinding.h"

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <functional>
#include <queue>
#include <stdexcept>
#include <tuple>

OccupancyGrid::OccupancyGrid(int width, int height) : width_(width), height_(height) {
    if (width <= 0 || height <= 0) {
        throw std::invalid_argument("grid width and height must be positive");
    }
    blocked_.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0u);
}

OccupancyGrid OccupancyGrid::fromRows(const std::vector<std::string>& rows) {
    if (rows.empty() || rows.front().empty()) {
        throw std::invalid_argument("grid needs at least one non-empty row");
    }
    OccupancyGrid grid(static_cast<int>(rows.front().size()), static_cast<int>(rows.size()));
    for (std::size_t y = 0; y < rows.size(); ++y) {
        if (rows[y].size() != rows.front().size()) {
            throw std::invalid_argument("all grid rows must have the same length");
        }
        for (std::size_t x = 0; x < rows[y].size(); ++x) {
            const char c = rows[y][x];
            if (c != '.' && c != '#') {
                throw std::invalid_argument("grid rows may only contain '.' and '#'");
            }
            grid.setBlocked({static_cast<int>(x), static_cast<int>(y)}, c == '#');
        }
    }
    return grid;
}

bool OccupancyGrid::inBounds(Cell cell) const noexcept {
    return cell.x >= 0 && cell.y >= 0 && cell.x < width_ && cell.y < height_;
}

std::size_t OccupancyGrid::index(Cell cell) const noexcept {
    return static_cast<std::size_t>(cell.y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(cell.x);
}

bool OccupancyGrid::isBlocked(Cell cell) const noexcept {
    return !inBounds(cell) || blocked_[index(cell)] != 0u;
}

void OccupancyGrid::setBlocked(Cell cell, bool blocked) {
    if (!inBounds(cell)) {
        throw std::out_of_range("cell is outside the grid");
    }
    blocked_[index(cell)] = blocked ? 1u : 0u;
}

PlanResult planPath(const OccupancyGrid& grid, Cell start, Cell goal, Heuristic heuristic) {
    PlanResult result;
    if (grid.isBlocked(start) || grid.isBlocked(goal)) {
        return result;
    }

    const int width = grid.width();
    const std::size_t cellCount = static_cast<std::size_t>(width) * static_cast<std::size_t>(grid.height());
    auto indexOf = [width](Cell c) { return c.y * width + c.x; };
    auto estimate = [&](Cell c) {
        return heuristic == Heuristic::Manhattan ? std::abs(c.x - goal.x) + std::abs(c.y - goal.y) : 0;
    };

    std::vector<int> costSoFar(cellCount, INT_MAX);
    std::vector<int> parent(cellCount, -1);
    std::vector<unsigned char> closed(cellCount, 0u);

    // Open list ordered by (estimated total cost, -cost so far, cell index): lowest estimate first,
    // then the deeper cell, which reaches the goal sooner when estimates tie. Fully deterministic.
    using Entry = std::tuple<int, int, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;

    const int startIndex = indexOf(start);
    costSoFar[static_cast<std::size_t>(startIndex)] = 0;
    open.emplace(estimate(start), 0, startIndex);

    const Cell moves[4] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    while (!open.empty()) {
        const int current = std::get<2>(open.top());
        open.pop();
        const std::size_t cur = static_cast<std::size_t>(current);
        if (closed[cur] != 0u) {
            continue;  // a stale entry: this cell was already reached more cheaply
        }
        closed[cur] = 1u;
        ++result.nodesExpanded;

        const Cell cell{current % width, current / width};
        if (cell == goal) {
            for (int at = current; at != -1; at = parent[static_cast<std::size_t>(at)]) {
                result.path.push_back({at % width, at / width});
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const Cell& move : moves) {
            const Cell next{cell.x + move.x, cell.y + move.y};
            if (grid.isBlocked(next)) {
                continue;
            }
            const std::size_t nextIndex = static_cast<std::size_t>(indexOf(next));
            if (closed[nextIndex] != 0u) {
                continue;
            }
            const int newCost = costSoFar[cur] + 1;
            if (newCost < costSoFar[nextIndex]) {
                costSoFar[nextIndex] = newCost;
                parent[nextIndex] = current;
                open.emplace(newCost + estimate(next), -newCost, static_cast<int>(nextIndex));
            }
        }
    }
    return result;  // goal unreachable
}
