// Tests for the grid path planner. Same minimal runner style as test_simulation.cpp.

#include "Pathfinding.h"

#include <cstdio>
#include <cstdlib>
#include <deque>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

#define CHECK(condition)                                                            \
    do {                                                                            \
        if (!(condition)) {                                                         \
            std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #condition); \
            ++g_failures;                                                           \
        }                                                                           \
    } while (0)

template <typename Exception, typename Fn>
bool throws(Fn fn) {
    try {
        fn();
    } catch (const Exception&) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

// A path is valid if it starts and ends in the right cells, every cell is free,
// and each move goes to a neighbouring cell.
bool validPath(const OccupancyGrid& grid, const PlanResult& plan, Cell start, Cell goal) {
    if (!plan.found() || plan.path.front() != start || plan.path.back() != goal) {
        return false;
    }
    for (std::size_t i = 0; i < plan.path.size(); ++i) {
        if (grid.isBlocked(plan.path[i])) {
            return false;
        }
        if (i > 0) {
            const int step = std::abs(plan.path[i].x - plan.path[i - 1].x) + std::abs(plan.path[i].y - plan.path[i - 1].y);
            if (step != 1) {
                return false;
            }
        }
    }
    return true;
}

// Brute-force reference: breadth-first search gives the true shortest distance, or -1.
int bfsDistance(const OccupancyGrid& grid, Cell start, Cell goal) {
    if (grid.isBlocked(start) || grid.isBlocked(goal)) {
        return -1;
    }
    std::vector<int> dist(static_cast<std::size_t>(grid.width() * grid.height()), -1);
    auto at = [&](Cell c) -> int& { return dist[static_cast<std::size_t>(c.y * grid.width() + c.x)]; };
    std::deque<Cell> queue{start};
    at(start) = 0;
    const Cell moves[4] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    while (!queue.empty()) {
        const Cell c = queue.front();
        queue.pop_front();
        if (c == goal) {
            return at(c);
        }
        for (const Cell& m : moves) {
            const Cell n{c.x + m.x, c.y + m.y};
            if (!grid.isBlocked(n) && at(n) == -1) {
                at(n) = at(c) + 1;
                queue.push_back(n);
            }
        }
    }
    return -1;
}

void testGridParsingAndValidation() {
    const OccupancyGrid grid = OccupancyGrid::fromRows({"..#", "#.."});
    CHECK(grid.width() == 3 && grid.height() == 2);
    CHECK(grid.isBlocked({2, 0}) && grid.isBlocked({0, 1}));
    CHECK(!grid.isBlocked({1, 1}));
    CHECK(grid.isBlocked({-1, 0}) && grid.isBlocked({3, 0}) && grid.isBlocked({0, 2}));  // outside counts as blocked

    CHECK(throws<std::invalid_argument>([] { OccupancyGrid::fromRows({}); }));
    CHECK(throws<std::invalid_argument>([] { OccupancyGrid::fromRows({"...", ".."}); }));
    CHECK(throws<std::invalid_argument>([] { OccupancyGrid::fromRows({".x."}); }));
    CHECK(throws<std::invalid_argument>([] {
        OccupancyGrid g(0, 5);
        (void)g;
    }));
    CHECK(throws<std::out_of_range>([] {
        OccupancyGrid g(2, 2);
        g.setBlocked({2, 0}, true);
    }));
}

void testStraightLineInOpenSpace() {
    const OccupancyGrid grid(10, 10);
    const PlanResult plan = planPath(grid, {0, 0}, {7, 4});
    CHECK(validPath(grid, plan, {0, 0}, {7, 4}));
    CHECK(plan.cost() == 11);
    // With no obstacles the Manhattan estimate is exact, so A* only expands cells on the path.
    CHECK(plan.nodesExpanded == plan.path.size());
}

void testRoutesAroundAShelf() {
    const OccupancyGrid grid = OccupancyGrid::fromRows({
        ".......",
        ".#####.",
        ".#####.",
        ".......",
    });
    const PlanResult plan = planPath(grid, {0, 1}, {6, 2});
    CHECK(validPath(grid, plan, {0, 1}, {6, 2}));
    CHECK(plan.cost() == 9);  // up and over the top, or down and under the bottom
}

void testNoRoute() {
    const OccupancyGrid walledOff = OccupancyGrid::fromRows({
        "..#..",
        "..#..",
        "..#..",
    });
    CHECK(!planPath(walledOff, {0, 0}, {4, 2}).found());
    CHECK(!planPath(walledOff, {0, 0}, {2, 1}).found());   // goal is a wall
    CHECK(!planPath(walledOff, {2, 0}, {0, 0}).found());   // start is a wall
    CHECK(!planPath(walledOff, {0, 0}, {9, 9}).found());   // goal outside the grid
}

void testStartIsGoal() {
    const OccupancyGrid grid(3, 3);
    const PlanResult plan = planPath(grid, {1, 1}, {1, 1});
    CHECK(plan.found() && plan.path.size() == 1 && plan.cost() == 0);
}

// On many random maps, A* and Dijkstra must both return a valid path exactly as short as
// the brute-force search finds, and A* should explore fewer cells overall.
void testMatchesBruteForceOnRandomMaps() {
    std::mt19937 rng(20261210u);
    std::bernoulli_distribution wall(0.3);
    std::uniform_int_distribution<int> coord(0, 24);
    std::size_t astarExpanded = 0;
    std::size_t dijkstraExpanded = 0;
    int reachable = 0;
    for (int trial = 0; trial < 300; ++trial) {
        OccupancyGrid grid(25, 25);
        for (int y = 0; y < 25; ++y) {
            for (int x = 0; x < 25; ++x) {
                grid.setBlocked({x, y}, wall(rng));
            }
        }
        const Cell start{coord(rng), coord(rng)};
        const Cell goal{coord(rng), coord(rng)};
        const int expected = bfsDistance(grid, start, goal);
        const PlanResult astar = planPath(grid, start, goal, Heuristic::Manhattan);
        const PlanResult dijkstra = planPath(grid, start, goal, Heuristic::None);
        if (expected < 0) {
            CHECK(!astar.found() && !dijkstra.found());
            continue;
        }
        ++reachable;
        CHECK(validPath(grid, astar, start, goal));
        CHECK(validPath(grid, dijkstra, start, goal));
        CHECK(static_cast<int>(astar.cost()) == expected);
        CHECK(static_cast<int>(dijkstra.cost()) == expected);
        astarExpanded += astar.nodesExpanded;
        dijkstraExpanded += dijkstra.nodesExpanded;
    }
    CHECK(reachable > 50);  // the maps must actually exercise the planner
    CHECK(astarExpanded < dijkstraExpanded);
}

}  // namespace

int main() {
    testGridParsingAndValidation();
    testStraightLineInOpenSpace();
    testRoutesAroundAShelf();
    testNoRoute();
    testStartIsGoal();
    testMatchesBruteForceOnRandomMaps();

    if (g_failures != 0) {
        std::fprintf(stderr, "%d check(s) failed\n", g_failures);
        return EXIT_FAILURE;
    }
    std::printf("All path planning tests passed\n");
    return EXIT_SUCCESS;
}
