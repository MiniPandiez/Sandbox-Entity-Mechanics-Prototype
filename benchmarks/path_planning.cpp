// Compares A* with Dijkstra's algorithm on a warehouse-style map: rows of shelving with
// aisles between them and a cross aisle through the middle. Prints a Markdown table.

#include "Pathfinding.h"

#include <chrono>
#include <cstdio>
#include <vector>

namespace {

OccupancyGrid makeWarehouse(int width, int height) {
    OccupancyGrid grid(width, height);
    const int crossAisleTop = height / 2 - 2;
    const int crossAisleBottom = height / 2 + 1;
    for (int x = 4; x + 1 < width - 4; x += 5) {   // shelf units 2 cells wide, aisles 3 cells wide
        for (int y = 3; y < height - 3; ++y) {
            if (y >= crossAisleTop && y <= crossAisleBottom) {
                continue;
            }
            grid.setBlocked({x, y}, true);
            grid.setBlocked({x + 1, y}, true);
        }
    }
    return grid;
}

struct Measured {
    PlanResult plan;
    double microseconds;
};

Measured measure(const OccupancyGrid& grid, Cell start, Cell goal, Heuristic heuristic) {
    constexpr int kRuns = 200;
    PlanResult plan = planPath(grid, start, goal, heuristic);  // warm-up, and the result we report
    const auto begin = std::chrono::steady_clock::now();
    for (int i = 0; i < kRuns; ++i) {
        plan = planPath(grid, start, goal, heuristic);
    }
    const auto end = std::chrono::steady_clock::now();
    return {plan, std::chrono::duration<double, std::micro>(end - begin).count() / kRuns};
}

}  // namespace

int main() {
    const OccupancyGrid grid = makeWarehouse(200, 100);
    struct Trip {
        const char* name;
        Cell start;
        Cell goal;
    };
    const std::vector<Trip> trips = {
        {"Across the floor", {0, 0}, {199, 99}},
        {"Down one aisle", {7, 4}, {7, 95}},
        {"Aisle to aisle", {2, 10}, {197, 90}},
    };

    std::printf("Warehouse map: 200 x 100 cells, shelving in rows with 3-cell aisles and one cross aisle.\n\n");
    std::printf("| Trip | Path length | A* cells expanded | Dijkstra cells expanded | A* time | Dijkstra time |\n");
    std::printf("| --- | --- | --- | --- | --- | --- |\n");
    for (const Trip& trip : trips) {
        const Measured astar = measure(grid, trip.start, trip.goal, Heuristic::Manhattan);
        const Measured dijkstra = measure(grid, trip.start, trip.goal, Heuristic::None);
        if (!astar.plan.found() || astar.plan.cost() != dijkstra.plan.cost()) {
            std::fprintf(stderr, "planners disagree on %s\n", trip.name);
            return 1;
        }
        std::printf("| %s | %zu moves | %zu | %zu | %.0f us | %.0f us |\n", trip.name, astar.plan.cost(),
                    astar.plan.nodesExpanded, dijkstra.plan.nodesExpanded, astar.microseconds,
                    dijkstra.microseconds);
    }
    return 0;
}
