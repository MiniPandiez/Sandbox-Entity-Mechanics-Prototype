#pragma once

#include <cstddef>
#include <string>
#include <vector>

// Grid path planning for a robot that moves one cell at a time (up, down, left, right).

struct Cell {
    int x = 0;
    int y = 0;

    bool operator==(const Cell& other) const noexcept { return x == other.x && y == other.y; }
    bool operator!=(const Cell& other) const noexcept { return !(*this == other); }
};

// A map of free and blocked cells, such as warehouse floor space and shelving.
class OccupancyGrid {
public:
    // Throws std::invalid_argument unless both sizes are positive.
    OccupancyGrid(int width, int height);

    // Builds a grid from text rows: '.' is free, '#' is blocked.
    // Throws std::invalid_argument for no rows, rows of different lengths, or any other character.
    static OccupancyGrid fromRows(const std::vector<std::string>& rows);

    int width() const noexcept { return width_; }
    int height() const noexcept { return height_; }
    bool inBounds(Cell cell) const noexcept;

    // Cells outside the grid count as blocked.
    bool isBlocked(Cell cell) const noexcept;

    // Throws std::out_of_range for a cell outside the grid.
    void setBlocked(Cell cell, bool blocked);

private:
    std::size_t index(Cell cell) const noexcept;

    int width_;
    int height_;
    std::vector<unsigned char> blocked_;
};

enum class Heuristic {
    Manhattan,  // A*: exact for 4-way moves with no obstacles, never overestimates
    None        // Dijkstra's algorithm: same paths, explores more cells
};

struct PlanResult {
    std::vector<Cell> path;         // start to goal inclusive; empty when there is no route
    std::size_t nodesExpanded = 0;  // cells taken off the open list, a measure of search effort

    bool found() const noexcept { return !path.empty(); }
    // Number of moves; only meaningful when found().
    std::size_t cost() const noexcept { return path.empty() ? 0 : path.size() - 1; }
};

// Shortest 4-connected path from start to goal. Returns no path if either end is blocked,
// outside the grid, or unreachable. Every move costs 1, so the result is a shortest path.
PlanResult planPath(const OccupancyGrid& grid, Cell start, Cell goal, Heuristic heuristic = Heuristic::Manhattan);
