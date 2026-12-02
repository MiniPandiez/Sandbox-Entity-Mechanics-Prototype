// Compares the grid broad phase with a brute-force all-pairs check.
// Build with -DSANDBOX_BUILD_BENCHMARKS=ON and use a Release build.

#include "Simulation.h"

#include <chrono>
#include <cstddef>
#include <cstdio>
#include <vector>

namespace {

std::size_t bruteForceOverlaps(const std::vector<Entity>& entities) {
    std::size_t count = 0;
    for (std::size_t i = 0; i < entities.size(); ++i) {
        for (std::size_t j = i + 1; j < entities.size(); ++j) {
            const Vec2 delta = entities[j].position - entities[i].position;
            const float distanceSquared = dot(delta, delta);
            const float minDistance = entities[i].radius + entities[j].radius;
            if (distanceSquared < minDistance * minDistance && distanceSquared > 0.0001f) {
                ++count;
            }
        }
    }
    return count;
}

} // namespace

int main() {
    using Clock = std::chrono::steady_clock;

    std::printf("%8s %12s %12s %9s %s\n", "entities", "grid (ms)", "brute (ms)", "speedup", "pairs found (grid/brute)");
    for (const int entityCount : {500, 2000, 5000}) {
        Simulation simulation(1280.0f, 720.0f, 1);
        simulation.seedEntities(static_cast<std::size_t>(entityCount));
        const int iterations = entityCount >= 5000 ? 20 : 100;

        std::size_t gridPairs = 0;
        std::size_t brutePairs = 0;

        const auto start = Clock::now();
        for (int i = 0; i < iterations; ++i) {
            gridPairs = simulation.findOverlappingPairs().size();
        }
        const auto middle = Clock::now();
        for (int i = 0; i < iterations; ++i) {
            brutePairs = bruteForceOverlaps(simulation.entities());
        }
        const auto end = Clock::now();

        const double gridMs = std::chrono::duration<double, std::milli>(middle - start).count() / iterations;
        const double bruteMs = std::chrono::duration<double, std::milli>(end - middle).count() / iterations;
        std::printf("%8d %12.3f %12.3f %8.1fx %zu/%zu\n", entityCount, gridMs, bruteMs, bruteMs / gridMs, gridPairs, brutePairs);
    }
    return 0;
}