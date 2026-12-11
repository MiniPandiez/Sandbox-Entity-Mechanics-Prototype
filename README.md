# Sandbox Entity Mechanics Prototype

A deterministic C++17 simulation of 500 autonomous entities, plus an A* path planner for robots on a warehouse-style grid. It uses a uniform-grid broad phase for collision detection, impulse-based collision response, and bitmask behavior flags, and it exports every frame to CSV so a Python script can plot the result.

## Features

- **Grid broad phase:** `Simulation::findOverlappingPairs()` finds the same overlapping pairs as a brute-force check (a unit test compares them) and ran 6.0x to 8.5x faster in the included benchmark (see Benchmark).
- **Collision response:** impulse-based, with a restitution of 0.75. Tests check that momentum is conserved and that overlaps are resolved.
- **Deterministic runs:** each `Simulation` owns its seeded random generator, so the same seed gives the same results on the same platform and standard library.
- **Behavior flags:** `Alive`, `Bounce`, `Seeker`, and `Avoidant` are stored as a bitmask in one byte per entity. Seekers steer toward the world center, and avoidant entities push away from neighbors within 55 units.
- **Input checking:** invalid world sizes and time steps throw, and the command line reports bad arguments with a non-zero exit code.
- **Output:** per-frame CSV export, plus a Python script that plots the final frame.

## Path planning

`planPath()` in [`src/Pathfinding.cpp`](src/Pathfinding.cpp) finds a shortest route for a robot moving one cell at a time across an occupancy grid, such as a warehouse floor with shelving. It uses **A\*** with a Manhattan-distance estimate and a priority queue. Passing `Heuristic::None` runs Dijkstra's algorithm instead, for comparison.

The tests check, on 300 random maps, that both planners return valid paths exactly as short as a brute-force breadth-first search. They also cover blocked, unreachable and out-of-bounds goals, and invalid maps.

CI runs this benchmark on a 200 x 100 warehouse map, with rows of shelving, 3-cell aisles and one cross aisle (GitHub-hosted Linux runner):

| Trip | Path length | A* cells expanded | Dijkstra cells expanded | A* time | Dijkstra time |
| --- | --- | --- | --- | --- | --- |
| Across the floor | 298 moves | 299 | 12,980 | 21 us | 669 us |
| Down one aisle | 91 moves | 92 | 3,347 | 10 us | 168 us |
| Aisle to aisle | 275 moves | 276 | 12,914 | 23 us | 682 us |

Both planners find paths of the same length. A* explores about 43x fewer cells and runs about 30x faster. On this map the estimate is nearly exact, so A* expands little beyond the path itself; with more obstacles in the way the gap would shrink.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DSANDBOX_BUILD_BENCHMARKS=ON
cmake --build build --config Release
./build/path_planning_benchmark
```

## Build and run

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./build/sandbox_entity_mechanics
```

With Visual Studio 2022, open the folder and use the `vs2022` preset, or run `cmake --preset vs2022` and `cmake --build --preset vs2022`.

Options:

| Option | Default | Meaning |
| --- | --- | --- |
| `--entities N` | 500 | Number of entities |
| `--frames N` | 300 | Frames to simulate (at 60 frames per second) |
| `--seed N` | 12648430 | Random seed |
| `--output PATH` | `output/entity_state.csv` | CSV output path |

## Plotting

```bash
python3 -m pip install -r requirements.txt
python3 scripts/visualize.py --input output/entity_state.csv --output output/entity_positions.png
```

## Tests

```bash
ctest --test-dir build -C Release --output-on-failure
```

The tests use a small built-in runner with no external dependencies. They cover:

- Flag operations
- Same seed gives the same state, and different seeds differ
- Entities stay inside the world and stay finite over 120 steps
- The grid finds exactly the pairs that brute force finds, including entities outside the world
- Momentum conservation and restitution in a head-on collision
- Overlapping entities separate after one step
- CSV header and row count
- Rejection of invalid arguments

CI builds and tests on Linux, Windows, and macOS, then runs the simulation and the plotting script.

## Benchmark

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DSANDBOX_BUILD_BENCHMARKS=ON
cmake --build build --config Release
./build/sandbox_benchmark
```

One run on a Windows machine, built with Clang through Zig in Release mode, in a 1280 x 720 world:

| Entities | Grid | Brute force | Speedup | Pairs found |
| --- | --- | --- | --- | --- |
| 500 | 0.035 ms | 0.207 ms | 6.0x | 68 |
| 2,000 | 0.623 ms | 4.477 ms | 7.2x | 1,419 |
| 5,000 | 2.684 ms | 22.743 ms | 8.5x | 8,572 |

This times only the overlap search, not a full simulation step. Your numbers will vary with hardware and compiler.

## Project structure

```text
.
├── src/
│   ├── Simulation.h / .cpp   # Entities, grid broad phase, collision response, CSV export
│   └── main.cpp              # Command-line entry point
├── tests/test_simulation.cpp
├── benchmarks/broad_phase.cpp
├── scripts/visualize.py
├── CMakeLists.txt
└── CMakePresets.json
```

## Limitations

- Avoidant entities still check every other entity, so that behavior is not grid-accelerated.
- Determinism holds per platform. The C++ standard does not require `std::uniform_real_distribution` to give identical values across standard libraries, so the same seed can differ between compilers.
- Entities are 2D circles, and collisions are resolved in one pass per step with no continuous collision detection. Speeds are capped at 180 units per second, which keeps tunneling out of reach at 60 frames per second.

## License

See [LICENSE](LICENSE).