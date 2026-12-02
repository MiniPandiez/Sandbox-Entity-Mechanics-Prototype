# Sandbox Entity Mechanics Prototype

A C++ simulation of 500 autonomous entities with randomized motion, spatial collision detection, and impulse-based collision response. A Python script plots the final state.

## Features

- 500 entities with randomized motion (`kEntityCount` in `src/main.cpp`)
- Collision detection and impulse-based resolution (restitution 0.75)
- Behavior flags (Alive, Bounce, Seeker, Avoidant) stored as a bitmask in one byte per entity
- Per-frame CSV export of entity state
- Python plotting script for the output
- CMake project for Visual Studio and command-line builds

## Build and run

### Windows with Visual Studio

1. Open the folder in Visual Studio 2022.
2. Use the CMake Tools integration or configure with CMake presets.
3. Build the target `sandbox_entity_mechanics`.

### Command line

```bash
cmake -S . -B build
cmake --build build --config Release
./build/sandbox_entity_mechanics
```

## Output

The simulator writes entity state to:

```text
output/entity_state.csv
```

To plot the final state:

```bash
python3 -m pip install -r requirements.txt
python3 scripts/visualize.py --input output/entity_state.csv --output output/entity_positions.png
```

## Technical focus

- Vector math for motion and trajectory updates
- Impulse-based collision response
- Compact per-entity storage with bitmask state flags
- Separation of simulation logic from output and plotting

## License

See [LICENSE](LICENSE).