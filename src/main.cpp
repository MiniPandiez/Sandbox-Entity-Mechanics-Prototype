#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <string>

#include "Simulation.h"

namespace {

struct Options {
    std::size_t entities = 500;
    std::size_t frames = 300;
    std::uint32_t seed = Simulation::kDefaultSeed;
    std::string output = "output/entity_state.csv";
};

void printUsage() {
    std::cout << "Usage: sandbox_entity_mechanics [options]\n"
                 "  --entities N   number of entities (default 500)\n"
                 "  --frames N     number of frames to simulate (default 300)\n"
                 "  --seed N       random seed (default 12648430)\n"
                 "  --output PATH  CSV output path (default output/entity_state.csv)\n"
                 "  --help         show this message\n";
}

// Returns false and sets `error` if the arguments are invalid.
bool parseArgs(int argc, char** argv, Options& options, bool& helpRequested, std::string& error) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            helpRequested = true;
            return true;
        }

        if (i + 1 >= argc) {
            error = "Missing value for " + arg;
            return false;
        }
        const std::string value = argv[++i];

        try {
            if (arg == "--entities") {
                options.entities = std::stoul(value);
            } else if (arg == "--frames") {
                options.frames = std::stoul(value);
            } else if (arg == "--seed") {
                options.seed = static_cast<std::uint32_t>(std::stoul(value));
            } else if (arg == "--output") {
                options.output = value;
            } else {
                error = "Unknown option: " + arg;
                return false;
            }
        } catch (const std::exception&) {
            error = "Invalid value for " + arg + ": " + value;
            return false;
        }
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    constexpr float kWorldWidth = 1280.0f;
    constexpr float kWorldHeight = 720.0f;
    constexpr float kDeltaTime = 1.0f / 60.0f;

    Options options;
    bool helpRequested = false;
    std::string error;
    if (!parseArgs(argc, argv, options, helpRequested, error)) {
        std::cerr << error << "\n\n";
        printUsage();
        return 2;
    }
    if (helpRequested) {
        printUsage();
        return 0;
    }

    try {
        Simulation simulation(kWorldWidth, kWorldHeight, options.seed);
        simulation.seedEntities(options.entities);
        simulation.run(options.frames, kDeltaTime, options.output);
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        return 1;
    }

    std::cout << "Entities: " << options.entities << ", Frames: " << options.frames
              << ", Seed: " << options.seed << '\n'
              << "Output: " << options.output << '\n';
    return 0;
}