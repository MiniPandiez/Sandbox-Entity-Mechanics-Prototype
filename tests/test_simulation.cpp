// Minimal test runner with no external dependencies. Exit code is non-zero on any failure.

#include "Simulation.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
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

bool approxEqual(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
}

bool sameState(const std::vector<Entity>& a, const std::vector<Entity>& b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (a[i].position.x != b[i].position.x || a[i].position.y != b[i].position.y ||
            a[i].velocity.x != b[i].velocity.x || a[i].velocity.y != b[i].velocity.y ||
            a[i].flags != b[i].flags) {
            return false;
        }
    }
    return true;
}

std::vector<Simulation::Pair> bruteForcePairs(const std::vector<Entity>& entities) {
    std::vector<Simulation::Pair> pairs;
    for (std::size_t i = 0; i < entities.size(); ++i) {
        for (std::size_t j = i + 1; j < entities.size(); ++j) {
            const Vec2 delta = entities[j].position - entities[i].position;
            const float distanceSquared = dot(delta, delta);
            const float minDistance = entities[i].radius + entities[j].radius;
            if (distanceSquared < minDistance * minDistance && distanceSquared > 0.0001f) {
                pairs.emplace_back(i, j);
            }
        }
    }
    return pairs;
}

void testFlags() {
    Entity entity{};
    CHECK(hasFlag(entity, EntityFlags::Alive));
    CHECK(hasFlag(entity, EntityFlags::Bounce));
    CHECK(!hasFlag(entity, EntityFlags::Seeker));

    setFlag(entity, EntityFlags::Seeker, true);
    CHECK(hasFlag(entity, EntityFlags::Seeker));
    CHECK(hasFlag(entity, EntityFlags::Alive));

    setFlag(entity, EntityFlags::Alive, false);
    CHECK(!hasFlag(entity, EntityFlags::Alive));
    CHECK(hasFlag(entity, EntityFlags::Seeker));
    CHECK(sizeof(entity.flags) == 1);
}

void testSeedingIsDeterministic() {
    Simulation a(1280.0f, 720.0f, 42);
    Simulation b(1280.0f, 720.0f, 42);
    a.seedEntities(100);
    b.seedEntities(100);
    CHECK(sameState(a.entities(), b.entities()));

    for (int i = 0; i < 30; ++i) {
        a.step(1.0f / 60.0f);
        b.step(1.0f / 60.0f);
    }
    CHECK(sameState(a.entities(), b.entities()));

    // Seeding again restarts from the same random sequence.
    Simulation c(1280.0f, 720.0f, 42);
    c.seedEntities(100);
    const std::vector<Entity> first = c.entities();
    c.seedEntities(100);
    CHECK(sameState(first, c.entities()));
}

void testDifferentSeedsDiffer() {
    Simulation a(1280.0f, 720.0f, 1);
    Simulation b(1280.0f, 720.0f, 2);
    a.seedEntities(50);
    b.seedEntities(50);
    CHECK(!sameState(a.entities(), b.entities()));
}

void testEntitiesStayInsideWorldAndStayFinite() {
    const float width = 1280.0f;
    const float height = 720.0f;
    Simulation sim(width, height);
    sim.seedEntities(500);

    for (int frame = 0; frame < 120; ++frame) {
        sim.step(1.0f / 60.0f);
    }

    bool inside = true;
    bool finite = true;
    for (const Entity& e : sim.entities()) {
        finite = finite && std::isfinite(e.position.x) && std::isfinite(e.position.y) &&
                 std::isfinite(e.velocity.x) && std::isfinite(e.velocity.y);
        inside = inside && e.position.x >= e.radius - 1e-3f && e.position.x <= width - e.radius + 1e-3f &&
                 e.position.y >= e.radius - 1e-3f && e.position.y <= height - e.radius + 1e-3f;
    }
    CHECK(finite);
    CHECK(inside);
}

void testBroadPhaseMatchesBruteForce() {
    // A small, crowded world so there are many overlapping pairs to find.
    Simulation sim(400.0f, 300.0f, 7);
    sim.seedEntities(300);

    for (int round = 0; round < 3; ++round) {
        const std::vector<Simulation::Pair> expected = bruteForcePairs(sim.entities());
        CHECK(!expected.empty());
        CHECK(sim.findOverlappingPairs() == expected);
        for (int i = 0; i < 10; ++i) {
            sim.step(1.0f / 60.0f);
        }
    }
}

void testBroadPhaseHandlesEdgeCases() {
    Simulation sim(500.0f, 500.0f);
    CHECK(sim.findOverlappingPairs().empty());

    Entity lone{};
    lone.radius = 5.0f;
    lone.position = {100.0f, 100.0f};
    sim.setEntities({lone});
    CHECK(sim.findOverlappingPairs().empty());

    // Entities outside the world are still found when they overlap.
    Entity a = lone;
    Entity b = lone;
    a.position = {-50.0f, -50.0f};
    b.position = {-45.0f, -50.0f};
    sim.setEntities({a, b});
    CHECK(sim.findOverlappingPairs().size() == 1);
}

void testCollisionConservesMomentumAndAppliesRestitution() {
    Simulation sim(1000.0f, 1000.0f);

    Entity a{};
    a.id = 0;
    a.radius = 10.0f;
    a.mass = 10.0f;
    a.position = {100.0f, 100.0f};
    a.velocity = {50.0f, 0.0f};

    Entity b{};
    b.id = 1;
    b.radius = 10.0f;
    b.mass = 5.0f;
    b.position = {115.0f, 100.0f};
    b.velocity = {-30.0f, 0.0f};

    const float momentumBefore = a.mass * a.velocity.x + b.mass * b.velocity.x;
    sim.setEntities({a, b});
    sim.step(1e-4f);

    const Entity& ra = sim.entities()[0];
    const Entity& rb = sim.entities()[1];

    const float momentumAfter = ra.mass * ra.velocity.x + rb.mass * rb.velocity.x;
    CHECK(approxEqual(momentumAfter, momentumBefore, 0.05f));

    // Relative speed along the normal reverses and shrinks by the restitution coefficient.
    CHECK(approxEqual(rb.velocity.x - ra.velocity.x, 0.75f * 80.0f, 0.5f));

    // The overlap is resolved.
    CHECK(length(rb.position - ra.position) >= 20.0f - 1e-3f);
}

void testOverlappingEntitiesSeparateAfterOneStep() {
    Simulation sim(1000.0f, 1000.0f);
    Entity a{};
    a.radius = 10.0f;
    a.position = {200.0f, 200.0f};
    Entity b = a;
    b.position = {205.0f, 200.0f};
    sim.setEntities({a, b});

    CHECK(sim.findOverlappingPairs().size() == 1);
    sim.step(1e-4f);
    CHECK(sim.findOverlappingPairs().empty());
}

void testRunWritesCsv() {
    const std::filesystem::path path = std::filesystem::temp_directory_path() / "sandbox_entity_test" / "state.csv";
    std::error_code ignored;
    std::filesystem::remove_all(path.parent_path(), ignored);

    Simulation sim(1280.0f, 720.0f);
    sim.seedEntities(10);
    sim.run(3, 1.0f / 60.0f, path.string());

    std::vector<std::string> lines;
    {
        // The stream must be closed before the file is removed, because Windows cannot delete open files.
        std::ifstream file(path);
        std::string line;
        while (std::getline(file, line)) {
            lines.push_back(line);
        }
    }
    CHECK(!lines.empty() && lines.front() == "frame,id,x,y,vx,vy,radius,mass,flags");
    CHECK(lines.size() == 1 + 3 * 10);

    std::filesystem::remove_all(path.parent_path(), ignored);
}

void testInvalidArgumentsAreRejected() {
    bool threw = false;
    try {
        Simulation bad(0.0f, 100.0f);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    CHECK(threw);

    threw = false;
    try {
        Simulation tiny(15.0f, 15.0f);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    CHECK(threw);

    Simulation sim(1280.0f, 720.0f);
    for (float dt : {0.0f, -1.0f, std::nanf("")}) {
        threw = false;
        try {
            sim.step(dt);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        CHECK(threw);
    }
}

} // namespace

int main() {
    testFlags();
    testSeedingIsDeterministic();
    testDifferentSeedsDiffer();
    testEntitiesStayInsideWorldAndStayFinite();
    testBroadPhaseMatchesBruteForce();
    testBroadPhaseHandlesEdgeCases();
    testCollisionConservesMomentumAndAppliesRestitution();
    testOverlappingEntitiesSeparateAfterOneStep();
    testRunWritesCsv();
    testInvalidArgumentsAreRejected();

    if (g_failures != 0) {
        std::cerr << g_failures << " check(s) failed\n";
        return 1;
    }
    std::cout << "All tests passed\n";
    return 0;
}