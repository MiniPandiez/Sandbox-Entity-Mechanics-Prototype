#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <string>
#include <utility>
#include <vector>

// Behavior flags stored as a bitmask, one byte per entity.
enum class EntityFlags : unsigned char {
    None = 0,
    Alive = 1u << 0,
    Bounce = 1u << 1,
    Seeker = 1u << 2,
    Avoidant = 1u << 3
};

constexpr unsigned char bit(EntityFlags flag) noexcept {
    return static_cast<unsigned char>(flag);
}

constexpr EntityFlags operator|(EntityFlags lhs, EntityFlags rhs) noexcept {
    return static_cast<EntityFlags>(bit(lhs) | bit(rhs));
}

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;

    constexpr Vec2 operator+(const Vec2& other) const noexcept { return {x + other.x, y + other.y}; }
    constexpr Vec2 operator-(const Vec2& other) const noexcept { return {x - other.x, y - other.y}; }
    constexpr Vec2 operator*(float scalar) const noexcept { return {x * scalar, y * scalar}; }
    constexpr Vec2 operator/(float scalar) const noexcept { return {x / scalar, y / scalar}; }

    constexpr Vec2& operator+=(const Vec2& other) noexcept {
        x += other.x;
        y += other.y;
        return *this;
    }

    constexpr Vec2& operator-=(const Vec2& other) noexcept {
        x -= other.x;
        y -= other.y;
        return *this;
    }
};

constexpr float dot(const Vec2& a, const Vec2& b) noexcept {
    return a.x * b.x + a.y * b.y;
}

inline float length(const Vec2& v) noexcept {
    return std::hypot(v.x, v.y);
}

struct Entity {
    unsigned int id = 0;
    Vec2 position{};
    Vec2 velocity{};
    float radius = 0.0f;
    float mass = 1.0f;
    unsigned char flags = static_cast<unsigned char>(bit(EntityFlags::Alive) | bit(EntityFlags::Bounce));
};

inline bool hasFlag(const Entity& entity, EntityFlags flag) noexcept {
    return (entity.flags & bit(flag)) != 0u;
}

inline void setFlag(Entity& entity, EntityFlags flag, bool value) noexcept {
    const unsigned char mask = bit(flag);
    if (value) {
        entity.flags = static_cast<unsigned char>(entity.flags | mask);
    } else {
        entity.flags = static_cast<unsigned char>(entity.flags & static_cast<unsigned char>(~mask));
    }
}

class Simulation {
public:
    using Pair = std::pair<std::size_t, std::size_t>;

    static constexpr std::uint32_t kDefaultSeed = 0xC0FFEEu;
    static constexpr float kMinRadius = 4.0f;
    static constexpr float kMaxRadius = 10.0f;

    // The world must be larger than the biggest entity. Throws std::invalid_argument otherwise.
    Simulation(float width, float height, std::uint32_t seed = kDefaultSeed);

    // Replaces all entities with `count` random ones. Calling it again gives the same entities.
    void seedEntities(std::size_t count);

    // Replaces all entities with the given ones, for tests and hand-built scenarios.
    void setEntities(std::vector<Entity> entities);

    // Advances the simulation. Throws std::invalid_argument unless dt is positive and finite.
    void step(float dt);

    // Runs `frames` steps and writes every entity's state each frame to a CSV file.
    void run(std::size_t frames, float dt, const std::string& csvPath);

    // Index pairs (i < j) of overlapping entities, sorted. Uses a uniform grid, so the cost
    // grows with the number of nearby pairs instead of with the square of the entity count.
    std::vector<Pair> findOverlappingPairs() const;

    const std::vector<Entity>& entities() const noexcept { return entities_; }
    std::size_t entityCount() const noexcept { return entities_.size(); }

private:
    void handleBoundary(Entity& entity) const;
    void resolveCollisions();

    float width_;
    float height_;
    std::uint32_t seed_;
    std::mt19937 rng_;
    std::vector<Entity> entities_;
};