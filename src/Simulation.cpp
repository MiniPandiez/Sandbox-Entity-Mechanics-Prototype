#include "Simulation.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <stdexcept>

namespace {

constexpr float kMinDistanceSquared = 0.0001f;
constexpr float kRestitution = 0.75f;
constexpr float kMaxSpeed = 180.0f;

bool overlaps(const Entity& a, const Entity& b) {
    const Vec2 delta = b.position - a.position;
    const float distanceSquared = dot(delta, delta);
    const float minDistance = a.radius + b.radius;
    return distanceSquared < minDistance * minDistance && distanceSquared > kMinDistanceSquared;
}

int clampInt(int value, int low, int high) {
    return std::max(low, std::min(high, value));
}

float clampFloat(float value, float low, float high) {
    return std::max(low, std::min(high, value));
}

} // namespace

Simulation::Simulation(float width, float height, std::uint32_t seed)
    : width_(width), height_(height), seed_(seed), rng_(seed) {
    const float minSize = 2.0f * kMaxRadius;
    if (!(width > minSize) || !(height > minSize)) {
        throw std::invalid_argument("World width and height must be larger than twice the maximum entity radius");
    }
}

void Simulation::seedEntities(std::size_t count) {
    rng_.seed(seed_);
    auto randomFloat = [this](float low, float high) {
        return std::uniform_real_distribution<float>(low, high)(rng_);
    };

    entities_.clear();
    entities_.reserve(count);

    for (std::size_t index = 0; index < count; ++index) {
        Entity entity{};
        entity.id = static_cast<unsigned int>(index);
        entity.radius = randomFloat(kMinRadius, kMaxRadius);
        entity.mass = entity.radius * 0.75f + 1.0f;
        entity.position.x = randomFloat(entity.radius, width_ - entity.radius);
        entity.position.y = randomFloat(entity.radius, height_ - entity.radius);
        entity.velocity.x = randomFloat(-120.0f, 120.0f);
        entity.velocity.y = randomFloat(-120.0f, 120.0f);

        if ((index % 5u) == 0u) {
            setFlag(entity, EntityFlags::Seeker, true);
        }
        if ((index % 7u) == 0u) {
            setFlag(entity, EntityFlags::Avoidant, true);
        }

        entities_.push_back(entity);
    }
}

void Simulation::setEntities(std::vector<Entity> entities) {
    entities_ = std::move(entities);
}

void Simulation::handleBoundary(Entity& entity) const {
    if (entity.position.x < entity.radius) {
        entity.position.x = entity.radius;
        entity.velocity.x = std::abs(entity.velocity.x);
    } else if (entity.position.x > width_ - entity.radius) {
        entity.position.x = width_ - entity.radius;
        entity.velocity.x = -std::abs(entity.velocity.x);
    }

    if (entity.position.y < entity.radius) {
        entity.position.y = entity.radius;
        entity.velocity.y = std::abs(entity.velocity.y);
    } else if (entity.position.y > height_ - entity.radius) {
        entity.position.y = height_ - entity.radius;
        entity.velocity.y = -std::abs(entity.velocity.y);
    }
}

void Simulation::step(float dt) {
    if (!(dt > 0.0f) || !std::isfinite(dt)) {
        throw std::invalid_argument("dt must be positive and finite");
    }

    const Vec2 center{width_ * 0.5f, height_ * 0.5f};

    for (Entity& entity : entities_) {
        if (hasFlag(entity, EntityFlags::Seeker)) {
            Vec2 direction = center - entity.position;
            const float distance = length(direction);
            if (distance > 1.0f) {
                direction = direction / distance;
                entity.velocity += direction * (20.0f * dt);
            }
        }

        if (hasFlag(entity, EntityFlags::Avoidant)) {
            for (const Entity& other : entities_) {
                if (&entity == &other) {
                    continue;
                }

                const Vec2 delta = entity.position - other.position;
                const float distance = length(delta);
                if (distance < 55.0f && distance > 0.001f) {
                    entity.velocity += (delta / distance) * (140.0f * dt);
                }
            }
        }

        entity.position += entity.velocity * dt;
        handleBoundary(entity);
        entity.velocity.x = clampFloat(entity.velocity.x, -kMaxSpeed, kMaxSpeed);
        entity.velocity.y = clampFloat(entity.velocity.y, -kMaxSpeed, kMaxSpeed);
    }

    resolveCollisions();
}

std::vector<Simulation::Pair> Simulation::findOverlappingPairs() const {
    std::vector<Pair> pairs;
    if (entities_.size() < 2) {
        return pairs;
    }

    float maxRadius = 0.0f;
    for (const Entity& entity : entities_) {
        maxRadius = std::max(maxRadius, entity.radius);
    }

    // Two overlapping entities are at most 2 * maxRadius apart, so with cells of that size
    // every overlapping pair lies in the same cell or in adjacent cells.
    const float cellSize = std::max(2.0f * maxRadius, 1.0f);
    const int columns = static_cast<int>(width_ / cellSize) + 1;
    const int rows = static_cast<int>(height_ / cellSize) + 1;

    auto cellX = [&](const Entity& e) { return clampInt(static_cast<int>(e.position.x / cellSize), 0, columns - 1); };
    auto cellY = [&](const Entity& e) { return clampInt(static_cast<int>(e.position.y / cellSize), 0, rows - 1); };

    // Counting sort of entity indices by cell.
    const std::size_t cellCount = static_cast<std::size_t>(columns) * static_cast<std::size_t>(rows);
    std::vector<std::size_t> cellStart(cellCount + 1, 0);
    std::vector<std::size_t> cellOf(entities_.size());
    for (std::size_t i = 0; i < entities_.size(); ++i) {
        cellOf[i] = static_cast<std::size_t>(cellY(entities_[i]) * columns + cellX(entities_[i]));
        ++cellStart[cellOf[i] + 1];
    }
    for (std::size_t c = 0; c < cellCount; ++c) {
        cellStart[c + 1] += cellStart[c];
    }
    std::vector<std::size_t> cursor(cellStart.begin(), cellStart.end() - 1);
    std::vector<std::size_t> items(entities_.size());
    for (std::size_t i = 0; i < entities_.size(); ++i) {
        items[cursor[cellOf[i]]++] = i;
    }

    for (std::size_t i = 0; i < entities_.size(); ++i) {
        const int cx = cellX(entities_[i]);
        const int cy = cellY(entities_[i]);
        for (int ny = std::max(cy - 1, 0); ny <= std::min(cy + 1, rows - 1); ++ny) {
            for (int nx = std::max(cx - 1, 0); nx <= std::min(cx + 1, columns - 1); ++nx) {
                const std::size_t cell = static_cast<std::size_t>(ny * columns + nx);
                for (std::size_t k = cellStart[cell]; k < cellStart[cell + 1]; ++k) {
                    const std::size_t j = items[k];
                    if (j > i && overlaps(entities_[i], entities_[j])) {
                        pairs.emplace_back(i, j);
                    }
                }
            }
        }
    }

    std::sort(pairs.begin(), pairs.end());
    return pairs;
}

void Simulation::resolveCollisions() {
    for (const Pair& pair : findOverlappingPairs()) {
        Entity& a = entities_[pair.first];
        Entity& b = entities_[pair.second];

        // Earlier resolutions in this step may have moved these entities, so check again.
        if (!overlaps(a, b)) {
            continue;
        }

        const Vec2 delta = b.position - a.position;
        const float distance = length(delta);
        const Vec2 normal = delta / distance;
        const float overlap = (a.radius + b.radius) - distance;

        a.position -= normal * (overlap * 0.5f);
        b.position += normal * (overlap * 0.5f);

        const float relativeVelocity = dot(b.velocity - a.velocity, normal);
        if (relativeVelocity < 0.0f) {
            const float impulse = -(1.0f + kRestitution) * relativeVelocity / ((1.0f / a.mass) + (1.0f / b.mass));
            const Vec2 impulseVec = normal * impulse;

            a.velocity -= impulseVec / a.mass;
            b.velocity += impulseVec / b.mass;
        }

        handleBoundary(a);
        handleBoundary(b);
    }
}

void Simulation::run(std::size_t frames, float dt, const std::string& csvPath) {
    const std::filesystem::path outputPath(csvPath);
    if (!outputPath.parent_path().empty()) {
        std::filesystem::create_directories(outputPath.parent_path());
    }

    std::ofstream file(csvPath, std::ios::out | std::ios::trunc);
    if (!file.is_open()) {
        throw std::runtime_error("Failed to open output file: " + csvPath);
    }

    file << "frame,id,x,y,vx,vy,radius,mass,flags\n";

    for (std::size_t frame = 0; frame < frames; ++frame) {
        step(dt);

        for (const Entity& entity : entities_) {
            file << frame << ','
                 << entity.id << ','
                 << entity.position.x << ','
                 << entity.position.y << ','
                 << entity.velocity.x << ','
                 << entity.velocity.y << ','
                 << entity.radius << ','
                 << entity.mass << ','
                 << static_cast<int>(entity.flags) << '\n';
        }
    }

    file.flush();
    if (!file) {
        throw std::runtime_error("Failed while writing output file: " + csvPath);
    }
}