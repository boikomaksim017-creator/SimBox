#pragma once

#include <cstddef>
#include <vector>

namespace simbox {
struct Vec {
    float x, y;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y}; }
    Vec operator*(float s) const { return {x * s, y * s}; }
    float dot(Vec b) const { return x * b.x + y * b.y; }
};

struct Ball {
    Vec position, velocity;
};

class World {
public:
    static constexpr float width = 960, height = 540, radius = 16;
    static constexpr float timestep = 1.f / 120;
    static constexpr std::size_t capacity = 128;

    bool gravity = false;
    bool launch(Vec position, Vec velocity);
    void step();
    void clear() { balls_.clear(); }
    const std::vector<Ball>& balls() const { return balls_; }

private:
    std::vector<Ball> balls_;
};
} // namespace simbox
