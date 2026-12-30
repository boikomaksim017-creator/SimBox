#include "world.hpp"

#include <algorithm>
#include <cmath>

namespace simbox {
namespace {
constexpr float diameter = 2 * World::radius;

void reflect(float& position, float& velocity, float limit, float restitution) {
    if (position < World::radius || position > limit - World::radius) {
        const float direction = position < World::radius ? 1.f : -1.f;
        position = std::clamp(position, World::radius, limit - World::radius);
        if (direction * velocity < 0) velocity *= -restitution;
    }
}

void resolve(Ball& a, Ball& b) {
    const Vec delta = b.position - a.position;
    const float squared = delta.dot(delta);
    if (squared >= diameter * diameter) return;
    const float distance = std::sqrt(squared);
    const Vec normal = distance > 0 ? delta * (1 / distance) : Vec{1, 0};

    const Vec separation = normal * ((diameter - distance) * 0.5f);
    a.position = a.position - separation;
    b.position = b.position + separation;

    // Equal masses exchange velocity along the line of impact.
    const float approach = (a.velocity - b.velocity).dot(normal);
    if (approach > 0) {
        a.velocity = a.velocity - normal * approach;
        b.velocity = b.velocity + normal * approach;
    }
}
} // namespace

bool World::launch(Vec p, Vec v) {
    if (balls_.size() >= capacity || !std::isfinite(p.x) || !std::isfinite(p.y) ||
        p.x < radius || p.x > width - radius || p.y < radius || p.y > height - radius)
        return false;
    for (const Ball& other : balls_) {
        const Vec d = p - other.position;
        if (d.dot(d) < diameter * diameter) return false;
    }
    const float speed = std::hypot(v.x, v.y);
    if (!std::isfinite(speed)) return false;
    if (speed > 900) v = v * (900 / speed);
    balls_.push_back({p, v});
    return true;
}

void World::step() {
    for (Ball& ball : balls_) {
        if (gravity) ball.velocity.y += 700 * timestep;
        ball.position = ball.position + ball.velocity * timestep;
    }
    // A few passes distribute corrections in clusters and along walls.
    for (int pass = 0; pass < 4; ++pass) {
        for (std::size_t i = 0; i < balls_.size(); ++i) {
            for (std::size_t j = i + 1; j < balls_.size(); ++j)
                resolve(balls_[i], balls_[j]);
        }
        for (Ball& ball : balls_) {
            reflect(ball.position.x, ball.velocity.x, width, 1);
            reflect(ball.position.y, ball.velocity.y, height, gravity ? 0.82f : 1.f);
        }
    }
}
} // namespace simbox
