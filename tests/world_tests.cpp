#include "world.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace simbox;

void check(bool ok, const char* message) {
    if (!ok) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

int main() {
    World world;
    check(!world.launch({2, 20}, {}), "Launch outside wall");
    check(world.launch({17, 100}, {-240, 0}), "First launch");
    check(!world.launch({20, 100}, {}), "Overlapping launch");
    world.step();
    check(world.balls()[0].velocity.x == 240, "Wall reflection");

    world.clear();
    world.launch({100, 100}, {240, 30});
    world.launch({134, 100}, {-240, 30});
    world.step();
    const auto& balls = world.balls();
    check(balls[0].velocity.x == -240 && balls[1].velocity.x == 240, "Head-on collision");
    check(balls[0].velocity.y == 30 && balls[1].velocity.y == 30, "Tangential velocity");
    world.gravity = true;
    world.step();
    check(balls[0].velocity.y > 30, "Gravity");

    world.clear();
    for (std::size_t i = 0; i < World::capacity; ++i) {
        const float x = 25.f + (i % 20) * 45;
        const float y = 25.f + (i / 20) * 45;
        check(world.launch({x, y}, {x - 400, y}), "Fill scene");
    }
    check(!world.launch({500, 450}, {}), "Capacity limit");
    for (int frame = 0; frame < 600; ++frame) {
        world.step();
        for (auto ball : balls) {
            const auto p = ball.position;
            check(p.x >= World::radius && p.x <= World::width - World::radius &&
                  p.y >= World::radius && p.y <= World::height - World::radius,
                  "Ball escaped arena");
        }
    }
}
