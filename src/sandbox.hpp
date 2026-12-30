#pragma once

#include "world.hpp"
#include <optional>

namespace simbox {
class Sandbox {
public:
    Sandbox() { reset(); }
    void frame();
    const World& world() const { return world_; }

private:
    void reset();
    World world_;
    std::optional<Vec> start_;
    bool paused_ = false;
    float elapsed_ = 0;
};
} // namespace simbox
