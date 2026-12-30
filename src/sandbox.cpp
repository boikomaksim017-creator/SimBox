#include "sandbox.hpp"

#include <imgui.h>
#include <algorithm>
#include <cmath>

namespace simbox {
void Sandbox::reset() {
    world_ = World{};
    start_.reset();
    paused_ = false;
    elapsed_ = 0;
    world_.launch({160, 160}, {185, 64});
    world_.launch({440, 350}, {-110, -140});
    world_.launch({720, 210}, {-170, 35});
    world_.launch({360, 250}, {72, 152});
    world_.launch({820, 420}, {-58, -115});
    world_.launch({610, 100}, {145, -185});
}

void Sandbox::frame() {
    const auto& io = ImGui::GetIO();
    const auto size = io.DisplaySize;
    if (size.x < 1 || size.y < 1) return;
    ImGui::SetNextWindowPos({0, 0});
    ImGui::SetNextWindowSize(size);
    ImGui::Begin("SimBox", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus);
    const auto key = [](ImGuiKey k) { return ImGui::IsKeyPressed(k, false); };
    ImGui::SetCursorPos({22, 21});
    ImGui::TextColored({0.36f, 0.9f, 0.8f, 1}, "SIMBOX");
    ImGui::SameLine(106);
    ImGui::TextDisabled("%03d / %d", static_cast<int>(world_.balls().size()),
                        static_cast<int>(World::capacity));
    ImGui::SetCursorPos({size.x - 398, 12});
    if (ImGui::Button(paused_ ? "Play" : "Pause", {86, 32}) || key(ImGuiKey_Space))
        paused_ = !paused_;
    ImGui::SameLine();
    if (ImGui::Button("Reset", {80, 32}) || key(ImGuiKey_R)) reset();
    ImGui::SameLine();
    if (ImGui::Button("Clear", {80, 32}) || key(ImGuiKey_C)) {
        world_.clear();
        start_.reset();
    }
    ImGui::SameLine(0, 18);
    ImGui::Checkbox("Gravity", &world_.gravity);
    if (key(ImGuiKey_G)) world_.gravity = !world_.gravity;

    if (!paused_) {
        elapsed_ += std::min(io.DeltaTime, 0.1f);
        while (elapsed_ >= World::timestep) {
            world_.step();
            elapsed_ -= World::timestep;
        }
    }

    const float scale = std::max(0.01f, std::min((size.x - 40) / World::width,
                                                 (size.y - 100) / World::height));
    const ImVec2 origin{(size.x - World::width * scale) / 2,
                        (size.y - World::height * scale) / 2 + 6};
    const auto screen = [&](Vec p) {
        return ImVec2{origin.x + scale * p.x, origin.y + scale * p.y};
    };
    const ImVec2 corner = screen({World::width, World::height});
    auto* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(origin, corner, IM_COL32(19, 30, 45, 255), 8);
    draw->AddRect(origin, corner, IM_COL32(53, 78, 99, 255), 8);
    for (float x = 30; x < World::width; x += 30)
        for (float y = 30; y < World::height; y += 30)
            draw->AddCircleFilled(screen({x, y}), 1.f, IM_COL32(61, 82, 102, 190), 6);

    const float radius = World::radius * scale;
    constexpr ImU32 colors[] = {
        IM_COL32(72, 220, 199, 255), IM_COL32(255, 163, 97, 255),
        IM_COL32(142, 161, 255, 255), IM_COL32(255, 119, 147, 255),
        IM_COL32(238, 210, 105, 255), IM_COL32(101, 194, 255, 255)
    };
    int index = 0;
    for (const Ball& ball : world_.balls()) {
        const auto center = screen(ball.position);
        const auto color = colors[index++ % 6];
        draw->AddCircleFilled(center, radius, color);
        draw->AddCircleFilled({center.x - radius * .28f, center.y - radius * .3f},
                              radius * .25f, IM_COL32(255, 255, 255, 110));
    }

    const Vec mouse{(io.MousePos.x - origin.x) / scale, (io.MousePos.y - origin.y) / scale};
    const bool inside = mouse.x >= World::radius && mouse.x <= World::width - World::radius &&
                        mouse.y >= World::radius && mouse.y <= World::height - World::radius;
    if (inside && ImGui::IsMouseClicked(0)) start_ = mouse;
    if (ImGui::IsMouseClicked(1)) start_.reset();
    if (start_) {
        const auto center = screen(*start_);
        if (!ImGui::IsMousePosValid()) {
            start_.reset();
        } else if (ImGui::IsMouseReleased(0)) {
            world_.launch(*start_, (mouse - *start_) * 3);
            start_.reset();
        } else {
            draw->AddCircle(center, radius, IM_COL32_WHITE, 32, 2);
            draw->AddLine(center, io.MousePos, IM_COL32_WHITE, 2);
        }
    }
    ImGui::SetCursorPos({22, size.y - 30});
    ImGui::TextDisabled("Drag to launch   /   Space  Play or pause   /   G  Gravity   /   R  Reset   /   C  Clear");
    ImGui::End();
}
} // namespace simbox
