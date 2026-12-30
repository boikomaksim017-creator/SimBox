#include "sandbox.hpp"
#include <imgui.h>
#include <cstdlib>
#include <iostream>

void check(bool ok, const char* message) {
    if (!ok) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

int main() {
    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.DisplaySize = {1000, 640};
    io.IniFilename = nullptr;
    io.DeltaTime = 1.f / 60;
    unsigned char* pixels;
    int w, h;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &w, &h);
    simbox::Sandbox app;
    const auto& balls = app.world().balls();
    auto frame = [&] {
        ImGui::NewFrame();
        app.frame();
        ImGui::Render();
        check(ImGui::GetDrawData()->TotalVtxCount > 0, "Empty frame");
    };
    auto key = [&](ImGuiKey code) {
        io.AddKeyEvent(code, true);
        frame();
        io.AddKeyEvent(code, false);
        frame();
    };
    frame();
    check(balls.size() == 6, "Default scene");
    key(ImGuiKey_Space);
    const float x = balls[0].position.x;
    frame();
    check(balls[0].position.x == x, "Pause");
    key(ImGuiKey_C);
    check(balls.empty(), "Clear");
    io.AddMousePosEvent(210, 230);
    io.AddMouseButtonEvent(0, true);
    frame();
    io.AddMousePosEvent(300, 230);
    frame();
    io.AddMouseButtonEvent(0, false);
    frame();
    check(balls.size() == 1 && balls[0].velocity.x > 0, "Drag to launch");
    key(ImGuiKey_G);
    check(app.world().gravity, "Toggle gravity");
    key(ImGuiKey_Space);
    check(balls[0].velocity.y > 0, "Resume");
    key(ImGuiKey_R);
    check(balls.size() == 6 && !app.world().gravity, "Reset scene");
    ImGui::DestroyContext();
}
