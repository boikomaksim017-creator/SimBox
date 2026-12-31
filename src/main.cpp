#include "sandbox.hpp"
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <cstdio>
#include <string_view>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {
// Exercise the shipped executable on machines without a display or OpenGL driver.
int smokeTest() {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = {1000, 640};
    io.DeltaTime = 1.f / 60;
    unsigned char* pixels = nullptr;
    int width, height;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
    simbox::Sandbox app;
    const auto& balls = app.world().balls();
    const float x = balls.empty() ? 0.f : balls.front().position.x;
    ImGui::NewFrame();
    app.frame();
    ImGui::Render();
    const bool ok = balls.size() == 6 && balls.front().position.x != x &&
                    ImGui::GetDrawData()->TotalVtxCount > 0;
    ImGui::DestroyContext();
    return ok ? 0 : 1;
}

int run() {
    glfwSetErrorCallback([](int, const char* message) { std::fprintf(stderr, "%s\n", message); });
    if (!glfwInit()) return 1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    auto* window = glfwCreateWindow(1000, 640, "SimBox", nullptr, nullptr);
    if (!window) {
        glfwTerminate();
        return 1;
    }
    glfwSetWindowSizeLimits(window, 740, 450, GLFW_DONT_CARE, GLFW_DONT_CARE);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    auto& style = ImGui::GetStyle();
    style.FrameRounding = 5;
    style.FramePadding = {8, 8};
    style.Colors[ImGuiCol_WindowBg] = {0.045f, 0.071f, 0.11f, 1};
    style.Colors[ImGuiCol_Button] = {0.12f, 0.22f, 0.31f, 1};
    style.Colors[ImGuiCol_CheckMark] = {0.36f, 0.9f, 0.8f, 1};

    const bool platform = ImGui_ImplGlfw_InitForOpenGL(window, true);
    const bool renderer = platform && ImGui_ImplOpenGL3_Init("#version 150");
    simbox::Sandbox app;
    while (renderer && !glfwWindowShouldClose(window)) {
        glfwPollEvents();
        if (glfwGetWindowAttrib(window, GLFW_ICONIFIED)) {
            glfwWaitEventsTimeout(0.1);
            continue;
        }
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        app.frame();
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }
    if (renderer) ImGui_ImplOpenGL3_Shutdown();
    if (platform) ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return renderer ? 0 : 1;
}
} // namespace

#ifdef _WIN32
int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR args, int) {
    if (std::string_view(args) == "--smoke-test") return smokeTest();
    const int status = run();
    if (status != 0) {
        MessageBoxW(nullptr, L"Could not start SimBox. Check your graphics driver and OpenGL 3.2 support.",
                    L"SimBox", MB_OK | MB_ICONERROR);
    }
    return status;
}
#else
int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--smoke-test") return smokeTest();
    return run();
}
#endif
