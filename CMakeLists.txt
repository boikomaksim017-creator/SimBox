cmake_minimum_required(VERSION 3.20...3.31)
project(SimBox VERSION 0.1.0 LANGUAGES CXX)

include(CTest)
option(SIMBOX_BUILD_APP "Build the desktop sandbox" ON)

if(MSVC)
    # Keep the redistributable runtime inside the standalone Windows build.
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
    set(USE_MSVC_RUNTIME_LIBRARY_DLL OFF)
endif()

add_library(simbox_core src/world.cpp)
target_include_directories(simbox_core PUBLIC src)
target_compile_features(simbox_core PUBLIC cxx_std_17)

if(SIMBOX_BUILD_APP)
    enable_language(C)
    include(FetchContent)
    set(GLFW_BUILD_DOCS OFF)
    set(GLFW_BUILD_TESTS OFF)
    set(GLFW_BUILD_EXAMPLES OFF)
    set(GLFW_INSTALL OFF)
    set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "Build GLFW's Wayland backend")
    FetchContent_Declare(glfw
        URL https://github.com/glfw/glfw/archive/refs/tags/3.4.tar.gz
        URL_HASH SHA256=c038d34200234d071fae9345bc455e4a8f2f544ab60150765d7704e08f3dac01)
    FetchContent_Declare(imgui
        URL https://github.com/ocornut/imgui/archive/refs/tags/v1.91.9b.tar.gz
        URL_HASH SHA256=8e1bbc76c71d74fef2fb85db7e7ca8eba13d6a86623c54992b60162db554ffdb)
    FetchContent_MakeAvailable(glfw imgui)

    add_library(simbox_ui STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp)
    target_include_directories(simbox_ui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
    target_compile_definitions(simbox_ui PUBLIC GLFW_INCLUDE_NONE)
    target_link_libraries(simbox_ui PUBLIC glfw ${CMAKE_DL_LIBS})

    add_executable(SimBox src/main.cpp src/sandbox.cpp)
    target_link_libraries(SimBox PRIVATE simbox_core simbox_ui)
    if(WIN32)
        enable_language(RC)
        configure_file(src/windows.rc.in windows.rc @ONLY)
        target_sources(SimBox PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/windows.rc")
        set_target_properties(SimBox PROPERTIES WIN32_EXECUTABLE ON)
    endif()
    if(MINGW)
        target_link_options(SimBox PRIVATE -static "$<$<CONFIG:Release>:-s>")
    endif()
endif()

if(BUILD_TESTING)
    add_executable(world_tests tests/world_tests.cpp)
    target_link_libraries(world_tests PRIVATE simbox_core)
    add_test(NAME physics COMMAND world_tests)

    if(SIMBOX_BUILD_APP)
        add_executable(sandbox_tests tests/sandbox_tests.cpp src/sandbox.cpp)
        target_link_libraries(sandbox_tests PRIVATE simbox_core simbox_ui)
        add_test(NAME sandbox COMMAND sandbox_tests)
        add_test(NAME app_smoke COMMAND SimBox --smoke-test)
        set_tests_properties(app_smoke PROPERTIES TIMEOUT 15)
    endif()
endif()
