#pragma once

#include "descriptor_heap.h"
#include "descriptor_heap_layout.h"
#include "gpu_scene.h"
#include "kernels.h"
#include "vk.h"
#include "ui.h"

#include "renderers/direct_lighting_renderer.h"
#include "renderers/path_tracing_renderer.h"

#include "lib/flying_camera.h"
#include "lib/matrix.h"
#include "lib/minilib_platform.h"
#include "lib/scene.h"
#include "ref/reference_renderer.h"

struct GLFWwindow;
struct String;

class YAR
{
public:
    void initialize(GLFWwindow* glfw_window, int gpu_index);
    void shutdown();
    void recreate_swapchain();

    void load_project(const String& input_file);
    void unload_project(); // does nothing if no project is loaded

    void run_frame();

private:
    void create_resolution_dependent_resources();
    void destroy_resolution_dependent_resources();

    void write_resolution_dependent_descriptors();
    void write_common_descriptors();

    void activate_renderer();
    void draw_frame();
    void draw_imgui();

    void toggle_full_screen();
    void write_camera_file();

    void start_reference_renderer();
    void thread_run_reference_renderer();

private:
    GLFWwindow* window = nullptr;
    bool vsync = true;

    Descriptor_Heap_Layout descriptor_heap_layout;
    Descriptor_Heap descriptor_heap;
    Kernels kernels;
    Vk_Image none_texture;

    Scene scene;
    GPU_Scene gpu_scene;

    Vk_Time_Keeper time_keeper;
    Vk_Timer* timer_frame = nullptr;
    Vk_Timer* timer_ui = nullptr;

    UI ui;
    Flying_Camera flying_camera;
    double last_frame_time = 0.0;
    uint32_t frame_index = 0;

    int active_renderer = 0;
    Path_Tracing_Renderer path_tracing_renderer;
    Direct_Lighting_Renderer direct_lighting_renderer;

    // The running reference render
    Atomic_Bool reference_renderer_running{false};
    Reference_Renderer_Config reference_renderer_config;
    Scene_Overrides reference_renderer_overrides;
    Thread reference_renderer_thread;
};
