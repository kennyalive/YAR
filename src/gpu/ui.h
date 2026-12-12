#pragma once

#include "lib/minilib.h"
#include "lib/vector.h"
#include "lib/raytracer_config.h"

struct Vk_Timer;

struct UI_Actions
{
    bool reference_render_requested = false;
    bool load_project = false;
    bool unload_project = false;
};

enum class UI_Param_Group
{
    renderer,
    reference
};

enum class UI_Param_Type
{
    toggle,
    choice,
    number
};

// A value that the user can change in the interface
struct UI_Param
{
    const char* label;
    UI_Param_Group group;
    UI_Param_Type type;
    void* value; // bool for a toggle, int for a choice and a number

    // number
    int min;
    int max;
    int step;

    // choice
    const char** options;
    int option_count;

    // Set for the frame in which the value was edited
    bool changed;
};

struct UI
{
    static void apply_style();
    static void set_dpi_scale(float scale);
    void create_params();
    bool param_changed(const void* value) const;
    void draw_fps();
    void draw_params(UI_Param_Group group);
    UI_Actions run_imgui();

    bool show_ui = true;
    bool vsync = true;

    int rendering_algorithm = 1;

    // Externally provide state displayed or used by the UI.
    bool scene_loaded = false;
    char project_file[1024] = {};
    bool reference_renderer_running = false;
    const Vk_Timer* frame_time_scope = nullptr;
    Vector3 camera_position;

    struct Reference_Renderer_Params {
        int thread_count = 0;
        int spp = 4;
    };
    Reference_Renderer_Params ref_params;

    Array<UI_Param> params;

    float displayed_fps = 0.f;
    double fps_refresh_time = -1.0;
};
