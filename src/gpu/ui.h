#pragma once

#include "lib/minilib.h"
#include "lib/vector.h"
#include "lib/raytracer_config.h"

struct Vk_Timer;
enum ImGuiKey : int;
using ImGuiKeyChord = int;

// Operations requested by the user in the current frame
struct UI_Requests
{
    bool open_project = false;
    bool unload_project = false;
    bool restart_accumulation = false;
    bool render_reference = false;
};

// The dock is the line of items that shows the state of the renderer.
// A click on a dock item opens its card, a panel with related parameters and actions
enum class UI_Card
{
    none,
    project,
    technique,
    sampling,
    display,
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
    UI_Card card;
    UI_Param_Type type;

    // Points to the value, which is stored externally.
    // The value is a bool for a toggle and an int for a choice and a number
    void* value;

    // Number
    //
    // A drag moves the number through its snap values.
    // They are the whole numbers from min to max, or the list when it is set.
    // The variable can hold any other value
    int min;
    int max;
    const int* snap_values; // in rising order
    int snap_value_count;
    int default_value;

    // Choice
    const char** options;
    const ImGuiKey* option_keys;
    int option_count;

    // Set for the frame in which the value was edited
    bool changed;
};

// An operation that the user can trigger from the interface
struct UI_Action
{
    const char* label;
    UI_Card card;
    ImGuiKeyChord key; // ImGuiKey_None for an action without a key

    // Points to the field of UI_Requests that is set when the user triggers the action
    bool* requested;

    // Points to the flag that tells whether the action is enabled now.
    // Null for an action that is always enabled
    const bool* enabled;

    bool primary; // drawn as the main button of its card

    bool is_enabled() const
    {
        return enabled ? *enabled : true;
    }
};

struct UI
{
    static void apply_style();
    static void set_dpi_scale(float scale);

    void create_params();
    void create_actions();
    bool param_changed(const void* value) const;
    void handle_shortcuts();

    void draw_fps();
    void draw_params(UI_Card card);
    void draw_card();
    void draw_dock();

    void run_imgui();

    bool show_ui = true;
    bool vsync = true;

    int rendering_algorithm = 0;

    // Externally provide state displayed or used by the UI.
    bool scene_loaded = false;
    String project_name;
    bool reference_renderer_running = false;
    const Vk_Timer* frame_time_scope = nullptr;
    Vector3 camera_position;
    uint32_t sample_count = 0;

    struct Reference_Renderer_Params {
        int thread_count = 0;
        int spp = 4;
    };
    Reference_Renderer_Params ref_params;

    Array<UI_Param> params;
    Array<UI_Action> actions;
    UI_Requests requests;
    bool can_render_reference = false;

    UI_Card open_card = UI_Card::none;
    Vector2 open_card_anchor; // the card is centered under this point

    // The value that the dragged number had when the drag began
    int drag_start_value = 0;

    float displayed_fps = 0.f;
    double fps_refresh_time = -1.0;
};
