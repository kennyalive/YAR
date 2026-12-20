#pragma once

#include "lib/minilib.h"
#include "lib/vector.h"

struct GLFWwindow;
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
    reference,
    performance // the panel under the FPS counter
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
    // The variable can hold any other value
    Span<const int> snap_values; // in rising order
    int default_value;

    // Choice
    Span<const char*> options;
    Span<const ImGuiKey> option_keys; // empty for a choice without keys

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
    void initialize(GLFWwindow* window);
    void shutdown();
    static void set_dpi_scale(float scale);
    bool param_changed(const void* value) const;
    void run_imgui();

    bool show_ui = true;
    bool vsync = true;

    int rendering_algorithm = 0;

    // Externally provided state displayed or used by the UI
    bool scene_loaded = false;
    String project_name;
    bool reference_renderer_running = false;
    const Vk_Timer* frame_time_scope = nullptr;
    uint32_t sample_count = 0;

    struct Reference_Renderer_Params {
        int thread_count = 0;
        int spp = 4;
    };
    Reference_Renderer_Params ref_params;

    UI_Requests requests;

    Array<UI_Param> params;
    Array<UI_Action> actions;
    bool can_render_reference = false;

    UI_Card open_card = UI_Card::none;
    Vector2 open_card_anchor; // the card is centered under this point

    int drag_start_value = 0;

    bool show_performance_panel = false;

    // Refreshed a few times per second to keep the digits readable
    double stats_refresh_time = -1.0;
    float displayed_fps = 0.f;
    struct Timer_Line
    {
        const char* name;
        float duration_ms;
        int depth; // 0 for the frame timer
    };
    Array<Timer_Line> timer_lines;

private:
    void handle_shortcuts();
    void refresh_stats();
    void draw_fps();
    void draw_performance_panel();
    void draw_card();
    void draw_dock();
};
