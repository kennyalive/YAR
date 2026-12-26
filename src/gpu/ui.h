#pragma once

#include "lib/minilib.h"
#include "lib/vector.h"

struct GLFWwindow;
struct Vk_Image;
struct Vk_Timer;
struct Console_Line;
struct Console_Query;
struct ImVec2;
enum ImGuiKey : int;
using ImGuiKeyChord = int;

// Operations requested by the user in the current frame
struct UI_Requests
{
    bool open_project = false;
    bool unload_project = false;
    bool restart_accumulation = false;
    bool render_reference = false;
    bool toggle_full_screen = false;
    bool write_camera_file = false;
    bool quit = false;
};

// The dock is the line of items that shows the state of the renderer.
// A click on a dock item opens its card, a panel with related parameters and actions
enum class UI_Card
{
    none, // parameters and actions that only the console shows
    project,
    technique,
    sampling,
    reference,
    performance, // opened by the FPS counter
    count
};

struct UI_Card_State
{
    bool open = false;
    double open_time = -1.0; // when the user opened the card, -1 if it was open from the start

    // A pinned card stays open at a click on the image and at Esc.
    // It keeps its distances to the nearest edges of the window
    bool pinned = false;
    bool from_right = false;
    bool from_bottom = false;
    Vector2 edge_distance; // in pixels at 100% scale

    // A card that is not pinned opens centered under this point of its dock item
    Vector2 anchor;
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
    // The console can set any other value between the minimum and the maximum
    Span<const int> snap_values; // in rising order
    int min_value;
    int max_value;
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

struct UI_Init_Params
{
    // Application variables that the user can change in the interface
    bool* vsync = nullptr;
    int* active_renderer = nullptr;

    // Blurred copy of the rendered image
    const Vk_Image* background = nullptr;
};

struct UI
{
    void initialize(GLFWwindow* window, const UI_Init_Params& init_params);
    void shutdown();
    static void set_dpi_scale(float scale);
    bool param_changed(const void* value) const;
    void run_imgui();

    bool show_ui = true;
    int ref_spp = 4;
    int ref_thread_count = 0;

    // Externally provided state displayed or used by the UI
    bool scene_loaded = false;
    String project_name;
    bool reference_renderer_running = false;
    const Vk_Timer* frame_time_scope = nullptr;
    uint32_t accumulated_spp = 0;

    UI_Requests requests;

    // Panels show the blurred image behind them.
    // The blur is in pixels, 0 when no panel is visible
    uint64_t background_texture = 0;
    float background_blur = 0.f;

    Array<UI_Param> params;
    Array<UI_Action> actions;
    bool can_render_reference = false;

    UI_Card_State cards[int(UI_Card::count)];

    UI_Card dragged_card = UI_Card::none;
    Vector2 drag_offset; // from the corner of the dragged card to the pointer

    int drag_start_value = 0;

    bool console_open = false;
    double console_open_time = 0.0;
    char console_text[128] = {};
    char console_new_text[128] = {}; // replaces the text while it is edited
    int console_selected_line = 0;

    bool toggle_performance_requested = false;
    bool toggle_ui_requested = false;

    // Points of the frame time graph, the oldest is the first.
    // Short frames share a point to keep the cost of the graph stable
    struct Frame_Time_Point
    {
        double time; // end of the last frame
        int frame_count;
        float min_ms;
        float max_ms;
        float sum_ms;
    };
    Array<Frame_Time_Point> frame_time_points;
    int graph_range_ms = 40; // slower frames are cut off at the top of the graph

    // Refreshed a few times per second to keep the digits readable
    double stats_refresh_time = -1.0;
    float displayed_frame_time = 0.f; // average of the last half second
    struct Frame_Time_Stats
    {
        float min_ms;
        float avg_ms;
        float max_ms;
    };
    Frame_Time_Stats frame_time_stats = {}; // covers the whole graph
    struct Timer_Line
    {
        const char* name;
        float duration_ms;
        int depth; // 0 for the frame timer
        int color_index; // -1 for a timer without a segment in the strip
    };
    Array<Timer_Line> timer_lines;

private:
    void load_settings();
    void save_settings();
    void close_unpinned_card();
    void toggle_card(UI_Card card);
    void toggle_console();
    void handle_shortcuts();
    void record_frame_time();
    void refresh_stats();
    void draw_fps();
    void begin_panel_window(const char* name, ImVec2 pos, ImVec2 size);
    void draw_card(UI_Card card);
    void draw_dock();
    Array<Console_Line> get_console_lines();
    void run_console_line(const Console_Line& line, const Console_Query& query);
    void draw_console();
};
