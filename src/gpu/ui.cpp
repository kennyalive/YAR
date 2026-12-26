#include "ui.h"
#include "ui_draw.h"

#include "gpu/vk.h"
#include "lib/common.h"
#include "lib/minilib_extra.h"

#include "imgui/imgui.h"
#include "imgui/imgui_impl_vulkan.h"
#include "imgui/imgui_impl_glfw.h"

static const char* renderer_names[] = {"Path tracing", "Direct lighting"};
static const ImGuiKey renderer_keys[] = {ImGuiKey_1, ImGuiKey_2};

static const int reference_sample_counts[] = {1, 4, 16, 64, 256, 1024, 4096};

// Names in the settings file, in the order of UI_Card
static const char* card_names[int(UI_Card::count)] = {"none", "project", "technique", "sampling", "reference", "performance"};

static const ImGuiWindowFlags overlay_window_flags =
    ImGuiWindowFlags_NoDecoration |
    ImGuiWindowFlags_NoBackground |
    ImGuiWindowFlags_NoScrollWithMouse |
    ImGuiWindowFlags_NoMove |
    ImGuiWindowFlags_NoSavedSettings |
    ImGuiWindowFlags_NoNav;

// The dock and the FPS counter stay behind the cards
static const ImGuiWindowFlags dock_window_flags =
    overlay_window_flags |
    ImGuiWindowFlags_NoFocusOnAppearing |
    ImGuiWindowFlags_NoBringToFrontOnFocus;

static const float scrollbar_width = 14.f;

static const float graph_seconds = 3.f;

// Place of the performance card under the FPS counter.
// The distances are from the top right corner of the window at 100% scale
static const Vector2 performance_card_place = {14.5f, 56.5f};

static UI_Param toggle_param(const char* label, UI_Card card, bool* value)
{
    return {
        .label = label,
        .card = card,
        .type = UI_Param_Type::toggle,
        .value = value
    };
}

static UI_Param choice_param(const char* label, UI_Card card, int* value, Span<const char*> options, Span<const ImGuiKey> option_keys)
{
    ASSERT(option_keys.empty() || option_keys.size() == options.size());
    return {
        .label = label,
        .card = card,
        .type = UI_Param_Type::choice,
        .value = value,
        .options = options,
        .option_keys = option_keys
    };
}

static UI_Param number_param(const char* label, UI_Card card, int* value, int min_value, int max_value, Span<const int> snap_values)
{
    ASSERT(snap_values.size() >= 2 || card == UI_Card::none);
    return {
        .label = label,
        .card = card,
        .type = UI_Param_Type::number,
        .value = value,
        .snap_values = snap_values,
        .min_value = min_value,
        .max_value = max_value,
        .default_value = *value
    };
}

void UI::initialize(GLFWwindow* window, const UI_Init_Params& init_params)
{
    ImGui::CreateContext();
    ImGui_ImplGlfw_InitForVulkan(window, true);

    ImGui_ImplVulkan_InitInfo init_info{};
    init_info.Instance = vk.instance;
    init_info.PhysicalDevice = vk.physical_device;
    init_info.Device = vk.device;
    init_info.QueueFamily = vk.queue_family_index;
    init_info.Queue = vk.queue;
    init_info.DescriptorPool = vk.imgui_descriptor_pool;
    init_info.MinImageCount = 2;
    init_info.ImageCount = (uint32_t)vk.swapchain_info.images.size();
    init_info.UseDynamicRendering = true;
    init_info.PipelineInfoMain.PipelineRenderingCreateInfo = { VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO };
    init_info.PipelineInfoMain.PipelineRenderingCreateInfo.colorAttachmentCount = 1;
    init_info.PipelineInfoMain.PipelineRenderingCreateInfo.pColorAttachmentFormats = &vk.surface_format.format;

    ImGui_ImplVulkan_Init(&init_info);
    background_texture = (ImTextureID)ImGui_ImplVulkan_AddTexture(init_params.background->view, VK_IMAGE_LAYOUT_GENERAL);

    ui_load_fonts();
    ImGui::GetStyle().FontSizeBase = 17.f; // for windows made of standard ImGui widgets

    params = {
        choice_param("Renderer", UI_Card::technique, init_params.active_renderer, renderer_names, renderer_keys),
        toggle_param("Vertical sync", UI_Card::performance, init_params.vsync),
        number_param("Samples per pixel", UI_Card::reference, &ref_spp, 1, 4096, reference_sample_counts),
        number_param("Reference threads", UI_Card::none, &ref_thread_count, 0, int(logical_processor_count()), {}),
        number_param("Frame time graph range (ms)", UI_Card::none, &graph_range_ms, 1, 1000, {})
    };
    actions = {
        {"Open...", UI_Card::project, ImGuiMod_Ctrl | ImGuiKey_O, &requests.open_project},
        {"Unload", UI_Card::project, ImGuiKey_None, &requests.unload_project, &scene_loaded},
        {"Restart accumulation", UI_Card::sampling, ImGuiKey_Backspace, &requests.restart_accumulation, &scene_loaded},
        {"Render reference image", UI_Card::reference, ImGuiKey_R, &requests.render_reference, &can_render_reference, true},
        {"Performance", UI_Card::none, ImGuiKey_P, &toggle_performance_requested},
        {"Hide UI", UI_Card::none, ImGuiKey_H, &toggle_ui_requested},
        {"Full screen", UI_Card::none, ImGuiKey_F11, &requests.toggle_full_screen},
        {"Write camera file", UI_Card::none, ImGuiKey_F1, &requests.write_camera_file, &scene_loaded},
        {"Quit", UI_Card::none, ImGuiMod_Ctrl | ImGuiKey_Q, &requests.quit}
    };
    cards[int(UI_Card::performance)] = {.pinned = true, .from_right = true, .edge_distance = performance_card_place};
    load_settings();
}

void UI::shutdown()
{
    ImGui_ImplVulkan_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
}

void UI::set_dpi_scale(float scale)
{
    ImGui::GetStyle().FontScaleDpi = scale;
}

bool UI::param_changed(const void* value) const
{
    for (const UI_Param& param : params) {
        if (param.value == value) {
            return param.changed;
        }
    }
    ASSERT(false);
    return false;
}

static void set_value(UI_Param& param, int new_value)
{
    int* value = (int*)param.value;
    if (*value != new_value) {
        *value = new_value;
        param.changed = true;
    }
}

static void toggle_value(UI_Param& param)
{
    bool* value = (bool*)param.value;
    *value = !*value;
    param.changed = true;
}

static void trigger_action(UI_Action& action)
{
    if (action.is_enabled()) {
        *action.requested = true;
    }
}

// Checks that the key was pressed with the modifiers of the chord and no other.
// Shift is ignored, it speeds up the camera
static bool is_key_chord_pressed(ImGuiKeyChord key_chord)
{
    if (key_chord == ImGuiKey_None) {
        return false;
    }
    const ImGuiKeyChord modifiers = key_chord & ImGuiMod_Mask_;
    const ImGuiKey key = ImGuiKey(key_chord & ~ImGuiMod_Mask_);

    // A text field takes the keys that type or edit text
    const bool function_key = key >= ImGuiKey_F1 && key <= ImGuiKey_F12;
    if (ImGui::GetIO().WantCaptureKeyboard && !function_key && modifiers == ImGuiMod_None) {
        return false;
    }
    return (ImGui::GetIO().KeyMods & ~ImGuiMod_Shift) == modifiers && ImGui::IsKeyPressed(key, false);
}

static String get_settings_path()
{
    return path_join(get_data_directory(), "ui_settings.txt");
}

void UI::load_settings()
{
    Scoped_File file = fs_open(get_settings_path(), "r");
    if (!file) {
        return;
    }
    // Only the cards listed in the file are pinned
    for (UI_Card_State& state : cards) {
        state.pinned = false;
    }

    char line[256];
    while (fgets(line, sizeof(line), file)) {
        char name[16], open[8], side_x[8], side_y[8];
        Vector2 distance;
        if (sscanf(line, "pinned %15s %7s %7s %f %7s %f", name, open, side_x, &distance.x, side_y, &distance.y) == 6) {
            for (int i = int(UI_Card::none) + 1; i < int(UI_Card::count); i++) {
                if (String_View(card_names[i]) == name) {
                    cards[i] = {
                        .open = String_View(open) == "open",
                        .pinned = true,
                        .from_right = String_View(side_x) == "right",
                        .from_bottom = String_View(side_y) == "bottom",
                        .edge_distance = distance
                    };
                }
            }
        }
    }
}

void UI::save_settings()
{
    Scoped_File file = fs_open(get_settings_path(), "w");
    if (!file) {
        return;
    }
    for (int i = int(UI_Card::none) + 1; i < int(UI_Card::count); i++) {
        const UI_Card_State& state = cards[i];
        if (state.pinned) {
            fprintf(file, "pinned %s %s %s %g %s %g\n", card_names[i], state.open ? "open" : "closed",
                state.from_right ? "right" : "left", state.edge_distance.x,
                state.from_bottom ? "bottom" : "top", state.edge_distance.y);
        }
    }
}

void UI::close_unpinned_card()
{
    for (UI_Card_State& state : cards) {
        if (!state.pinned) {
            state.open = false;
        }
    }
}

void UI::toggle_card(UI_Card card)
{
    UI_Card_State& state = cards[int(card)];
    if (state.open) {
        state.open = false;
    }
    else {
        // Only one card that is not pinned is open at a time
        if (!state.pinned) {
            close_unpinned_card();
        }
        state.open = true;
        state.open_time = ImGui::GetTime();
    }
    save_settings();
}

void UI::toggle_console()
{
    console_open = !console_open;
    if (console_open) {
        console_open_time = ImGui::GetTime();
        close_unpinned_card();
        console_text[0] = 0;
        console_new_text[0] = 0;
    }
}

void UI::handle_shortcuts()
{
    // Also works while the console has the keyboard
    if (ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
        close_unpinned_card();
        console_open = false;
    }
    if (is_key_chord_pressed(ImGuiKey_Space) || is_key_chord_pressed(ImGuiKey_Slash)) {
        toggle_console();
    }
    if (is_key_chord_pressed(ImGuiMod_Alt | ImGuiKey_Enter)) {
        requests.toggle_full_screen = true;
    }
    for (UI_Param& param : params) {
        if (param.type != UI_Param_Type::choice) {
            continue;
        }
        for (size_t i = 0; i < param.option_keys.size(); i++) {
            if (is_key_chord_pressed(param.option_keys[i])) {
                set_value(param, int(i));
            }
        }
    }
    for (UI_Action& action : actions) {
        if (is_key_chord_pressed(action.key)) {
            trigger_action(action);
        }
    }
}

void UI::record_frame_time()
{
    const double time = ImGui::GetTime();
    const float frame_time = 1000.f * ImGui::GetIO().DeltaTime;

    // Remove the points that left the graph
    size_t removed_count = 0;
    while (removed_count < frame_time_points.size() && frame_time_points[removed_count].time < time - graph_seconds) {
        removed_count++;
    }
    if (removed_count > 0) {
        for (size_t i = removed_count; i < frame_time_points.size(); i++) {
            frame_time_points[i - removed_count] = frame_time_points[i];
        }
        frame_time_points.resize(frame_time_points.size() - removed_count);
    }

    // Short frames share a point until it covers 10 ms
    if (frame_time_points.empty() || frame_time_points.last().sum_ms >= 10.f) {
        frame_time_points.add({.min_ms = frame_time, .max_ms = frame_time});
    }
    Frame_Time_Point& point = frame_time_points.last();
    point.time = time;
    point.frame_count++;
    point.min_ms = min(point.min_ms, frame_time);
    point.max_ms = max(point.max_ms, frame_time);
    point.sum_ms += frame_time;
}

static UI::Frame_Time_Stats get_frame_time_stats(Span<const UI::Frame_Time_Point> points, float last_seconds)
{
    const double start_time = ImGui::GetTime() - last_seconds;
    float min_ms = FLT_MAX;
    float max_ms = 0.f;
    float sum_ms = 0.f;
    int frame_count = 0;
    for (const UI::Frame_Time_Point& point : points) {
        if (point.time >= start_time) {
            min_ms = min(min_ms, point.min_ms);
            max_ms = max(max_ms, point.max_ms);
            sum_ms += point.sum_ms;
            frame_count += point.frame_count;
        }
    }
    return {min_ms, sum_ms / float(frame_count), max_ms};
}

static void add_timer_lines(Array<UI::Timer_Line>& lines, const Vk_Timer* timer, int depth, int color_index)
{
    lines.add({timer->name, timer->duration_ms, depth, color_index});
    for (const Vk_Timer* nested_timer : timer->nested_timers) {
        add_timer_lines(lines, nested_timer, depth + 1, -1);
    }
}

void UI::refresh_stats()
{
    const double time = ImGui::GetTime();
    if (time - stats_refresh_time < 0.25) {
        return;
    }
    stats_refresh_time = time;
    displayed_frame_time = get_frame_time_stats(frame_time_points, 0.5f).avg_ms;
    frame_time_stats = get_frame_time_stats(frame_time_points, graph_seconds);

    // Only the largest timers get a segment in the strip
    const size_t max_strip_timers = 7;
    const Array<Vk_Timer*>& timers = frame_time_scope->nested_timers;
    Array<Vk_Timer*> largest = timers;
    if (largest.size() > max_strip_timers) {
        sort(largest.span(), [](const Vk_Timer* a, const Vk_Timer* b) {
            return a->duration_ms > b->duration_ms;
        });
        largest.resize(max_strip_timers);
    }

    timer_lines.clear();
    timer_lines.add({frame_time_scope->name, frame_time_scope->duration_ms, 0, -1});
    for (size_t i = 0; i < timers.size(); i++) {
        // The place in the list selects the color
        const bool in_strip = contains(largest.span(), timers[i]);
        const int color_index = in_strip ? int(i % array_size(UI_Chart_Colors)) : -1;
        add_timer_lines(timer_lines, timers[i], 1, color_index);
    }
}

void UI::draw_fps()
{
    char fps_text[16];
    char ms_text[16];
    snprintf(fps_text, sizeof(fps_text), "%.0f", 1000.f / displayed_frame_time);
    snprintf(ms_text, sizeof(ms_text), "%.1f", displayed_frame_time);

    // Round font sizes, ImGui draws a size like 24.6 blurry
    const float scale = ui_scale();
    const float number_size = roundf(30.f * scale);
    const float unit_size = roundf(16.4f * scale);

    struct Part
    {
        const char* text;
        ImFont* font;
        float size;
        ImU32 color;
        float gap; // distance to the part on the left
    };
    // Listed from right to left, the text is aligned to the right
    const Part parts[] = {
        {"ms", ui_fonts.text, unit_size, UI_Color_Text_Dim, 5.f * scale},
        {ms_text, ui_fonts.numbers, number_size, UI_Color_Text, 14.f * scale},
        {"FPS", ui_fonts.text, unit_size, UI_Color_Text_Dim, 5.f * scale},
        {fps_text, ui_fonts.numbers, number_size, UI_Color_Text, 0.f}
    };

    const float display_width = ImGui::GetIO().DisplaySize.x;
    const float text_right = display_width - 23.f * scale;
    float text_width = 0.f;
    for (const Part& part : parts) {
        text_width += ui_get_text_width(part.font, part.size, part.text) + part.gap;
    }

    ImDrawList* draw_list = ImGui::GetBackgroundDrawList();

    // The counter is a button that opens the performance card
    if (show_ui) {
        const ImVec2 button_min = {roundf(text_right - text_width - 8.7f * scale), roundf(10.f * scale)};
        const ImVec2 button_max = {roundf(display_width - 14.5f * scale), roundf(48.f * scale)};
        const ImVec2 button_size = {button_max.x - button_min.x, button_max.y - button_min.y};

        ImGui::SetNextWindowPos(button_min);
        ImGui::SetNextWindowSize(button_size);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
        ImGui::Begin("FPS", nullptr, dock_window_flags);
        ImGui::PopStyleVar();

        ImGui::SetCursorScreenPos(button_min);
        if (ImGui::InvisibleButton("button", button_size)) {
            toggle_card(UI_Card::performance);
        }
        const bool card_open = cards[int(UI_Card::performance)].open;
        ui_draw_highlight(draw_list, button_min, button_max, 10.f * scale, ImGui::IsItemHovered() || card_open);
        ImGui::End();
    }

    const float baseline = 37.f * scale;
    float x = text_right;
    for (const Part& part : parts) {
        x -= ui_get_text_width(part.font, part.size, part.text);
        ui_draw_text_with_shadow(draw_list, part.font, part.size, {x, baseline}, part.color, part.text);
        x -= part.gap;
    }
}

void UI::begin_panel_window(const char* name, ImVec2 pos, ImVec2 size)
{
    const float rounding = 14.5f * ui_scale();
    const ImVec2 panel_max = {pos.x + size.x, pos.y + size.y};
    ImGui::SetNextWindowPos(pos);
    ImGui::SetNextWindowSize(size);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.f, 0.f));
    ImGui::Begin(name, nullptr, overlay_window_flags);
    ImGui::PopStyleVar(2);

    // The shadow reaches outside the window and falls on the panels behind it
    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    draw_list->PushClipRectFullScreen();
    ui_draw_panel_shadow(draw_list, pos, panel_max, rounding);
    draw_list->PopClipRect();

    // Hides the panels behind this one
    if (scene_loaded) {
        const ImVec2 display_size = ImGui::GetIO().DisplaySize;
        const ImVec2 uv_min = {pos.x / display_size.x, pos.y / display_size.y};
        const ImVec2 uv_max = {panel_max.x / display_size.x, panel_max.y / display_size.y};
        draw_list->AddImageRounded(background_texture, pos, panel_max, uv_min, uv_max, IM_COL32_WHITE, rounding);
        background_blur = 26.f * ui_scale();
    }
    else {
        draw_list->AddRectFilled(pos, panel_max, IM_COL32_BLACK, rounding);
    }
    draw_list->AddRectFilled(pos, panel_max, UI_Color_Card, rounding);
    draw_list->AddRect(pos, panel_max, UI_Color_Hairline, rounding);
}

// Begins a list inside a panel. Adds a scroll bar if needed
static void begin_scroll_list(const char* name, ImVec2 list_min, ImVec2 list_size, float content_height)
{
    const float scale = ui_scale();
    const bool scrollable = content_height > list_size.y;
    ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarSize, roundf(scrollbar_width * scale));
    ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarPadding, roundf(3.f * scale));
    ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarRounding, 4.f * scale);
    ImGui::PushStyleColor(ImGuiCol_ScrollbarBg, IM_COL32_BLACK_TRANS);
    ImGui::PushStyleColor(ImGuiCol_ScrollbarGrab, IM_COL32(255, 255, 255, 50));
    ImGui::PushStyleColor(ImGuiCol_ScrollbarGrabHovered, IM_COL32(255, 255, 255, 90));
    ImGui::PushStyleColor(ImGuiCol_ScrollbarGrabActive, IM_COL32(255, 255, 255, 120));

    ImGui::SetCursorScreenPos(list_min);
    ImGui::SetNextWindowContentSize({0.f, content_height});
    ImGui::BeginChild(name, list_size, ImGuiChildFlags_None, ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoNav |
        (scrollable ? ImGuiWindowFlags_AlwaysVerticalScrollbar : ImGuiWindowFlags_NoScrollbar));
    ImGui::PopStyleColor(4);
    ImGui::PopStyleVar(3);
}

static const char* get_card_title(UI_Card card)
{
    if (card == UI_Card::project) {
        return "PROJECT";
    }
    if (card == UI_Card::technique) {
        return "RENDERING TECHNIQUE";
    }
    if (card == UI_Card::sampling) {
        return "SAMPLING";
    }
    if (card == UI_Card::reference) {
        return "CPU REFERENCE";
    }
    if (card == UI_Card::performance) {
        return "PERFORMANCE";
    }
    ASSERT(false);
    return "";
}

static const char* get_card_note(UI_Card card)
{
    if (card == UI_Card::project) {
        return "Or drop a .gltf or .pbrt file on the window.";
    }
    return nullptr;
}

// Fractional index in snap_values, interpolated between neighbors
static float get_snap_position(Span<const int> snap_values, int value)
{
    const int last = int(snap_values.size()) - 1;
    const int above = int(find_first_greater_or_equal(snap_values, value));
    if (above == 0) {
        return 0.f;
    }
    if (above > last) {
        return float(last);
    }
    const int low = snap_values[above - 1];
    const int high = snap_values[above];
    return float(above - 1) + float(value - low) / float(high - low);
}

// Value reached by moving up or down from start_value by steps.
// A start_value between snap values takes its first step to the next snap value
static int get_dragged_value(Span<const int> snap_values, int start_value, int steps)
{
    if (steps == 0) {
        return start_value;
    }
    // The snap values next to the start value, the same one when it is a snap value
    const int above = int(find_first_greater_or_equal(snap_values, start_value));
    const int below = int(find_first_greater_or_equal(snap_values, start_value + 1)) - 1;
    const int index = (steps > 0 ? below : above) + steps;
    return snap_values[clamp(index, 0, int(snap_values.size()) - 1)];
}

static void set_card_place(UI_Card_State& state, ImVec2 card_min, ImVec2 card_max)
{
    const float scale = ui_scale();
    const ImVec2 display_size = ImGui::GetIO().DisplaySize;
    const float right = display_size.x - card_max.x;
    const float bottom = display_size.y - card_max.y;
    state.from_right = right < card_min.x;
    state.from_bottom = bottom < card_min.y;
    state.edge_distance = {(state.from_right ? right : card_min.x) / scale, (state.from_bottom ? bottom : card_min.y) / scale};
}

static void draw_frame_time_graph(ImDrawList* draw_list, ImVec2 graph_min, ImVec2 graph_max, Span<const UI::Frame_Time_Point> points, float range_ms)
{
    const float line_width = 1.4f * ui_scale();
    const float pixels_per_second = (graph_max.x - graph_min.x) / graph_seconds;
    const float pixels_per_ms = (graph_max.y - graph_min.y) / range_ms;
    const double time = ImGui::GetTime();

    ImVec2 previous;
    for (size_t i = 0; i < points.size(); i++) {
        const float x = graph_max.x - float(time - points[i].time) * pixels_per_second;
        const ImVec2 fastest = {x, graph_max.y - min(points[i].min_ms, range_ms) * pixels_per_ms};
        const ImVec2 slowest = {x, graph_max.y - min(points[i].max_ms, range_ms) * pixels_per_ms};
        if (i > 0) {
            draw_list->AddLine(previous, fastest, UI_Color_Accent, line_width);
        }
        draw_list->AddLine(fastest, slowest, UI_Color_Accent, line_width);
        previous = slowest;
    }
    draw_list->AddRectFilled({graph_min.x, graph_max.y}, {graph_max.x, graph_max.y + 1.f}, UI_Color_Hairline);
}

void UI::draw_card(UI_Card card)
{
    UI_Card_State& state = cards[int(card)];
    const float scale = ui_scale();
    const float text_size = roundf(19.3f * scale);
    const float title_size = roundf(15.f * scale);

    enum class Row_Type
    {
        option,
        toggle,
        number,
        action,
        primary_action
    };
    struct Row
    {
        Row_Type type;
        const char* label;
        ImGuiKeyChord key;
        UI_Param* param;
        int option;
        UI_Action* action;
        float top; // relative to card top
        float height;
    };
    Array<Row> rows;
    for (UI_Param& param : params) {
        if (param.card != card) {
            continue;
        }
        if (param.type == UI_Param_Type::choice) {
            for (size_t i = 0; i < param.options.size(); i++) {
                const ImGuiKey key = param.option_keys.empty() ? ImGuiKey_None : param.option_keys[i];
                rows.add({Row_Type::option, param.options[i], key, &param, int(i)});
            }
        }
        else if (param.type == UI_Param_Type::toggle) {
            rows.add({Row_Type::toggle, param.label, ImGuiKey_None, &param});
        }
        else if (param.type == UI_Param_Type::number) {
            rows.add({Row_Type::number, param.label, ImGuiKey_None, &param});
        }
    }
    for (UI_Action& action : actions) {
        if (action.card == card) {
            rows.add({action.primary ? Row_Type::primary_action : Row_Type::action, action.label, action.key, nullptr, 0, &action});
        }
    }

    const float card_padding = 8.f * scale;
    const float text_margin = 15.5f * scale;
    const float row_height = roundf(33.f * scale);
    const float row_padding = 9.5f * scale;
    const float row_rounding = 9.f * scale;
    const float marker_size = 8.f * scale;
    const float gap = 10.f * scale;
    const float button_height = roundf(37.7f * scale);
    const float button_margin = roundf(5.f * scale);
    const float button_padding = 11.6f * scale;
    const float button_rounding = 9.4f * scale;

    float card_width = 246.5f * scale;
    float card_height = roundf(30.5f * scale); // top of the first row

    // Performance card
    const int max_visible_timer_lines = 12;
    const float section_title_height = roundf(16.f * scale);
    const float graph_height = roundf(28.f * scale);
    const float strip_height = roundf(10.f * scale);
    const float timer_line_pitch = roundf(21.3f * scale);
    int timer_line_count = 0;
    float frame_time_title_top = 0.f;
    float graph_top = 0.f;
    float frame_time_numbers_top = 0.f;
    float timers_title_top = 0.f;
    float strip_top = 0.f;
    float timer_lines_top = 0.f;
    float timer_list_height = 0.f;
    float rows_rule_top = 0.f;
    if (card == UI_Card::performance) {
        timer_line_count = int(timer_lines.size()) - 1; // without the frame timer
        frame_time_title_top = roundf(11.5f * scale);
        graph_top = frame_time_title_top + section_title_height + roundf(4.f * scale);
        frame_time_numbers_top = graph_top + graph_height + roundf(6.f * scale);
        timers_title_top = frame_time_numbers_top + timer_line_pitch + roundf(12.f * scale);
        strip_top = timers_title_top + section_title_height + roundf(8.f * scale);
        timer_lines_top = strip_top + strip_height + roundf(9.f * scale);
        timer_list_height = float(min(timer_line_count, max_visible_timer_lines)) * timer_line_pitch;
        rows_rule_top = timer_lines_top + timer_list_height + roundf(5.8f * scale);
        card_height = rows_rule_top + 1.f + roundf(5.8f * scale);
        card_width = 304.5f * scale;
    }

    char number_text[16];
    for (Row& row : rows) {
        float width = 0.f;
        if (row.key != ImGuiKey_None) {
            width += gap + ui_get_key_box_width(row.key);
        }
        if (row.type == Row_Type::primary_action) {
            width += ui_get_text_width(ui_fonts.text_semibold, text_size, row.label) + 2.f * button_padding;
            card_height += button_margin;
            row.height = button_height;
        }
        else {
            width += ui_get_text_width(ui_fonts.text, text_size, row.label) + 2.f * row_padding;
            if (row.type == Row_Type::number) {
                snprintf(number_text, sizeof(number_text), "%d", *(int*)row.param->value);
                width += gap + ui_get_text_width(ui_fonts.numbers, text_size, number_text);
            }
            if (row.type == Row_Type::option || row.type == Row_Type::toggle) {
                width += marker_size + gap;
            }
            row.height = row_height;
        }
        row.top = card_height;
        card_height += row.height;
        card_width = max(card_width, width + 2.f * card_padding);
    }

    const char* note = get_card_note(card);
    const float note_size = roundf(16.4f * scale);
    const float note_margin = 8.f * scale;
    float note_top = 0.f;
    if (note) {
        note_top = card_height + 4.7f * scale;
        card_height = note_top + note_size + 4.3f * scale;
        card_width = max(card_width, ui_get_text_width(ui_fonts.text, note_size, note) + 2.f * (note_margin + card_padding));
    }

    card_width = roundf(card_width);
    card_height = roundf(card_height + card_padding);

    const float margin = 8.f * scale;
    const ImVec2 display_size = ImGui::GetIO().DisplaySize;
    const ImVec2 mouse_pos = ImGui::GetIO().MousePos;
    ImVec2 card_min;
    if (dragged_card == card) {
        card_min = {mouse_pos.x - drag_offset.x, mouse_pos.y - drag_offset.y};
    }
    else if (state.pinned) {
        card_min.x = state.from_right ? display_size.x - state.edge_distance.x * scale - card_width : state.edge_distance.x * scale;
        card_min.y = state.from_bottom ? display_size.y - state.edge_distance.y * scale - card_height : state.edge_distance.y * scale;
    }
    else if (card == UI_Card::performance) {
        card_min = {display_size.x - performance_card_place.x * scale - card_width, performance_card_place.y * scale};
    }
    else {
        card_min = {state.anchor.x - card_width / 2.f, state.anchor.y + margin};
    }
    // The card is kept inside the window
    card_min.x = clamp(card_min.x, margin, max(margin, display_size.x - card_width - margin));
    card_min.y = clamp(card_min.y, margin, max(margin, display_size.y - card_height - margin));
    card_min = {roundf(card_min.x), roundf(card_min.y)};
    const ImVec2 card_max = {card_min.x + card_width, card_min.y + card_height};
    if (dragged_card == card) {
        set_card_place(state, card_min, card_max);
    }

    begin_panel_window(get_card_title(card), card_min, {card_width, card_height});
    ImDrawList* draw_list = ImGui::GetWindowDrawList();

    // The performance card starts with the title of its first section
    if (card != UI_Card::performance) {
        const float title_baseline = card_min.y + roundf(23.5f * scale);
        ui_draw_spaced_text(draw_list, ui_fonts.text_semibold, title_size, {card_min.x + text_margin, title_baseline},
            UI_Color_Text_Faint, get_card_title(card), scale);
    }

    const float pin_button_size = roundf(22.f * scale);
    const ImVec2 pin_min = {card_max.x - card_padding - pin_button_size, card_min.y + roundf(8.5f * scale)};
    const ImVec2 pin_max = {pin_min.x + pin_button_size, pin_min.y + pin_button_size};
    ImGui::SetCursorScreenPos(pin_min);
    if (ImGui::InvisibleButton("pin", {pin_button_size, pin_button_size})) {
        if (state.pinned) {
            // Only one card that is not pinned is open at a time
            close_unpinned_card();
            state.pinned = false;
        }
        else {
            state.pinned = true;
            set_card_place(state, card_min, card_max);
        }
        save_settings();
    }
    if (ImGui::IsItemHovered()) {
        draw_list->AddRectFilled(pin_min, pin_max, IM_COL32(255, 255, 255, 26), 6.f * scale);
    }
    ui_draw_pin(draw_list, {(pin_min.x + pin_max.x) / 2.f, (pin_min.y + pin_max.y) / 2.f}, 14.5f * scale, state.pinned);

    for (size_t i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        const ImVec2 row_min = {card_min.x + card_padding, card_min.y + row.top};
        const ImVec2 row_max = {card_max.x - card_padding, row_min.y + row.height};
        const float row_width = row_max.x - row_min.x;
        const float center_y = (row_min.y + row_max.y) / 2.f;
        const float baseline = ui_get_centered_baseline(row_min.y, row_max.y, text_size);

        ImGui::BeginDisabled(row.action && !row.action->is_enabled());

        ImGui::SetCursorScreenPos(row_min);
        ImGui::PushID(int(i));
        const bool clicked = ImGui::InvisibleButton("row", {row_width, row.height});
        ImGui::PopID();
        const bool hovered = ImGui::IsItemHovered();
        const bool pressed = ImGui::IsItemActive();

        if (row.type == Row_Type::primary_action) {
            if (clicked) {
                trigger_action(*row.action);
            }
            draw_list->AddRectFilled(row_min, row_max, ImGui::GetColorU32(UI_Color_Reference, hovered ? 0.24f : 0.16f), button_rounding);

            // Inset so the scaled border stays inside the button
            const float inset = (scale - 1.f) / 2.f;
            draw_list->AddRect({row_min.x + inset, row_min.y + inset}, {row_max.x - inset, row_max.y - inset},
                ImGui::GetColorU32(UI_Color_Reference, 0.38f), button_rounding - inset, scale);

            ui_draw_text(draw_list, ui_fonts.text_semibold, text_size, {row_min.x + button_padding, baseline}, UI_Color_Reference, row.label);
            if (row.key != ImGuiKey_None) {
                ui_draw_key_box(draw_list, row_max.x - button_padding, center_y, row.key);
            }
        }
        else {
            if (hovered || (pressed && row.type == Row_Type::number)) {
                draw_list->AddRectFilled(row_min, row_max, IM_COL32(255, 255, 255, 18), row_rounding);
            }

            float x = row_min.x + row_padding;
            if (row.type == Row_Type::option) {
                if (clicked) {
                    set_value(*row.param, row.option);
                }
                ui_draw_marker(draw_list, {x + marker_size / 2.f, center_y}, marker_size, *(int*)row.param->value == row.option);
                x += marker_size + gap;
            }
            else if (row.type == Row_Type::toggle) {
                if (clicked) {
                    toggle_value(*row.param);
                }
                ui_draw_marker(draw_list, {x + marker_size / 2.f, center_y}, marker_size, *(bool*)row.param->value);
                x += marker_size + gap;
            }
            else if (row.type == Row_Type::number) {
                UI_Param& param = *row.param;

                const float drag_threshold = 3.f * scale;
                const float step_width = 34.f * scale;
                if (ImGui::IsItemActivated()) {
                    drag_start_value = *(int*)param.value;
                }
                if (pressed && ImGui::IsMouseDragging(ImGuiMouseButton_Left, drag_threshold)) {
                    const float steps = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left, drag_threshold).x / step_width;
                    set_value(param, get_dragged_value(param.snap_values, drag_start_value, int(roundf(steps))));
                }
                if (hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
                    set_value(param, param.default_value);
                    drag_start_value = param.default_value;
                }
                if (hovered || pressed) {
                    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
                }

                // The fill shows where the value is between the first and the last snap value
                const float fill = get_snap_position(param.snap_values, *(int*)param.value) / float(param.snap_values.size() - 1);
                const float fill_width = roundf(row_width * fill);
                draw_list->PushClipRect(row_min, {row_min.x + fill_width, row_max.y}, true);
                draw_list->AddRectFilled(row_min, row_max, ImGui::GetColorU32(UI_Color_Accent, 0.15f), row_rounding);
                draw_list->PopClipRect();

                snprintf(number_text, sizeof(number_text), "%d", *(int*)param.value);
                const float number_x = row_max.x - row_padding - ui_get_text_width(ui_fonts.numbers, text_size, number_text);
                ui_draw_text(draw_list, ui_fonts.numbers, text_size, {number_x, baseline}, UI_Color_Text, number_text);
            }
            else if (row.type == Row_Type::action) {
                if (clicked) {
                    trigger_action(*row.action);
                }
            }
            ui_draw_text(draw_list, ui_fonts.text, text_size, {x, baseline}, UI_Color_Text, row.label);
            if (row.key != ImGuiKey_None) {
                ui_draw_key_box(draw_list, row_max.x - row_padding, center_y, row.key);
            }
        }
        ImGui::EndDisabled();
    }
    if (note) {
        const float note_baseline = card_min.y + note_top + ui_fonts.text->GetFontBaked(note_size)->Ascent;
        ui_draw_text(draw_list, ui_fonts.text, note_size, {card_min.x + card_padding + note_margin, note_baseline}, UI_Color_Text_Faint, note);
    }
    if (card == UI_Card::performance) {
        const float total_size = roundf(16.4f * scale);
        const float line_size = roundf(17.4f * scale);
        const float line_height = roundf(17.f * scale);
        const float indent = 14.5f * scale;
        const float left = card_min.x + text_margin;
        const float right = card_max.x - text_margin;

        // Line between the timers and the rows
        const float rule_top = card_min.y + rows_rule_top;
        draw_list->AddRectFilled({left, rule_top}, {right, rule_top + 1.f}, UI_Color_Hairline);

        // Frame time
        {
            const float title_top = card_min.y + frame_time_title_top;
            const float baseline = ui_get_centered_baseline(title_top, title_top + section_title_height, total_size);
            ui_draw_spaced_text(draw_list, ui_fonts.text_semibold, title_size, {left, baseline}, UI_Color_Text_Faint, "FRAME TIME", scale);

            const ImVec2 graph_min = {left, card_min.y + graph_top};
            draw_frame_time_graph(draw_list, graph_min, {right, graph_min.y + graph_height}, frame_time_points, float(graph_range_ms));

            struct Number
            {
                const char* label;
                float value;
                const char* unit;
                float alignment;
            };
            const Number numbers[] = {
                {"min", frame_time_stats.min_ms, "", 0.f},
                {"avg", frame_time_stats.avg_ms, "", 0.5f},
                {"max", frame_time_stats.max_ms, " ms", 1.f}
            };
            const float label_gap = 6.f * scale;
            const float numbers_top = card_min.y + frame_time_numbers_top;
            const float numbers_baseline = ui_get_centered_baseline(numbers_top, numbers_top + line_height, line_size);
            for (const Number& number : numbers) {
                char text[32];
                snprintf(text, sizeof(text), number.value < 100.f ? "%.1f%s" : "%.0f%s", number.value, number.unit);
                const float label_width = ui_get_text_width(ui_fonts.text, line_size, number.label) + label_gap;
                const float width = label_width + ui_get_text_width(ui_fonts.numbers, line_size, text);
                const float x = left + number.alignment * (right - left - width);
                ui_draw_text(draw_list, ui_fonts.text, line_size, {x, numbers_baseline}, UI_Color_Text_Dim, number.label);
                ui_draw_text(draw_list, ui_fonts.numbers, line_size, {x + label_width, numbers_baseline}, UI_Color_Text, text);
            }
        }

        // GPU frame
        char duration_text[32];
        snprintf(duration_text, sizeof(duration_text), "%.2f ms", timer_lines[0].duration_ms);
        const float title_top = card_min.y + timers_title_top;
        const float baseline = ui_get_centered_baseline(title_top, title_top + section_title_height, total_size);
        ui_draw_spaced_text(draw_list, ui_fonts.text_semibold, title_size, {left, baseline}, UI_Color_Text_Faint, "GPU FRAME", scale);
        ui_draw_text(draw_list, ui_fonts.numbers, total_size, {right - ui_get_text_width(ui_fonts.numbers, total_size, duration_text), baseline},
            UI_Color_Text_Dim, duration_text);

        // Strip
        {
            const ImVec2 strip_min = {left, card_min.y + strip_top};
            const ImVec2 strip_max = {right, strip_min.y + strip_height};
            const float segment_gap = roundf(1.5f * scale);

            auto draw_segment = [&](float segment_left, float segment_right, ImU32 color) {
                draw_list->PushClipRect({segment_left, strip_min.y}, {segment_right, strip_max.y}, true);
                draw_list->AddRectFilled(strip_min, strip_max, color, strip_height / 2.f);
                draw_list->PopClipRect();
            };

            // The sum of smoothed durations can be larger than the frame
            float strip_duration = 0.f;
            for (const Timer_Line& line : timer_lines) {
                if (line.color_index != -1) {
                    strip_duration += line.duration_ms;
                }
            }
            const float total_duration = max(timer_lines[0].duration_ms, strip_duration);

            // The durations are zero until the first measurement
            const float pixels_per_ms = total_duration > 0.f ? (strip_max.x - strip_min.x) / total_duration : 0.f;

            float segment_left = strip_min.x;
            float duration = 0.f;
            for (const Timer_Line& line : timer_lines) {
                if (line.color_index != -1) {
                    duration += line.duration_ms;
                    const float next_left = roundf(strip_min.x + duration * pixels_per_ms);
                    draw_segment(segment_left, max(segment_left + 1.f, next_left - segment_gap), UI_Chart_Colors[line.color_index]);
                    segment_left = next_left;
                }
            }
            // The other timers and the time that no timer covers
            draw_segment(segment_left, strip_max.x, UI_Color_Text_Faint);
        }

        // Timer list
        const float list_top = card_min.y + timer_lines_top;
        const float content_height = float(timer_line_count) * timer_line_pitch;
        const bool scrollable = content_height > timer_list_height;
        float scroll = 0.f;
        if (scrollable) {
            begin_scroll_list("timers", {card_min.x, list_top}, {card_width, timer_list_height}, content_height);
            draw_list = ImGui::GetWindowDrawList();
            scroll = ImGui::GetScrollY();
        }
        for (int i = 0; i < timer_line_count; i++) {
            const Timer_Line& line = timer_lines[i + 1];
            const float line_top = list_top + float(i) * timer_line_pitch - scroll;
            const float line_baseline = ui_get_centered_baseline(line_top, line_top + line_height, line_size);

            const float dot_left = card_min.x + card_padding + row_padding;
            if (line.depth == 1) {
                const ImU32 color = line.color_index == -1 ? UI_Color_Text_Faint : UI_Chart_Colors[line.color_index];
                draw_list->AddCircleFilled({dot_left + marker_size / 2.f, line_top + line_height / 2.f}, marker_size / 2.f, color);
            }

            // Timers nested deeper than the first level are indented under their parent
            const float name_x = dot_left + marker_size + gap + float(line.depth - 1) * indent;
            ui_draw_text(draw_list, ui_fonts.text, line_size, {name_x, line_baseline}, UI_Color_Text_Dim, line.name);

            snprintf(duration_text, sizeof(duration_text), "%.2f ms", line.duration_ms);
            const float duration_x = right - ui_get_text_width(ui_fonts.numbers, line_size, duration_text);
            ui_draw_text(draw_list, ui_fonts.numbers, line_size, {duration_x, line_baseline}, UI_Color_Text, duration_text);
        }
        if (scrollable) {
            ui_animate_opening(state.open_time);
            ImGui::EndChild();
        }
    }

    // A pinned card is moved by any free place on it.
    // This button is the last item, so the rows and buttons take the mouse first
    ImGui::SetCursorScreenPos(card_min);
    ImGui::InvisibleButton("card", {card_width, card_height});
    if (ImGui::IsItemActivated() && state.pinned) {
        dragged_card = card;
        drag_offset = {mouse_pos.x - card_min.x, mouse_pos.y - card_min.y};
    }
    if (dragged_card == card) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
    }
    ui_animate_opening(state.open_time);
    ImGui::End();
}

// Returns the selected option of the first choice on the card
static const char* get_selected_option(const Array<UI_Param>& params, UI_Card card)
{
    for (const UI_Param& param : params) {
        if (param.card == card && param.type == UI_Param_Type::choice) {
            return param.options[*(const int*)param.value];
        }
    }
    return "";
}

void UI::draw_dock()
{
    const float scale = ui_scale();
    const float text_size = roundf(19.3f * scale);
    const float unit_size = roundf(17.f * scale);

    char spp_text[16];
    snprintf(spp_text, sizeof(spp_text), "%u", accumulated_spp);

    struct Item
    {
        UI_Card card;
        bool* requested; // used when card == none
        const char* text;
        ImFont* font;
        const char* unit;
        ImU32 color;
        bool dot;
        bool separated;
        float left;
        float width;
        float separator_x;
    };
    Item items[4];
    int item_count = 0;
    if (scene_loaded) {
        items[item_count++] = {.card = UI_Card::project, .text = project_name.data(), .font = ui_fonts.text_semibold, .color = UI_Color_Text, .dot = true};
        items[item_count++] = {.card = UI_Card::technique, .text = get_selected_option(params, UI_Card::technique), .font = ui_fonts.text_semibold, .color = UI_Color_Text};
        items[item_count++] = {.card = UI_Card::sampling, .text = spp_text, .font = ui_fonts.numbers, .unit = "spp", .color = UI_Color_Text};
        items[item_count++] = {.card = UI_Card::reference, .text = "Reference", .font = ui_fonts.text_semibold,
            .color = reference_renderer_running ? UI_Color_Reference : UI_Color_Text, .separated = true};
    }
    else {
        items[item_count++] = {.requested = &requests.open_project, .text = "Open...", .font = ui_fonts.text_semibold, .color = UI_Color_Text};
    }

    const float height = roundf(33.f * scale);
    const float padding = 12.f * scale;
    const float item_gap = roundf(2.f * scale);
    const float dot_size = 7.25f * scale;
    const float dot_gap = 6.5f * scale;
    const float unit_gap = 6.5f * scale;
    const float separator_margin = 4.35f * scale;
    const float separator_width = max(1.f, floorf(scale));
    const float separator_height = roundf(18.85f * scale);

    const ImVec2 dock_min = {roundf(13.f * scale), roundf(10.9f * scale)};

    float x = dock_min.x;
    for (int i = 0; i < item_count; i++) {
        Item& item = items[i];
        if (item.separated) {
            item.separator_x = roundf(x + separator_margin);
            x = item.separator_x + separator_width + separator_margin + item_gap;
        }
        float width = 2.f * padding + ui_get_text_width(item.font, text_size, item.text);
        if (item.dot) {
            width += dot_size + dot_gap;
        }
        if (item.unit) {
            width += unit_gap + ui_get_text_width(ui_fonts.text, unit_size, item.unit);
        }
        item.left = roundf(x);
        item.width = roundf(width);
        x = item.left + item.width + item_gap;
    }
    const float magnifier_width = roundf(34.f * scale);
    const ImVec2 magnifier_min = {x, dock_min.y};
    const ImVec2 magnifier_max = {x + magnifier_width, dock_min.y + height};
    const float dock_width = magnifier_max.x - dock_min.x;

    ImGui::SetNextWindowPos(dock_min);
    ImGui::SetNextWindowSize({dock_width, height});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
    ImGui::Begin("Dock", nullptr, dock_window_flags);
    ImGui::PopStyleVar();

    // The items are drawn behind the window, the window only takes the mouse input
    ImDrawList* draw_list = ImGui::GetBackgroundDrawList();
    const float baseline = ui_get_centered_baseline(dock_min.y, dock_min.y + height, text_size);

    const float separator_y = dock_min.y + roundf((height - separator_height) / 2.f);

    for (int i = 0; i < item_count; i++) {
        const Item& item = items[i];
        const ImVec2 item_min = {item.left, dock_min.y};
        const ImVec2 item_max = {item.left + item.width, dock_min.y + height};

        if (item.separated) {
            draw_list->AddRectFilled({item.separator_x, separator_y}, {item.separator_x + separator_width, separator_y + separator_height}, UI_Color_Hairline);
        }

        if (item.card != UI_Card::none) {
            // The anchor follows the item until the card opens under it
            UI_Card_State& state = cards[int(item.card)];
            if (!state.open || state.pinned) {
                state.anchor = {(item_min.x + item_max.x) / 2.f, item_max.y};
            }
        }

        ImGui::SetCursorScreenPos(item_min);
        ImGui::PushID(i);
        if (ImGui::InvisibleButton("item", {item.width, height})) {
            if (item.card == UI_Card::none) {
                *item.requested = true;
            }
            else {
                toggle_card(item.card);
            }
        }
        ImGui::PopID();
        const bool card_open = item.card != UI_Card::none && cards[int(item.card)].open;
        ui_draw_highlight(draw_list, item_min, item_max, height / 2.f, ImGui::IsItemHovered() || card_open);

        float text_x = item_min.x + padding;
        if (item.dot) {
            const ImVec2 dot_center = {text_x + dot_size / 2.f, (item_min.y + item_max.y) / 2.f};
            ui_draw_glow(draw_list, dot_center, dot_size / 2.f, 5.f * scale, ImGui::GetColorU32(UI_Color_Accent, 0.7f));
            draw_list->AddCircleFilled(dot_center, dot_size / 2.f, UI_Color_Accent);
            text_x += dot_size + dot_gap;
        }
        ui_draw_text_with_shadow(draw_list, item.font, text_size, {text_x, baseline}, item.color, item.text);
        if (item.unit) {
            text_x += ui_get_text_width(item.font, text_size, item.text) + unit_gap;
            ui_draw_text_with_shadow(draw_list, ui_fonts.text, unit_size, {text_x, baseline}, UI_Color_Text_Faint, item.unit);
        }
    }

    // On press, a release would reopen the console that the press closed
    ImGui::SetCursorScreenPos(magnifier_min);
    ImGui::InvisibleButton("magnifier", {magnifier_width, height});
    if (ImGui::IsItemClicked()) {
        toggle_console();
    }
    ui_draw_highlight(draw_list, magnifier_min, magnifier_max, height / 2.f, ImGui::IsItemHovered() || console_open);
    ui_draw_magnifier(draw_list, {(magnifier_min.x + magnifier_max.x) / 2.f, (magnifier_min.y + magnifier_max.y) / 2.f}, 15.2f * scale, UI_Color_Text);
    ImGui::End();
}

struct Console_Group
{
    UI_Card card;
    const char* name;
};

// The console lists the groups in this order
static const Console_Group console_groups[] = {
    {UI_Card::project, "Project"},
    {UI_Card::technique, "Technique"},
    {UI_Card::sampling, "Sampling"},
    {UI_Card::reference, "Reference"},
    {UI_Card::performance, "Performance"},
    {UI_Card::none, "Application"}
};

struct Console_Line
{
    const char* group;
    const char* label;
    ImGuiKeyChord key;
    UI_Param* param;
    int option;
    UI_Action* action;

    bool is_number() const
    {
        return param && param->type == UI_Param_Type::number;
    }
};

Array<Console_Line> UI::get_console_lines()
{
    Array<Console_Line> lines;
    for (const Console_Group& group : console_groups) {
        for (UI_Param& param : params) {
            if (param.card != group.card) {
                continue;
            }
            if (param.type == UI_Param_Type::choice) {
                for (size_t i = 0; i < param.options.size(); i++) {
                    const ImGuiKey key = param.option_keys.empty() ? ImGuiKey_None : param.option_keys[i];
                    lines.add({group.name, param.options[i], key, &param, int(i)});
                }
            }
            else {
                lines.add({group.name, param.label, ImGuiKey_None, &param});
            }
        }
        for (UI_Action& action : actions) {
            if (action.card == group.card) {
                lines.add({group.name, action.label, action.key, nullptr, 0, &action});
            }
        }
    }
    return lines;
}

// Words to search for and an optional value
struct Console_Query
{
    Array<String_View> words;
    bool has_value = false;
    bool is_int = false;
    int value = 0;

    bool is_allowed_value(const UI_Param& param) const
    {
        return is_int && value >= param.min_value && value <= param.max_value;
    }
};

static Console_Query parse_console_text(const char* text)
{
    Console_Query query;
    for (const char* c = text; *c;) {
        if (*c == ' ') {
            c++;
            continue;
        }
        const char* word = c;
        while (*c && *c != ' ') {
            c++;
        }
        query.words.add({word, size_t(c - word)});
    }
    // The last of several words can be a value
    if (query.words.size() >= 2) {
        const String_View word = query.words.last();
        if (word.data[0] == '-' || (word.data[0] >= '0' && word.data[0] <= '9')) {
            query.has_value = true;
            query.is_int = string_parse_int(word, query.value);
            query.words.resize(query.words.size() - 1);
        }
    }
    return query;
}

// Lines that need the group name to match all words come last
static Array<Console_Line> find_console_lines(const Array<Console_Line>& lines, const Console_Query& query)
{
    Array<Console_Line> found_by_label;
    Array<Console_Line> found_by_group;
    for (const Console_Line& line : lines) {
        if (query.has_value && !line.is_number()) {
            continue;
        }
        bool all_in_label = true;
        bool all_in_line = true;
        for (const String_View& word : query.words) {
            const bool in_label = string_contains_ignore_case(line.label, word);
            const bool in_group = string_contains_ignore_case(line.group, word);
            all_in_label = all_in_label && in_label;
            all_in_line = all_in_line && (in_label || in_group);
        }
        if (all_in_label) {
            found_by_label.add(line);
        }
        else if (all_in_line) {
            found_by_group.add(line);
        }
    }
    found_by_label.add_all(found_by_group);
    return found_by_label;
}

void UI::run_console_line(const Console_Line& line, const Console_Query& query)
{
    if (line.action) {
        if (!line.action->is_enabled()) {
            return;
        }
        trigger_action(*line.action);
    }
    else if (line.param->type == UI_Param_Type::choice) {
        set_value(*line.param, line.option);
    }
    else if (line.param->type == UI_Param_Type::toggle) {
        toggle_value(*line.param);
    }
    else if (!query.has_value) {
        snprintf(console_new_text, sizeof(console_new_text), "%s ", line.label);
        return;
    }
    else if (query.is_allowed_value(*line.param)) {
        set_value(*line.param, query.value);
    }
    else {
        return;
    }
    console_open = false;
}

static void draw_console_line(ImDrawList* draw_list, const Console_Line& line, const Console_Query& query, ImVec2 line_min, ImVec2 line_max)
{
    const float scale = ui_scale();
    const float text_size = roundf(19.3f * scale);
    const float group_size = roundf(16.6f * scale);
    const float padding = 10.f * scale;
    const float label_offset = 97.5f * scale;
    const float baseline = ui_get_centered_baseline(line_min.y, line_max.y, text_size);

    ui_draw_text(draw_list, ui_fonts.text, group_size, {line_min.x + padding, baseline}, UI_Color_Text_Faint, line.group);
    ui_draw_text(draw_list, ui_fonts.text, text_size, {line_min.x + label_offset, baseline}, UI_Color_Text, line.label);

    float right = line_max.x - padding;
    if (line.key != ImGuiKey_None) {
        ui_draw_key_box(draw_list, right, (line_min.y + line_max.y) / 2.f, line.key);
        right -= ui_get_key_box_width(line.key) + padding;
    }
    if (!line.param) {
        return;
    }

    const UI_Param& param = *line.param;
    char number_text[64];
    const char* value_text = number_text;
    ImFont* value_font = ui_fonts.numbers;
    ImU32 value_color = UI_Color_Text_Dim;
    if (param.type == UI_Param_Type::choice) {
        value_text = *(int*)param.value == line.option ? "on" : "";
    }
    else if (param.type == UI_Param_Type::toggle) {
        value_text = *(bool*)param.value ? "on" : "off";
    }
    else if (!query.has_value) {
        snprintf(number_text, sizeof(number_text), "%d", *(int*)param.value);
    }
    else if (query.is_allowed_value(param)) {
        snprintf(number_text, sizeof(number_text), "%d \xe2\x86\x92 %d", *(int*)param.value, query.value); // right arrow
    }
    else {
        snprintf(number_text, sizeof(number_text), "must be %d to %d", param.min_value, param.max_value);
        value_font = ui_fonts.text;
        value_color = UI_Color_Warning;
    }
    const float value_left = right - ui_get_text_width(value_font, text_size, value_text);
    ui_draw_text(draw_list, value_font, text_size, {value_left, baseline}, value_color, value_text);
}

// Replaces the text while the field is being edited
static int update_console_text(ImGuiInputTextCallbackData* data)
{
    char* new_text = (char*)data->UserData;
    if (new_text[0]) {
        data->DeleteChars(0, data->BufTextLen);
        data->InsertChars(0, new_text);
        new_text[0] = 0;
    }
    // ImGui selects the entire text on focus
    if (data->EventActivated) {
        data->SetSelection(data->BufTextLen, data->BufTextLen);
    }
    return 0;
}

void UI::draw_console()
{
    const Console_Query query = parse_console_text(console_text);
    const Array<Console_Line> lines = find_console_lines(get_console_lines(), query);
    const int line_count = int(lines.size());

    bool selection_moved = false;
    if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) {
        console_selected_line++;
        selection_moved = true;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) {
        console_selected_line--;
        selection_moved = true;
    }
    console_selected_line = clamp(console_selected_line, 0, max(line_count - 1, 0));

    // Takes Enter before the text field does
    const ImGuiInputFlags enter_flags = ImGuiInputFlags_RouteGlobal | ImGuiInputFlags_RouteOverActive;
    const bool enter_pressed = ImGui::Shortcut(ImGuiKey_Enter, enter_flags) || ImGui::Shortcut(ImGuiKey_KeypadEnter, enter_flags);
    bool only_value_missing = false;
    if (line_count > 0) {
        const Console_Line& line = lines[console_selected_line];
        only_value_missing = line.is_number() && !query.has_value && string_contains_ignore_case(console_text, line.label);
        if (enter_pressed) {
            run_console_line(line, query);
        }
        // The first Tab fills in the label, the second one the default value
        if (ImGui::IsKeyPressed(ImGuiKey_Tab, false) && !query.has_value) {
            if (only_value_missing) {
                snprintf(console_new_text, sizeof(console_new_text), "%s %d", line.label, line.param->default_value);
            }
            else {
                snprintf(console_new_text, sizeof(console_new_text), "%s ", line.label);
            }
        }
    }
    if (!console_open) {
        return;
    }

    const float scale = ui_scale();
    const float padding = 14.5f * scale;
    const float gap = 10.f * scale;
    const float field_height = roundf(47.f * scale);
    const float list_padding = roundf(6.f * scale);
    const float line_height = roundf(35.f * scale);
    const int max_visible_lines = 8;

    const ImVec2 display_size = ImGui::GetIO().DisplaySize;
    const float width = roundf(min(507.5f * scale, 0.9f * display_size.x));
    const ImVec2 console_min = {roundf((display_size.x - width) / 2.f), roundf(0.15f * display_size.y)};

    const float rule_top = console_min.y + field_height;
    const float list_top = rule_top + 1.f + list_padding;
    const float available_height = display_size.y - 8.f * scale - list_padding - list_top;

    // Without matches one line is left for the message
    const int visible_lines = clamp(line_count, 1, max_visible_lines);
    const float max_list_height = max(line_height, available_height);
    const float list_height = min(float(visible_lines) * line_height, max_list_height);
    const ImVec2 console_max = {console_min.x + width, list_top + list_height + list_padding};

    begin_panel_window("Console", console_min, {width, console_max.y - console_min.y});
    ImDrawList* draw_list = ImGui::GetWindowDrawList();

    const bool clicked_outside =
        ImGui::IsMouseClicked(ImGuiMouseButton_Left) &&
        !ImGui::IsWindowAppearing() &&
        !ImGui::IsWindowHovered(ImGuiHoveredFlags_ChildWindows | ImGuiHoveredFlags_AllowWhenBlockedByActiveItem);

    if (clicked_outside) {
        console_open = false;
    }

    // Text field
    {
        const float field_text_size = roundf(22.2f * scale);
        const float icon_size = 16.f * scale;
        const float center_y = console_min.y + field_height / 2.f;
        const float baseline = ui_get_centered_baseline(console_min.y, console_min.y + field_height, field_text_size);
        const float text_left = roundf(console_min.x + padding + icon_size + gap);
        const float text_right = console_max.x - padding - ui_get_key_box_width(ImGuiKey_Escape) - gap;

        ui_draw_magnifier(draw_list, {console_min.x + padding + icon_size / 2.f, center_y}, icon_size, UI_Color_Text_Faint);
        ui_draw_key_box(draw_list, console_max.x - padding, center_y, ImGuiKey_Escape);

        ImGui::PushFont(ui_fonts.text, 22.2f);
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0.f, 0.f));
        ImGui::PushStyleColor(ImGuiCol_FrameBg, IM_COL32_BLACK_TRANS);
        ImGui::PushStyleColor(ImGuiCol_Text, UI_Color_Text);
        ImGui::PushStyleColor(ImGuiCol_TextDisabled, UI_Color_Text_Faint);
        ImGui::PushStyleColor(ImGuiCol_TextSelectedBg, ImGui::GetColorU32(UI_Color_Accent, 0.3f));
        ImGui::PushStyleColor(ImGuiCol_InputTextCursor, UI_Color_Accent);

        ImGui::SetCursorScreenPos({text_left, roundf(baseline - ui_fonts.text->GetFontBaked(field_text_size)->Ascent)});
        ImGui::SetNextItemWidth(text_right - text_left);
        const bool edited = ImGui::InputTextWithHint("##text", "Type a command or a value, like samp 64", console_text, sizeof(console_text),
            ImGuiInputTextFlags_CallbackAlways, update_console_text, console_new_text);
        // A new search starts at the top of the list
        if (edited || ImGui::IsWindowAppearing()) {
            console_selected_line = 0;
            ImGui::SetNextWindowScroll({0.f, 0.f});
        }
        // Restores the focus after a click on a line
        if (!ImGui::IsItemActive() && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            ImGui::SetKeyboardFocusHere(-1);
        }
        ImGui::PopStyleColor(5);
        ImGui::PopStyleVar();
        ImGui::PopFont();

        if (only_value_missing && !edited) {
            char hint[32];
            snprintf(hint, sizeof(hint), "default %d", lines[console_selected_line].param->default_value);
            const float hint_left = text_left + ui_get_text_width(ui_fonts.text, field_text_size, console_text) + gap;
            ui_draw_text(draw_list, ui_fonts.text, field_text_size, {hint_left, baseline}, UI_Color_Text_Faint, hint);
        }
        draw_list->AddRectFilled({console_min.x, rule_top}, {console_max.x, rule_top + 1.f}, UI_Color_Hairline);
    }

    // List
    const float content_height = float(line_count) * line_height;
    const bool scrollable = content_height > list_height;
    begin_scroll_list("lines", {console_min.x, list_top}, {width, list_height}, content_height);

    draw_list = ImGui::GetWindowDrawList();
    if (line_count == 0) {
        const float text_size = roundf(19.3f * scale);
        const float baseline = ui_get_centered_baseline(list_top, list_top + line_height, text_size);
        ui_draw_text(draw_list, ui_fonts.text, text_size, {console_min.x + list_padding + gap, baseline}, UI_Color_Text_Faint, "No match");
    }

    const float scroll = ImGui::GetScrollY();
    const float line_right = console_max.x - (scrollable ? roundf(scrollbar_width * scale) : list_padding);
    const ImVec2 mouse_delta = ImGui::GetIO().MouseDelta;
    const bool mouse_moved = mouse_delta.x != 0.f || mouse_delta.y != 0.f;

    for (int i = 0; i < line_count; i++) {
        const Console_Line& line = lines[i];
        const ImVec2 line_min = {console_min.x + list_padding, list_top + float(i) * line_height - scroll};
        const ImVec2 line_max = {line_right, line_min.y + line_height};

        ImGui::BeginDisabled(line.action && !line.action->is_enabled());
        ImGui::SetCursorScreenPos(line_min);
        ImGui::PushID(i);
        if (ImGui::InvisibleButton("line", {line_max.x - line_min.x, line_height})) {
            run_console_line(line, query);
        }
        ImGui::PopID();

        if (mouse_moved && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            console_selected_line = i;
        }
        if (i == console_selected_line) {
            draw_list->AddRectFilled(line_min, line_max, ImGui::GetColorU32(UI_Color_Accent, 0.15f), 8.7f * scale);
        }
        draw_console_line(draw_list, line, query, line_min, line_max);
        ImGui::EndDisabled();
    }
    if (selection_moved) {
        const float selected_top = float(console_selected_line) * line_height;
        ImGui::SetScrollY(clamp(scroll, selected_top + line_height - list_height, selected_top));
    }
    ui_animate_opening(console_open_time);
    ImGui::EndChild();
    ui_animate_opening(console_open_time);
    ImGui::End();

    // Also covers the frames when the text field has no focus
    ImGui::SetNextFrameWantCaptureKeyboard(console_open);
}

void UI::run_imgui()
{
    requests = UI_Requests{};
    background_blur = 0.f;
    for (UI_Param& param : params) {
        param.changed = false;
    }
    can_render_reference = scene_loaded && !reference_renderer_running;

    ImGui_ImplVulkan_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    handle_shortcuts();

    if (toggle_performance_requested) {
        toggle_card(UI_Card::performance);
        toggle_performance_requested = false;
    }
    if (toggle_ui_requested) {
        show_ui = !show_ui;
        toggle_ui_requested = false;
    }
    if (dragged_card != UI_Card::none && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        dragged_card = UI_Card::none;
        save_settings();
    }

    // A click on the image closes the card that is not pinned
    if (ImGui::IsMouseClicked(0) && !ImGui::GetIO().WantCaptureMouse) {
        close_unpinned_card();
    }

    record_frame_time();
    refresh_stats();
    draw_fps();

    if (show_ui) {
        draw_dock();
        for (int i = int(UI_Card::none) + 1; i < int(UI_Card::count); i++) {
            if (scene_loaded || UI_Card(i) == UI_Card::performance) {
                if (cards[i].open) {
                    draw_card(UI_Card(i));
                }
            }
        }
    }
    // Drawn even when the interface is hidden
    if (console_open) {
        draw_console();
    }
    // Only pinned cards come back with the next scene
    if (requests.unload_project) {
        close_unpinned_card();
    }
}
