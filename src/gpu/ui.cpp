#include "ui.h"
#include "ui_draw.h"

#include "gpu/vk.h"

#include "imgui/imgui.h"
#include "imgui/imgui_impl_vulkan.h"
#include "imgui/imgui_impl_glfw.h"

static const ImVec4 accent_fill(0.10f, 0.35f, 0.32f, 1.0f);

static const char* renderer_names[] = {"Path tracing", "Direct lighting"};
static const ImGuiKey renderer_keys[] = {ImGuiKey_1, ImGuiKey_2};

static const int reference_sample_counts[] = {1, 4, 16, 64, 256, 1024, 4096};

static const ImGuiWindowFlags overlay_window_flags =
    ImGuiWindowFlags_NoDecoration |
    ImGuiWindowFlags_NoScrollWithMouse |
    ImGuiWindowFlags_NoMove |
    ImGuiWindowFlags_NoSavedSettings |
    ImGuiWindowFlags_NoFocusOnAppearing |
    ImGuiWindowFlags_NoNav;

static void apply_style()
{
    ui_load_fonts();

    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.FontSizeBase = 17.0f;
    style.WindowPadding = ImVec2(14.0f, 12.0f);
    style.FramePadding = ImVec2(10.0f, 6.0f);
    style.ItemSpacing = ImVec2(10.0f, 7.0f);
    style.ItemInnerSpacing = ImVec2(7.0f, 4.0f);
    style.WindowRounding = 8.0f;
    style.PopupRounding = 6.0f;
    style.FrameRounding = 5.0f;
    style.GrabRounding = 4.0f;
    style.FrameBorderSize = 1.0f;

    const ImVec4 panel(0.09f, 0.10f, 0.11f, 0.97f);
    const ImVec4 control(0.18f, 0.21f, 0.22f, 1.0f);
    const ImVec4 hovered(0.14f, 0.42f, 0.38f, 1.0f);
    const ImVec4 pressed(0.09f, 0.29f, 0.27f, 1.0f);
    const ImVec4 accent(0.40f, 0.86f, 0.75f, 1.0f);

    ImVec4* colors = style.Colors;
    colors[ImGuiCol_WindowBg] = panel;
    colors[ImGuiCol_PopupBg] = panel;
    colors[ImGuiCol_TitleBg] = panel;
    colors[ImGuiCol_TitleBgActive] = control;
    colors[ImGuiCol_Border] = ImVec4(0.33f, 0.38f, 0.39f, 1.0f);
    colors[ImGuiCol_Separator] = colors[ImGuiCol_Border];
    colors[ImGuiCol_FrameBg] = control;
    colors[ImGuiCol_FrameBgHovered] = hovered;
    colors[ImGuiCol_FrameBgActive] = pressed;
    colors[ImGuiCol_CheckboxSelectedBg] = accent_fill;
    colors[ImGuiCol_CheckMark] = accent;
    colors[ImGuiCol_SliderGrab] = accent;
    colors[ImGuiCol_SliderGrabActive] = accent;
    colors[ImGuiCol_Button] = control;
    colors[ImGuiCol_ButtonHovered] = hovered;
    colors[ImGuiCol_ButtonActive] = pressed;
    colors[ImGuiCol_Header] = control;
    colors[ImGuiCol_HeaderHovered] = hovered;
    colors[ImGuiCol_HeaderActive] = pressed;
    colors[ImGuiCol_ResizeGrip] = control;
    colors[ImGuiCol_ResizeGripHovered] = hovered;
    colors[ImGuiCol_ResizeGripActive] = accent;
    colors[ImGuiCol_TextSelectedBg] = accent_fill;
    colors[ImGuiCol_NavCursor] = accent;
}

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

// The value the number has when the parameter is created becomes its default
static UI_Param number_param(const char* label, UI_Card card, int* value, Span<const int> snap_values)
{
    ASSERT(snap_values.size() >= 2);
    return {
        .label = label,
        .card = card,
        .type = UI_Param_Type::number,
        .value = value,
        .snap_values = snap_values,
        .default_value = *value
    };
}

void UI::initialize(GLFWwindow* window)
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

    apply_style();

    params = {
        choice_param("Renderer", UI_Card::technique, &rendering_algorithm, renderer_names, renderer_keys),
        toggle_param("Vertical sync", UI_Card::display, &vsync),
        number_param("Samples per pixel", UI_Card::reference, &ref_params.spp, reference_sample_counts)
    };
    actions = {
        {"Open...", UI_Card::project, ImGuiMod_Ctrl | ImGuiKey_O, &requests.open_project},
        {"Unload", UI_Card::project, ImGuiKey_None, &requests.unload_project},
        {"Restart accumulation", UI_Card::sampling, ImGuiKey_Backspace, &requests.restart_accumulation},
        {"Render reference image", UI_Card::reference, ImGuiKey_R, &requests.render_reference, &can_render_reference, true}
    };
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
    return (ImGui::GetIO().KeyMods & ~ImGuiMod_Shift) == modifiers && ImGui::IsKeyPressed(key, false);
}

void UI::handle_shortcuts()
{
    if (ImGui::GetIO().WantCaptureKeyboard) {
        return;
    }
    if (is_key_chord_pressed(ImGuiKey_F10)) {
        show_ui = !show_ui;
    }
    if (is_key_chord_pressed(ImGuiKey_Escape)) {
        open_card = UI_Card::none;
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

static void show_time_scope(const Vk_Timer* timer)
{
    ImGui::Text("%s time : %.2f ms", timer->name, timer->duration_ms);
    for (const Vk_Timer* nested_timer : timer->nested_timers) {
        show_time_scope(nested_timer);
    }
}

void UI::draw_fps()
{
    // Refreshed a few times per second to keep the digits readable
    const double time = ImGui::GetTime();
    if (time - fps_refresh_time >= 0.25) {
        displayed_fps = ImGui::GetIO().Framerate;
        fps_refresh_time = time;
    }
    char fps_text[16];
    char ms_text[16];
    snprintf(fps_text, sizeof(fps_text), "%.0f", displayed_fps);
    snprintf(ms_text, sizeof(ms_text), "%.1f", 1000.f / displayed_fps);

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

    const float baseline = 37.f * scale;
    float x = ImGui::GetIO().DisplaySize.x - 23.f * scale;
    for (const Part& part : parts) {
        x -= ui_get_text_width(part.font, part.size, part.text);
        ui_draw_text_with_shadow(ImGui::GetBackgroundDrawList(), part.font, part.size, {x, baseline}, part.color, part.text);
        x -= part.gap;
    }
}

void UI::draw_params(UI_Card card)
{
    for (UI_Param& param : params) {
        if (param.card != card) {
            continue;
        }
        if (param.type == UI_Param_Type::toggle) {
            param.changed |= ImGui::Checkbox(param.label, (bool*)param.value);
        }
    }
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

void UI::draw_card()
{
    const float scale = ui_scale();
    const float text_size = roundf(19.3f * scale);
    const float title_size = roundf(15.f * scale);

    enum class Row_Type
    {
        option,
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
        if (param.card != open_card) {
            continue;
        }
        if (param.type == UI_Param_Type::choice) {
            for (size_t i = 0; i < param.options.size(); i++) {
                const ImGuiKey key = param.option_keys.empty() ? ImGuiKey_None : param.option_keys[i];
                rows.add({Row_Type::option, param.options[i], key, &param, int(i)});
            }
        }
        else if (param.type == UI_Param_Type::number) {
            rows.add({Row_Type::number, param.label, ImGuiKey_None, &param});
        }
    }
    for (UI_Action& action : actions) {
        if (action.card == open_card) {
            rows.add({action.primary ? Row_Type::primary_action : Row_Type::action, action.label, action.key, nullptr, 0, &action});
        }
    }

    const float card_padding = 8.f * scale;
    const float rows_top = roundf(30.5f * scale);
    const float row_height = roundf(33.f * scale);
    const float row_padding = 9.5f * scale;
    const float row_rounding = 9.f * scale;
    const float marker_size = 8.f * scale;
    const float gap = 10.f * scale;
    const float button_height = roundf(37.7f * scale);
    const float button_margin = roundf(5.f * scale);
    const float button_padding = 11.6f * scale;
    const float button_rounding = 9.4f * scale;

    char number_text[16];
    float card_width = 246.5f * scale;
    float card_height = rows_top;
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
            if (row.type == Row_Type::option) {
                width += marker_size + gap;
            }
            row.height = row_height;
        }
        row.top = card_height;
        card_height += row.height;
        card_width = max(card_width, width + 2.f * card_padding);
    }

    const char* note = get_card_note(open_card);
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

    // The card is centered under the anchor and kept inside the window
    const float margin = 8.f * scale;
    const ImVec2 display_size = ImGui::GetIO().DisplaySize;
    ImVec2 card_min;
    card_min.x = clamp(open_card_anchor.x - card_width / 2.f, margin, max(margin, display_size.x - card_width - margin));
    card_min.y = clamp(open_card_anchor.y + margin, margin, max(margin, display_size.y - card_height - margin));
    card_min = {roundf(card_min.x), roundf(card_min.y)};

    const float rounding = 14.5f * scale;
    ImGui::SetNextWindowPos(card_min);
    ImGui::SetNextWindowSize({card_width, card_height});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, rounding);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.f, 0.f));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, UI_Color_Card);
    ImGui::PushStyleColor(ImGuiCol_Border, UI_Color_Hairline);
    ImGui::Begin("Card", nullptr, overlay_window_flags);
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(2);

    const ImVec2 card_max = {card_min.x + card_width, card_min.y + card_height};
    ui_draw_panel_shadow(ImGui::GetBackgroundDrawList(), card_min, card_max, rounding);

    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    const float title_baseline = card_min.y + roundf(23.5f * scale);
    ui_draw_spaced_text(draw_list, ui_fonts.text_semibold, title_size, {card_min.x + 15.5f * scale, title_baseline},
        UI_Color_Text_Faint, get_card_title(open_card), scale);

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
                ImGui::GetColorU32(UI_Color_Reference, 0.38f), button_rounding - inset, 0, scale);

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
                const ImVec2 marker_center = {x + marker_size / 2.f, center_y};
                if (*(int*)row.param->value == row.option) {
                    ui_draw_glow(draw_list, marker_center, marker_size / 2.f, 4.35f * scale, ImGui::GetColorU32(UI_Color_Accent, 0.6f));
                    draw_list->AddCircleFilled(marker_center, marker_size / 2.f, UI_Color_Accent);
                }
                else {
                    draw_list->AddCircle(marker_center, (marker_size - scale) / 2.f, UI_Color_Text_Faint, 0, scale);
                }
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
    ImGui::End();
}

void UI::draw_dock()
{
    const float scale = ui_scale();
    const float text_size = roundf(19.3f * scale);
    const float unit_size = roundf(17.f * scale);

    char sample_count_text[16];
    snprintf(sample_count_text, sizeof(sample_count_text), "%u", sample_count);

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
        items[item_count++] = {.card = UI_Card::technique, .text = renderer_names[rendering_algorithm], .font = ui_fonts.text_semibold, .color = UI_Color_Text};
        items[item_count++] = {.card = UI_Card::sampling, .text = sample_count_text, .font = ui_fonts.numbers, .unit = "spp", .color = UI_Color_Text};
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
    const float dock_width = x - item_gap - dock_min.x;

    ImGui::SetNextWindowPos(dock_min);
    ImGui::SetNextWindowSize({dock_width, height});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
    ImGui::Begin("Dock", nullptr, overlay_window_flags | ImGuiWindowFlags_NoBackground);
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

        ImGui::SetCursorScreenPos(item_min);
        ImGui::PushID(i);
        if (ImGui::InvisibleButton("item", {item.width, height})) {
            if (item.card == UI_Card::none) {
                *item.requested = true;
            }
            else if (open_card == item.card) {
                open_card = UI_Card::none;
            }
            else {
                open_card = item.card;
                open_card_anchor = {(item_min.x + item_max.x) / 2.f, item_max.y};
            }
        }
        ImGui::PopID();
        const bool card_open = item.card != UI_Card::none && open_card == item.card;
        if (ImGui::IsItemHovered() || card_open) {
            draw_list->AddRectFilled(item_min, item_max, IM_COL32(255, 255, 255, 28), height / 2.f);
        }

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
    ImGui::End();
}

void UI::run_imgui()
{
    requests = UI_Requests{};
    for (UI_Param& param : params) {
        param.changed = false;
    }
    can_render_reference = scene_loaded && !reference_renderer_running;

    ImGui_ImplVulkan_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    handle_shortcuts();

    if (!show_ui || !scene_loaded) {
        open_card = UI_Card::none;
    }

    if (show_ui) {
        draw_fps();

        // A click on the image closes the card
        if (ImGui::IsMouseClicked(0) && !ImGui::GetIO().WantCaptureMouse) {
            open_card = UI_Card::none;
        }
        draw_dock();
        if (open_card != UI_Card::none) {
            draw_card();
        }

        const float DISTANCE = 10.0f;
        static int corner = 2;

        ImVec2 window_pos = ImVec2((corner & 1) ? ImGui::GetIO().DisplaySize.x - DISTANCE : DISTANCE,
                                   (corner & 2) ? ImGui::GetIO().DisplaySize.y - DISTANCE : DISTANCE);

        ImVec2 window_pos_pivot = ImVec2((corner & 1) ? 1.0f : 0.0f, (corner & 2) ? 1.0f : 0.0f);

        if (corner != -1) {
            ImGui::SetNextWindowPos(window_pos, ImGuiCond_Always, window_pos_pivot);
        }

        ImGui::PushStyleColor(ImGuiCol_Border, UI_Color_Hairline);
        const bool window_visible = ImGui::Begin("UI", &show_ui,
            (corner != -1 ? ImGuiWindowFlags_NoMove : 0) | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings |
            ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);
        ImGui::PopStyleColor();

        if (window_visible) {
            const ImVec2 window_min = ImGui::GetWindowPos();
            const ImVec2 window_max = {window_min.x + ImGui::GetWindowSize().x, window_min.y + ImGui::GetWindowSize().y};
            ui_draw_panel_shadow(ImGui::GetBackgroundDrawList(), window_min, window_max, ImGui::GetStyle().WindowRounding);

            ImGui::SeparatorText("Display");
            draw_params(UI_Card::display);

            ImGui::Separator();
            if (ImGui::CollapsingHeader("Diagnostics")) {
                show_time_scope(frame_time_scope);
                ImGui::Text("Camera position: %.2f %.2f %.2f", camera_position.x, camera_position.y, camera_position.z);
            }

            if (ImGui::BeginPopupContextWindow()) {
                if (ImGui::MenuItem("Custom",       NULL, corner == -1)) corner = -1;
                if (ImGui::MenuItem("Top-left",     NULL, corner == 0)) corner = 0;
                if (ImGui::MenuItem("Top-right",    NULL, corner == 1)) corner = 1;
                if (ImGui::MenuItem("Bottom-left",  NULL, corner == 2)) corner = 2;
                if (ImGui::MenuItem("Bottom-right", NULL, corner == 3)) corner = 3;
                if (ImGui::MenuItem("Close")) show_ui = false;
                ImGui::EndPopup();
            }
        }
        ImGui::End();
    }
}
