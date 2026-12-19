#include "ui.h"
#include "ui_draw.h"

#include "gpu/vk.h"
#include "lib/minilib_platform.h"

#include "imgui/imgui.h"
#include "imgui/imgui_impl_vulkan.h"
#include "imgui/imgui_impl_glfw.h"

static const ImVec4 accent_fill(0.10f, 0.35f, 0.32f, 1.0f);

static const char* renderer_names[] = {"Path tracing", "Direct lighting"};
static const ImGuiKey renderer_keys[] = {ImGuiKey_1, ImGuiKey_2};

static const ImGuiWindowFlags overlay_window_flags =
    ImGuiWindowFlags_NoDecoration |
    ImGuiWindowFlags_NoScrollWithMouse |
    ImGuiWindowFlags_NoMove |
    ImGuiWindowFlags_NoSavedSettings |
    ImGuiWindowFlags_NoFocusOnAppearing |
    ImGuiWindowFlags_NoNav;

void UI::apply_style()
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

void UI::set_dpi_scale(float scale)
{
    ImGui::GetStyle().FontScaleDpi = scale;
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

static UI_Param choice_param(const char* label, UI_Card card, int* value, const char** options, const ImGuiKey* option_keys, int option_count)
{
    return {
        .label = label,
        .card = card,
        .type = UI_Param_Type::choice,
        .value = value,
        .options = options,
        .option_keys = option_keys,
        .option_count = option_count
    };
}

static UI_Param number_param(const char* label, UI_Card card, int* value, int min, int max, int step)
{
    return {
        .label = label,
        .card = card,
        .type = UI_Param_Type::number,
        .value = value,
        .min = min,
        .max = max,
        .step = step
    };
}

void UI::create_params()
{
    const int processor_count = int(logical_processor_count());

    params = {
        choice_param("Renderer", UI_Card::technique, &rendering_algorithm, renderer_names, renderer_keys, int(array_size(renderer_names))),
        toggle_param("Vertical sync", UI_Card::display, &vsync),
        number_param("Threads", UI_Card::reference, &ref_params.thread_count, 0, processor_count, 1),
        number_param("Samples per pixel", UI_Card::reference, &ref_params.spp, 1, 65536, 1)
    };
}

void UI::create_actions()
{
    actions = {
        {"Restart accumulation", UI_Card::sampling, ImGuiKey_Backspace, &requests.restart_accumulation}
    };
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

static void select_option(UI_Param& param, int option)
{
    int* value = (int*)param.value;
    if (*value != option) {
        *value = option;
        param.changed = true;
    }
}

void UI::handle_shortcuts()
{
    const ImGuiIO& io = ImGui::GetIO();
    if (io.WantCaptureKeyboard || io.KeyCtrl || io.KeyAlt || io.KeySuper) {
        return;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F10, false)) {
        show_ui = !show_ui;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
        open_card = UI_Card::none;
    }
    for (UI_Param& param : params) {
        if (param.type != UI_Param_Type::choice) {
            continue;
        }
        for (int i = 0; i < param.option_count; i++) {
            if (ImGui::IsKeyPressed(param.option_keys[i], false)) {
                select_option(param, i);
            }
        }
    }
    for (UI_Action& action : actions) {
        if (ImGui::IsKeyPressed(action.key, false)) {
            *action.requested = true;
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
    const float number_size = float(int(30.f * scale + 0.5f));
    const float unit_size = float(int(16.4f * scale + 0.5f));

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
        x -= part.font->CalcTextSizeA(part.size, FLT_MAX, 0.f, part.text).x;
        const float y = baseline - part.font->GetFontBaked(part.size)->Ascent;
        ui_draw_text_with_shadow(ImGui::GetBackgroundDrawList(), part.font, part.size,
            {float(int(x + 0.5f)), float(int(y + 0.5f))}, part.color, part.text);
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
        else if (param.type == UI_Param_Type::number) {
            int* value = (int*)param.value;
            ImGui::SetNextItemWidth(9.f * ImGui::GetFontSize());
            if (ImGui::InputInt(param.label, value, param.step, 0)) {
                *value = clamp(*value, param.min, param.max);
                param.changed = true;
            }
        }
    }
}

static float get_text_width(ImFont* font, float size, const char* text)
{
    return font->CalcTextSizeA(size, FLT_MAX, 0.f, text).x;
}

// Returns the baseline that puts capital letters and digits in the middle of the given range
static float get_centered_baseline(float min_y, float max_y, float size)
{
    // Capital letters and digits are about half of the font size tall
    const float cap_height = 0.53f * size;
    return float(int((min_y + max_y + cap_height) / 2.f + 0.5f));
}

// Draws the text at the nearest whole pixel
static void draw_text(ImDrawList* draw_list, ImFont* font, float size, ImVec2 pos, ImU32 color, const char* text)
{
    draw_list->AddText(font, size, {float(int(pos.x + 0.5f)), float(int(pos.y + 0.5f))}, color, text);
}

// Draws the text with extra distance between the characters
static void draw_spaced_text(ImDrawList* draw_list, ImFont* font, float size, ImVec2 pos, ImU32 color, const char* text, float spacing)
{
    // Characters are placed at fractions of a pixel, text snapping has to be disabled for them
    const ImDrawListFlags flags = draw_list->Flags;
    draw_list->Flags |= ImDrawListFlags_TextNoPixelSnap;

    float x = float(int(pos.x + 0.5f));
    const float y = float(int(pos.y + 0.5f));
    for (const char* c = text; *c; c++) {
        draw_list->AddText(font, size, {x, y}, color, c, c + 1);
        x += font->CalcTextSizeA(size, FLT_MAX, 0.f, c, c + 1).x + spacing;
    }
    draw_list->Flags = flags;
}

static float get_key_box_width(ImGuiKey key)
{
    const float scale = ui_scale();
    const float text_size = float(int(15.4f * scale + 0.5f));
    return get_text_width(ui_fonts.numbers, text_size, ImGui::GetKeyName(key)) + 12.f * scale;
}

// Draws the name of the key in a box.
// The box ends at the given right edge and is centered at the given height
static void draw_key_box(ImDrawList* draw_list, float right, float center_y, ImGuiKey key)
{
    const float scale = ui_scale();
    const float text_size = float(int(15.4f * scale + 0.5f));
    const float width = float(int(get_key_box_width(key) + 0.5f));
    const float height = float(int(18.7f * scale + 0.5f));

    const ImVec2 box_min = {float(int(right - width + 0.5f)), float(int(center_y - height / 2.f + 0.5f))};
    const ImVec2 box_max = {box_min.x + width, box_min.y + height};
    draw_list->AddRectFilled(box_min, box_max, IM_COL32(255, 255, 255, 15), 4.f * scale);
    draw_list->AddRect(box_min, box_max, UI_Color_Hairline, 4.f * scale);

    const float baseline = get_centered_baseline(box_min.y, box_max.y, text_size);
    draw_text(draw_list, ui_fonts.numbers, text_size, {box_min.x + 6.f * scale, baseline - ui_fonts.numbers->GetFontBaked(text_size)->Ascent},
        UI_Color_Text_Dim, ImGui::GetKeyName(key));
}

static const char* get_card_title(UI_Card card)
{
    if (card == UI_Card::technique) {
        return "RENDERING TECHNIQUE";
    }
    if (card == UI_Card::sampling) {
        return "SAMPLING";
    }
    ASSERT(false);
    return "";
}

void UI::draw_card()
{
    const float scale = ui_scale();
    const float text_size = float(int(19.3f * scale + 0.5f));
    const float title_size = float(int(15.f * scale + 0.5f));

    struct Row
    {
        const char* label;
        ImGuiKey key;
        UI_Param* param; // set for an option of a choice
        int option;
        UI_Action* action; // set for an action
    };
    Array<Row> rows;
    for (UI_Param& param : params) {
        if (param.card == open_card && param.type == UI_Param_Type::choice) {
            for (int i = 0; i < param.option_count; i++) {
                rows.add({param.options[i], param.option_keys[i], &param, i, nullptr});
            }
        }
    }
    for (UI_Action& action : actions) {
        if (action.card == open_card) {
            rows.add({action.label, action.key, nullptr, 0, &action});
        }
    }

    const float card_padding = 8.f * scale;
    const float rows_top = float(int(30.5f * scale + 0.5f));
    const float row_height = float(int(33.f * scale + 0.5f));
    const float row_padding = 9.5f * scale;
    const float marker_size = 8.f * scale;
    const float gap = 10.f * scale;

    float card_width = 246.5f * scale;
    for (const Row& row : rows) {
        float width = get_text_width(ui_fonts.text, text_size, row.label) + gap + get_key_box_width(row.key);
        if (row.param) {
            width += marker_size + gap;
        }
        card_width = max(card_width, width + 2.f * (row_padding + card_padding));
    }
    card_width = float(int(card_width + 0.5f));
    const float card_height = float(int(rows_top + rows.size() * row_height + card_padding + 0.5f));

    // The card is centered under the anchor and kept inside the window
    const float margin = 8.f * scale;
    const ImVec2 display_size = ImGui::GetIO().DisplaySize;
    ImVec2 card_min;
    card_min.x = clamp(open_card_anchor.x - card_width / 2.f, margin, max(margin, display_size.x - card_width - margin));
    card_min.y = clamp(open_card_anchor.y + margin, margin, max(margin, display_size.y - card_height - margin));
    card_min = {float(int(card_min.x + 0.5f)), float(int(card_min.y + 0.5f))};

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
    const float title_baseline = card_min.y + float(int(23.5f * scale + 0.5f));
    draw_spaced_text(draw_list, ui_fonts.text_semibold, title_size,
        {card_min.x + 15.5f * scale, title_baseline - ui_fonts.text_semibold->GetFontBaked(title_size)->Ascent},
        UI_Color_Text_Faint, get_card_title(open_card), scale);

    for (size_t i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        const ImVec2 row_min = {card_min.x + card_padding, card_min.y + rows_top + i * row_height};
        const ImVec2 row_max = {card_max.x - card_padding, row_min.y + row_height};
        const float center_y = (row_min.y + row_max.y) / 2.f;

        ImGui::SetCursorScreenPos(row_min);
        ImGui::PushID(int(i));
        const bool clicked = ImGui::InvisibleButton("row", {row_max.x - row_min.x, row_height});
        ImGui::PopID();
        if (ImGui::IsItemHovered()) {
            draw_list->AddRectFilled(row_min, row_max, IM_COL32(255, 255, 255, 18), 9.f * scale);
        }

        float x = row_min.x + row_padding;
        if (row.param) {
            if (clicked) {
                select_option(*row.param, row.option);
            }
            const ImVec2 marker_center = {x + marker_size / 2.f, center_y};
            if (*(int*)row.param->value == row.option) {
                draw_list->AddCircleFilled(marker_center, marker_size / 2.f, UI_Color_Accent);
            }
            else {
                draw_list->AddCircle(marker_center, (marker_size - scale) / 2.f, UI_Color_Text_Faint, 0, scale);
            }
            x += marker_size + gap;
        }
        else if (clicked) {
            *row.action->requested = true;
        }
        const float baseline = get_centered_baseline(row_min.y, row_max.y, text_size);
        draw_text(draw_list, ui_fonts.text, text_size, {x, baseline - ui_fonts.text->GetFontBaked(text_size)->Ascent}, UI_Color_Text, row.label);
        draw_key_box(draw_list, row_max.x - row_padding, center_y, row.key);
    }
    ImGui::End();
}

void UI::draw_dock()
{
    // A click on the image closes the card
    if (ImGui::IsMouseClicked(0) && !ImGui::GetIO().WantCaptureMouse) {
        open_card = UI_Card::none;
    }

    const float scale = ui_scale();
    const float text_size = float(int(19.3f * scale + 0.5f));
    const float unit_size = float(int(17.f * scale + 0.5f));

    char sample_count_text[16];
    snprintf(sample_count_text, sizeof(sample_count_text), "%u", sample_count);

    struct Item
    {
        UI_Card card;
        const char* text;
        ImFont* font;
        const char* unit; // faint text after the main text, can be null
    };
    const Item items[] = {
        {UI_Card::technique, renderer_names[rendering_algorithm], ui_fonts.text_semibold, nullptr},
        {UI_Card::sampling, sample_count_text, ui_fonts.numbers, "spp"}
    };

    const float height = float(int(33.f * scale + 0.5f));
    const float padding = 12.f * scale;
    const float item_gap = float(int(2.f * scale + 0.5f));
    const float unit_gap = 6.5f * scale;

    float widths[array_size(items)];
    float dock_width = 0.f;
    for (size_t i = 0; i < array_size(items); i++) {
        float width = 2.f * padding + get_text_width(items[i].font, text_size, items[i].text);
        if (items[i].unit) {
            width += unit_gap + get_text_width(ui_fonts.text, unit_size, items[i].unit);
        }
        widths[i] = float(int(width + 0.5f));
        dock_width += widths[i] + (i > 0 ? item_gap : 0.f);
    }

    const ImVec2 dock_min = {float(int(13.f * scale + 0.5f)), float(int(10.9f * scale + 0.5f))};
    ImGui::SetNextWindowPos(dock_min);
    ImGui::SetNextWindowSize({dock_width, height});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
    ImGui::Begin("Dock", nullptr, overlay_window_flags | ImGuiWindowFlags_NoBackground);
    ImGui::PopStyleVar();

    // The items are drawn behind the window, the window only takes the mouse input
    ImDrawList* draw_list = ImGui::GetBackgroundDrawList();
    const float baseline = get_centered_baseline(dock_min.y, dock_min.y + height, text_size);

    float x = dock_min.x;
    for (size_t i = 0; i < array_size(items); i++) {
        const Item& item = items[i];
        const ImVec2 item_min = {x, dock_min.y};
        const ImVec2 item_max = {x + widths[i], dock_min.y + height};

        ImGui::SetCursorScreenPos(item_min);
        ImGui::PushID(int(i));
        if (ImGui::InvisibleButton("item", {widths[i], height})) {
            if (open_card == item.card) {
                open_card = UI_Card::none;
            }
            else {
                open_card = item.card;
                open_card_anchor = {(item_min.x + item_max.x) / 2.f, item_max.y};
            }
        }
        ImGui::PopID();
        if (ImGui::IsItemHovered() || open_card == item.card) {
            draw_list->AddRectFilled(item_min, item_max, IM_COL32(255, 255, 255, 28), height / 2.f);
        }

        float text_x = x + padding;
        ui_draw_text_with_shadow(draw_list, item.font, text_size,
            {float(int(text_x + 0.5f)), baseline - item.font->GetFontBaked(text_size)->Ascent}, UI_Color_Text, item.text);
        if (item.unit) {
            text_x += get_text_width(item.font, text_size, item.text) + unit_gap;
            ui_draw_text_with_shadow(draw_list, ui_fonts.text, unit_size,
                {float(int(text_x + 0.5f)), baseline - ui_fonts.text->GetFontBaked(unit_size)->Ascent}, UI_Color_Text_Faint, item.unit);
        }
        x += widths[i] + item_gap;
    }
    ImGui::End();

    if (open_card != UI_Card::none) {
        draw_card();
    }
}

void UI::run_imgui()
{
    requests = UI_Requests{};
    for (UI_Param& param : params) {
        param.changed = false;
    }

    ImGui_ImplVulkan_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    handle_shortcuts();

    if (show_ui) {
        draw_fps();
        draw_dock();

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

            ImGui::SeparatorText("Reference render");
            draw_params(UI_Card::reference);
            ImGui::BeginDisabled(reference_renderer_running || !scene_loaded);
            ImGui::PushStyleColor(ImGuiCol_Button, accent_fill);
            if (ImGui::Button("Render reference image", ImVec2(-FLT_MIN, 0.0f))) {
                requests.render_reference = true;
            }
            ImGui::PopStyleColor();
            ImGui::EndDisabled();

            ImGui::SeparatorText("Project file");
            ImGui::SetNextItemWidth(-FLT_MIN);
            ImGui::InputText("##Project file", project_file, sizeof(project_file));
            if (ImGui::Button("Load")) {
                requests.load_project = true;
            }
            ImGui::SameLine();
            if (ImGui::Button("Unload")) {
                requests.unload_project = true;
            }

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
    if (!show_ui) {
        open_card = UI_Card::none;
    }
}
