#include "ui.h"
#include "ui_draw.h"

#include "gpu/vk.h"
#include "lib/minilib_platform.h"

#include "imgui/imgui.h"
#include "imgui/imgui_impl_vulkan.h"
#include "imgui/imgui_impl_glfw.h"

static const ImVec4 accent_fill(0.10f, 0.35f, 0.32f, 1.0f);

void UI::apply_style() {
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

static UI_Param toggle_param(const char* label, UI_Param_Group group, bool* value)
{
    return {
        .label = label,
        .group = group,
        .type = UI_Param_Type::toggle,
        .value = value
    };
}

static UI_Param choice_param(const char* label, UI_Param_Group group, int* value, const char** options, int option_count)
{
    return {
        .label = label,
        .group = group,
        .type = UI_Param_Type::choice,
        .value = value,
        .options = options,
        .option_count = option_count
    };
}

static UI_Param number_param(const char* label, UI_Param_Group group, int* value, int min, int max, int step)
{
    return {
        .label = label,
        .group = group,
        .type = UI_Param_Type::number,
        .value = value,
        .min = min,
        .max = max,
        .step = step
    };
}

void UI::create_params()
{
    // Static because the table keeps the pointer to the names
    static const char* renderer_names[] = {"Direct lighting", "Path tracing"};

    const int processor_count = int(logical_processor_count());

    params = {
        choice_param("Renderer", UI_Param_Group::renderer, &rendering_algorithm, renderer_names, int(array_size(renderer_names))),
        toggle_param("Vertical sync", UI_Param_Group::renderer, &vsync),
        number_param("Threads", UI_Param_Group::reference, &ref_params.thread_count, 0, processor_count, 1),
        number_param("Samples per pixel", UI_Param_Group::reference, &ref_params.spp, 1, 65536, 1)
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

void UI::draw_params(UI_Param_Group group)
{
    for (UI_Param& param : params) {
        if (param.group != group) {
            continue;
        }
        if (param.type == UI_Param_Type::toggle) {
            param.changed |= ImGui::Checkbox(param.label, (bool*)param.value);
        }
        else if (param.type == UI_Param_Type::choice) {
            for (int i = 0; i < param.option_count; i++) {
                if (i > 0) {
                    ImGui::SameLine();
                }
                param.changed |= ImGui::RadioButton(param.options[i], (int*)param.value, i);
            }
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

UI_Actions UI::run_imgui()
{
    UI_Actions actions;
    for (UI_Param& param : params) {
        param.changed = false;
    }

    ImGui_ImplVulkan_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    if (show_ui) {
        draw_fps();

        const float DISTANCE = 10.0f;
        static int corner = 0;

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

            ImGui::SeparatorText("Renderer");
            draw_params(UI_Param_Group::renderer);

            ImGui::SeparatorText("Reference render");
            draw_params(UI_Param_Group::reference);
            ImGui::BeginDisabled(reference_renderer_running || !scene_loaded);
            ImGui::PushStyleColor(ImGuiCol_Button, accent_fill);
            if (ImGui::Button("Render reference image", ImVec2(-FLT_MIN, 0.0f))) {
                actions.reference_render_requested = true;
            }
            ImGui::PopStyleColor();
            ImGui::EndDisabled();

            ImGui::SeparatorText("Project file");
            ImGui::SetNextItemWidth(-FLT_MIN);
            ImGui::InputText("##Project file", project_file, sizeof(project_file));
            if (ImGui::Button("Load")) {
                actions.load_project = true;
            }
            ImGui::SameLine();
            if (ImGui::Button("Unload")) {
                actions.unload_project = true;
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
    return actions;
}
