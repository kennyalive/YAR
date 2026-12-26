#pragma once

#include "imgui/imgui.h"

constexpr ImU32 UI_Color_Text = IM_COL32(234, 242, 239, 255);
constexpr ImU32 UI_Color_Text_Dim = IM_COL32(234, 242, 239, 173);
constexpr ImU32 UI_Color_Text_Faint = IM_COL32(234, 242, 239, 112);
constexpr ImU32 UI_Color_Hairline = IM_COL32(255, 255, 255, 33);
constexpr ImU32 UI_Color_Card = IM_COL32(17, 26, 26, 204);
constexpr ImU32 UI_Color_Accent = IM_COL32(111, 224, 195, 255);
constexpr ImU32 UI_Color_Reference = IM_COL32(255, 185, 94, 255);
constexpr ImU32 UI_Color_Warning = IM_COL32(255, 185, 94, 255);

// Colors for the parts of a chart.
// Neighbors are easy to tell apart, also for color blind people.
// The first seven colors are followed by their lighter and darker versions
constexpr ImU32 UI_Chart_Colors[] = {
    IM_COL32(50, 181, 125, 255),
    IM_COL32(31, 120, 171, 255),
    IM_COL32(156, 133, 252, 255),
    IM_COL32(107, 125, 34, 255),
    IM_COL32(236, 103, 151, 255),
    IM_COL32(155, 73, 173, 255),
    IM_COL32(192, 60, 45, 255),

    IM_COL32(122, 207, 171, 255),
    IM_COL32(109, 167, 200, 255),
    IM_COL32(191, 176, 253, 255),
    IM_COL32(159, 171, 111, 255),
    IM_COL32(243, 156, 187, 255),
    IM_COL32(190, 137, 202, 255),
    IM_COL32(214, 128, 119, 255),

    IM_COL32(35, 127, 88, 255),
    IM_COL32(22, 84, 120, 255),
    IM_COL32(109, 93, 176, 255),
    IM_COL32(75, 88, 24, 255),
    IM_COL32(165, 72, 106, 255),
    IM_COL32(109, 51, 121, 255),
    IM_COL32(134, 42, 31, 255)
};

struct UI_Fonts
{
    ImFont* text = nullptr;
    ImFont* text_semibold = nullptr;
    ImFont* numbers = nullptr;
};
extern UI_Fonts ui_fonts;

void ui_load_fonts();

// Returns the UI scale factor (1.5 at 150%).
// Multiply sizes and distances specified in pixels at 100% scale by this factor
float ui_scale();

float ui_get_text_width(ImFont* font, float size, const char* text);

// Returns the baseline that puts capital letters and digits in the middle of the given range
float ui_get_centered_baseline(float min_y, float max_y, float size);

// Text draw functions place the baseline at pos.y and snap to whole pixels.
// Only ui_draw_text is dimmed between BeginDisabled and EndDisabled
void ui_draw_text(ImDrawList* draw_list, ImFont* font, float size, ImVec2 pos, ImU32 color, const char* text);
void ui_draw_spaced_text(ImDrawList* draw_list, ImFont* font, float size, ImVec2 pos, ImU32 color, const char* text, float spacing);
void ui_draw_text_with_shadow(ImDrawList* draw_list, ImFont* font, float size, ImVec2 pos, ImU32 color, const char* text);

void ui_draw_panel_shadow(ImDrawList* draw_list, ImVec2 panel_min, ImVec2 panel_max, float rounding);

// Draws the glow of a dot, which is the dot blurred with the given deviation.
// The alpha of the color sets the strength of the glow
void ui_draw_glow(ImDrawList* draw_list, ImVec2 center, float radius, float deviation, ImU32 color);

// Draws the marker of a row: a glowing dot when on, a ring when off
void ui_draw_marker(ImDrawList* draw_list, ImVec2 center, float size, bool on);

// Draws a pin in a square of the given size: filled when on, an outline when off
void ui_draw_pin(ImDrawList* draw_list, ImVec2 center, float size, bool on);

void ui_draw_magnifier(ImDrawList* draw_list, ImVec2 center, float size, ImU32 color);

float ui_get_key_box_width(ImGuiKeyChord key);
void ui_draw_key_box(ImDrawList* draw_list, float right, float center_y, ImGuiKeyChord key);

// Draws the highlight of the last item, which fades in and out
void ui_draw_highlight(ImDrawList* draw_list, ImVec2 item_min, ImVec2 item_max, float rounding, bool highlighted);

// Fades in and raises what the current window has drawn.
// Called right before the end of the window, a child window needs its own call
void ui_animate_opening(double open_time);
