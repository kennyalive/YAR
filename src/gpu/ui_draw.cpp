#include "ui_draw.h"

#include "lib/minilib.h"
#include "lib/minilib_platform.h"
#include "lib/math.h"

#include "cascadia-code/yar_numbers_bold.h"

UI_Fonts ui_fonts;

static const float animation_seconds = 0.1f;

// ImGui takes the line height from the hhea table of the font
static float get_line_height_in_ems(const uint8_t* font_data)
{
    auto read_u16 = [](const uint8_t* p) { return (p[0] << 8) | p[1]; };
    auto read_u32 = [](const uint8_t* p) { return (uint32_t(p[0]) << 24) | (p[1] << 16) | (p[2] << 8) | p[3]; };

    const uint8_t* head = nullptr;
    const uint8_t* hhea = nullptr;
    const int table_count = read_u16(font_data + 4);
    for (int i = 0; i < table_count; i++) {
        const uint8_t* table_record = font_data + 12 + 16 * i;
        if (memcmp(table_record, "head", 4) == 0) {
            head = font_data + read_u32(table_record + 8);
        }
        else if (memcmp(table_record, "hhea", 4) == 0) {
            hhea = font_data + read_u32(table_record + 8);
        }
    }
    ASSERT(head && hhea);

    const int units_per_em = read_u16(head + 18);
    const int ascent = int16_t(read_u16(hhea + 4));
    const int descent = int16_t(read_u16(hhea + 6));
    return float(ascent - descent) / units_per_em;
}

static ImFont* create_font(const uint8_t* font_data, size_t size, float scale, float brightness)
{
    ImFontConfig config;
    config.FontDataOwnedByAtlas = false;
    config.ExtraSizeScale = scale;
    config.RasterizerMultiply = brightness;
    return ImGui::GetIO().Fonts->AddFontFromMemoryTTF((void*)font_data, int(size), 0.f, &config);
}

void ui_load_fonts()
{
    // Static because ImGui keeps the pointer to the font data
    static Array<uint8_t> text_font_data;
    static Array<uint8_t> text_semibold_font_data;

    ASSERT(ImGui::GetIO().Fonts->Fonts.empty());

    // ImGui sizes fonts by line height. Characters fill more of that height in some
    // fonts than in others. Scale the number font so its digits look the same size
    // as the surrounding text
    float numbers_font_scale = 1.f;

    // Makes the strokes of Segoe UI heavier
    const float segoe_ui_brightness = 1.5f;

    const char* windows_directory = getenv("SystemRoot");
    if (windows_directory && fs_load(path_join(windows_directory, "Fonts/segoeui.ttf"), text_font_data)) {
        ui_fonts.text = create_font(text_font_data.data(), text_font_data.size(), 1.f, segoe_ui_brightness);
        numbers_font_scale = get_line_height_in_ems(YAR_Numbers_Bold_Font_Data) / get_line_height_in_ems(text_font_data.data());
    }
    else {
        ui_fonts.text = ImGui::GetIO().Fonts->AddFontDefaultVector();
    }
    ImGui::GetIO().FontDefault = ui_fonts.text;

    if (windows_directory && fs_load(path_join(windows_directory, "Fonts/seguisb.ttf"), text_semibold_font_data)) {
        ui_fonts.text_semibold = create_font(text_semibold_font_data.data(), text_semibold_font_data.size(), 1.f, segoe_ui_brightness);
    }
    else {
        ui_fonts.text_semibold = ui_fonts.text;
    }
    ui_fonts.numbers = create_font(YAR_Numbers_Bold_Font_Data, sizeof(YAR_Numbers_Bold_Font_Data), numbers_font_scale, 1.f);
}

float ui_scale()
{
    return ImGui::GetStyle().FontScaleDpi;
}

float ui_get_text_width(ImFont* font, float size, const char* text)
{
    return font->CalcTextSizeA(size, FLT_MAX, 0.f, text).x;
}

float ui_get_centered_baseline(float min_y, float max_y, float size)
{
    // Capital letters and digits are about half of the font size tall
    const float cap_height = 0.53f * size;
    return roundf((min_y + max_y + cap_height) / 2.f);
}

void ui_draw_text(ImDrawList* draw_list, ImFont* font, float size, ImVec2 pos, ImU32 color, const char* text)
{
    const ImVec2 top_left = {roundf(pos.x), roundf(pos.y - font->GetFontBaked(size)->Ascent)};
    draw_list->AddText(font, size, top_left, ImGui::GetColorU32(color), text);
}

void ui_draw_spaced_text(ImDrawList* draw_list, ImFont* font, float size, ImVec2 pos, ImU32 color, const char* text, float spacing)
{
    // Characters are placed at fractions of a pixel, text snapping has to be disabled for them
    const ImDrawListFlags flags = draw_list->Flags;
    draw_list->Flags |= ImDrawListFlags_TextNoPixelSnap;

    float x = roundf(pos.x);
    const float y = roundf(pos.y - font->GetFontBaked(size)->Ascent);
    for (const char* c = text; *c; c++) {
        draw_list->AddText(font, size, {x, y}, color, c, c + 1);
        x += font->CalcTextSizeA(size, FLT_MAX, 0.f, c, c + 1).x + spacing;
    }
    draw_list->Flags = flags;
}

void ui_draw_text_with_shadow(ImDrawList* draw_list, ImFont* font, float size, ImVec2 pos, ImU32 color, const char* text)
{
    // Radii (100% scale) and alphas approximate a deviation 1.5 gaussian blur
    struct Ring
    {
        float radius;
        int tap_count;
        int alpha;
    };
    const Ring rings[] = { {0.f, 1, 33}, {1.4f, 6, 24}, {2.8f, 12, 7} };

    const float scale = ui_scale();
    const ImVec2 top_left = {roundf(pos.x), roundf(pos.y - font->GetFontBaked(size)->Ascent)};
    const ImVec2 center = {top_left.x, top_left.y + scale};

    // Taps are placed at fractions of a pixel, text snapping has to be disabled for them
    const ImDrawListFlags flags = draw_list->Flags;
    draw_list->Flags |= ImDrawListFlags_TextNoPixelSnap;
    for (const Ring& ring : rings) {
        for (int i = 0; i < ring.tap_count; i++) {
            const float angle = Pi2 * i / ring.tap_count;
            const ImVec2 tap = {center.x + ring.radius * scale * cosf(angle), center.y + ring.radius * scale * sinf(angle)};
            draw_list->AddText(font, size, tap, IM_COL32(0, 0, 0, ring.alpha), text);
        }
    }
    draw_list->Flags = flags;

    draw_list->AddText(font, size, top_left, color, text);
}

// Fraction of the gaussian centered at point that falls inside the rectangle
static float get_blurred_rect_value(ImVec2 point, ImVec2 rect_min, ImVec2 rect_max, float deviation)
{
    const float k = 1.f / (deviation * sqrtf(2.f));
    const float x_fraction = 0.5f * (erff((rect_max.x - point.x) * k) - erff((rect_min.x - point.x) * k));
    const float y_fraction = 0.5f * (erff((rect_max.y - point.y) * k) - erff((rect_min.y - point.y) * k));
    return x_fraction * y_fraction;
}

// Assumes closed rings with point_count vertices each
static void write_ring_indices(ImDrawList* draw_list, unsigned int first_index, int ring_count, int point_count)
{
    for (int ring = 0; ring < ring_count - 1; ring++) {
        for (int i = 0; i < point_count; i++) {
            const unsigned int a = first_index + ring * point_count + i;
            const unsigned int b = first_index + ring * point_count + (i + 1) % point_count;
            const unsigned int c = a + point_count;
            const unsigned int d = b + point_count;
            draw_list->PrimWriteIdx(ImDrawIdx(a));
            draw_list->PrimWriteIdx(ImDrawIdx(b));
            draw_list->PrimWriteIdx(ImDrawIdx(d));
            draw_list->PrimWriteIdx(ImDrawIdx(a));
            draw_list->PrimWriteIdx(ImDrawIdx(d));
            draw_list->PrimWriteIdx(ImDrawIdx(c));
        }
    }
}

void ui_draw_panel_shadow(ImDrawList* draw_list, ImVec2 panel_min, ImVec2 panel_max, float rounding)
{
    const float deviation = 25.f * ui_scale();
    const float offset_y = 20.f * ui_scale();
    const float opacity = 0.5f;

    // The shadow is the panel rectangle moved down and blurred
    const ImVec2 shadow_min = {panel_min.x, panel_min.y + offset_y};
    const ImVec2 shadow_max = {panel_max.x, panel_max.y + offset_y};

    struct Outline_Point
    {
        ImVec2 pos;
        ImVec2 normal;
    };

    // Panel outline, clockwise from the left end of the top left corner.
    // The shadow value changes along the edges, so they are split into short segments
    const int arc_segment_count = 8;
    const float max_edge_segment_length = deviation / 1.5f;
    const ImVec2 corner_centers[4] = {
        {panel_min.x + rounding, panel_min.y + rounding},
        {panel_max.x - rounding, panel_min.y + rounding},
        {panel_max.x - rounding, panel_max.y - rounding},
        {panel_min.x + rounding, panel_max.y - rounding}
    };
    Array<Outline_Point> outline;
    for (int corner = 0; corner < 4; corner++) {
        const ImVec2 center = corner_centers[corner];
        for (int i = 0; i <= arc_segment_count; i++) {
            const float angle = Pi + Pi_Over_2 * (corner + float(i) / arc_segment_count);
            const ImVec2 normal = {cosf(angle), sinf(angle)};
            outline.add({{center.x + normal.x * rounding, center.y + normal.y * rounding}, normal});
        }
        const ImVec2 normal = outline.last().normal;
        const ImVec2 from = outline.last().pos;
        const ImVec2 next_center = corner_centers[(corner + 1) % 4];
        const ImVec2 to = {next_center.x + normal.x * rounding, next_center.y + normal.y * rounding};
        const float edge_length = fabsf(to.x - from.x) + fabsf(to.y - from.y);
        const int segment_count = int(edge_length / max_edge_segment_length) + 1;
        for (int i = 1; i < segment_count; i++) {
            const float t = float(i) / segment_count;
            outline.add({{from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t}, normal});
        }
    }

    // Rings repeat the outline outward, fading out on the last ring.
    // First ring is inset 1px to avoid a gap at the antialiased panel edge
    const int ring_count = 9;
    const float extent = offset_y + 2.3f * deviation;
    const int point_count = int(outline.size());

    draw_list->PrimReserve(point_count * (ring_count - 1) * 6, point_count * ring_count);
    const unsigned int first_index = draw_list->_VtxCurrentIdx;
    const ImVec2 uv = ImGui::GetFontTexUvWhitePixel();

    for (int ring = 0; ring < ring_count; ring++) {
        const float distance = (ring == 0) ? -1.f : extent * ring / (ring_count - 1);
        for (const Outline_Point& point : outline) {
            const ImVec2 pos = {point.pos.x + point.normal.x * distance, point.pos.y + point.normal.y * distance};
            float alpha = 0.f;
            if (ring != ring_count - 1) {
                alpha = opacity * get_blurred_rect_value(pos, shadow_min, shadow_max, deviation);
            }
            draw_list->PrimWriteVtx(pos, uv, IM_COL32(0, 0, 0, int(alpha * 255.f + 0.5f)));
        }
    }
    write_ring_indices(draw_list, first_index, ring_count, point_count);
}

void ui_draw_glow(ImDrawList* draw_list, ImVec2 center, float radius, float deviation, ImU32 color)
{
    // Use an equal-area square for the dot to reuse get_blurred_rect_value
    const float half_side = radius * sqrtf(Pi) / 2.f;
    const ImVec2 square_min = {center.x - half_side, center.y - half_side};
    const ImVec2 square_max = {center.x + half_side, center.y + half_side};

    // Concentric rings around the center, fading out on the last ring
    const int ring_count = 8;
    const int point_count = 24;
    const float extent = radius + 2.5f * deviation;
    const float opacity = float(color >> IM_COL32_A_SHIFT) / 255.f;

    draw_list->PrimReserve(point_count * (ring_count - 1) * 6, point_count * ring_count);
    const unsigned int first_index = draw_list->_VtxCurrentIdx;
    const ImVec2 uv = ImGui::GetFontTexUvWhitePixel();

    for (int ring = 0; ring < ring_count; ring++) {
        const float distance = extent * ring / (ring_count - 1);
        for (int i = 0; i < point_count; i++) {
            const float angle = Pi2 * i / point_count;
            const ImVec2 pos = {center.x + distance * cosf(angle), center.y + distance * sinf(angle)};
            float alpha = 0.f;
            if (ring != ring_count - 1) {
                alpha = opacity * get_blurred_rect_value(pos, square_min, square_max, deviation);
            }
            draw_list->PrimWriteVtx(pos, uv, (color & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, int(alpha * 255.f + 0.5f)));
        }
    }
    write_ring_indices(draw_list, first_index, ring_count, point_count);
}

void ui_draw_marker(ImDrawList* draw_list, ImVec2 center, float size, bool on)
{
    const float scale = ui_scale();
    if (on) {
        ui_draw_glow(draw_list, center, size / 2.f, 4.35f * scale, ImGui::GetColorU32(UI_Color_Accent, 0.6f));
        draw_list->AddCircleFilled(center, size / 2.f, UI_Color_Accent);
    }
    else {
        draw_list->AddCircle(center, (size - scale) / 2.f, UI_Color_Text_Faint, 0, scale);
    }
}

void ui_draw_pin(ImDrawList* draw_list, ImVec2 center, float size, bool on)
{
    // Outline of the head and the ends of the needle, in a square of 16 units
    static const ImVec2 head[] = {
        {9.6f, 2.4f}, {13.6f, 6.4f}, {11.6f, 7.1f}, {9.5f, 9.2f}, {9.8f, 12.f},
        {8.6f, 13.1f}, {2.9f, 7.4f}, {4.f, 6.2f}, {6.8f, 6.5f}, {8.9f, 4.4f}
    };
    static const ImVec2 needle[] = {{5.6f, 10.4f}, {2.5f, 13.5f}};

    const float unit = size / 16.f;
    const ImVec2 origin = {center.x - size / 2.f, center.y - size / 2.f};
    const ImU32 color = on ? UI_Color_Accent : UI_Color_Text_Faint;
    const float thickness = 1.4f * unit;

    ImVec2 points[array_size(head)];
    const int point_count = int(array_size(points));
    for (int i = 0; i < point_count; i++) {
        points[i] = {origin.x + head[i].x * unit, origin.y + head[i].y * unit};
    }
    if (on) {
        draw_list->AddConcavePolyFilled(points, point_count, color);
    }
    draw_list->AddPolyline(points, point_count, color, thickness, ImDrawFlags_Closed);
    draw_list->AddLine({origin.x + needle[0].x * unit, origin.y + needle[0].y * unit},
        {origin.x + needle[1].x * unit, origin.y + needle[1].y * unit}, color, thickness);
}

void ui_draw_magnifier(ImDrawList* draw_list, ImVec2 center, float size, ImU32 color)
{
    // Lens and handle, in a square of 16 units
    const float unit = size / 16.f;
    const ImVec2 origin = {center.x - size / 2.f, center.y - size / 2.f};
    const float thickness = 1.5f * unit;
    draw_list->AddCircle({origin.x + 7.f * unit, origin.y + 7.f * unit}, 4.5f * unit, color, 0, thickness);
    draw_list->AddLine({origin.x + 10.3f * unit, origin.y + 10.3f * unit}, {origin.x + 14.f * unit, origin.y + 14.f * unit}, color, thickness);
}

struct Key_Box
{
    char name[32]; // "Ctrl+O" for example
    float text_size;
    float padding;
    float width;
};

static Key_Box get_key_box(ImGuiKeyChord key)
{
    const float scale = ui_scale();
    const ImGuiKey main_key = ImGuiKey(key & ~ImGuiMod_Mask_);
    const char* key_name = (main_key == ImGuiKey_Escape) ? "Esc" : ImGui::GetKeyName(main_key);
    Key_Box box;
    snprintf(box.name, sizeof(box.name), "%s%s", (key & ImGuiMod_Ctrl) ? "Ctrl+" : "", key_name);
    box.text_size = roundf(15.4f * scale);
    box.padding = 6.f * scale;
    box.width = roundf(ui_get_text_width(ui_fonts.numbers, box.text_size, box.name) + 2.f * box.padding);
    return box;
}

float ui_get_key_box_width(ImGuiKeyChord key)
{
    return get_key_box(key).width;
}

void ui_draw_key_box(ImDrawList* draw_list, float right, float center_y, ImGuiKeyChord key)
{
    const float scale = ui_scale();
    const Key_Box box = get_key_box(key);
    const float height = roundf(18.7f * scale);

    const ImVec2 box_min = {roundf(right - box.width), roundf(center_y - height / 2.f)};
    const ImVec2 box_max = {box_min.x + box.width, box_min.y + height};
    draw_list->AddRectFilled(box_min, box_max, ImGui::GetColorU32(IM_COL32(255, 255, 255, 15)), 4.f * scale);
    draw_list->AddRect(box_min, box_max, ImGui::GetColorU32(UI_Color_Hairline), 4.f * scale);

    const float baseline = ui_get_centered_baseline(box_min.y, box_max.y, box.text_size);
    ui_draw_text(draw_list, ui_fonts.numbers, box.text_size, {box_min.x + box.padding, baseline}, UI_Color_Text_Dim, box.name);
}

void ui_draw_highlight(ImDrawList* draw_list, ImVec2 item_min, ImVec2 item_max, float rounding, bool highlighted)
{
    float* strength = ImGui::GetStateStorage()->GetFloatRef(ImGui::GetItemID(), highlighted ? 1.f : 0.f);
    const float step = ImGui::GetIO().DeltaTime / animation_seconds;
    *strength = clamp(*strength + (highlighted ? step : -step), 0.f, 1.f);
    draw_list->AddRectFilled(item_min, item_max, ImGui::GetColorU32(IM_COL32_WHITE, 0.11f * *strength), rounding);
}

void ui_animate_opening(double open_time)
{
    const float progress = float(ImGui::GetTime() - open_time) / animation_seconds;
    if (progress >= 1.f) {
        return;
    }
    const float remaining = (1.f - progress) * (1.f - progress); // slows down at the end
    const float opacity = 1.f - remaining;
    const float offset = 5.8f * ui_scale() * remaining;

    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    for (ImDrawVert& vertex : draw_list->VtxBuffer) {
        vertex.pos.y += offset;
        const ImU32 alpha = ImU32(float(vertex.col >> IM_COL32_A_SHIFT) * opacity);
        vertex.col = (vertex.col & ~IM_COL32_A_MASK) | (alpha << IM_COL32_A_SHIFT);
    }
    for (ImDrawCmd& command : draw_list->CmdBuffer) {
        command.ClipRect.y += offset;
        command.ClipRect.w += offset;
    }
}
