#include "lib/common.h"
#include "yar.h"

#include "lib/minilib.h"
#include "lib/scene_loader.h"

#include "glfw/glfw3.h"

#ifdef _WIN32
#define GLFW_EXPOSE_NATIVE_WIN32
#define WIN32_LEAN_AND_MEAN
#include "glfw/glfw3native.h"
#include <dwmapi.h>
#endif

struct Command_Line_Params
{
    bool requested_help_info = false;
    String data_dir;
    int gpu_index = -1;
    int ui_scale_percent = 0; // 0 means the display scaling is used
    String input_file;
};

struct Window_State
{
    GLFWwindow* window = nullptr;
    YAR* yar = nullptr;
    int width = 1600;
    int height = 1000;
    bool active = false;
    bool vsync = false;
};

static Command_Line_Params parse_command_line(int argc, char** argv)
{
    Command_Line_Params params;
    for (int i = 1; i < argc; i++) {
        const bool last = (i == argc - 1);
        if (strcmp(argv[i], "-gpu") == 0) {
            if (last) {
                printf("-gpu parameter does not specify integer gpu index\n");
            }
            else {
                String_View text = argv[i + 1];
                if (!string_parse_int(text, params.gpu_index)) {
                    error("Invalid GPU index: %s", argv[i + 1]);
                }
                i++;
            }
        }
        else if (strcmp(argv[i], "-data-dir") == 0) {
            if (last) {
                printf("-data-dir parameter does not specify location of program's data folder\n");
            }
            else {
                set_data_directory(argv[i+1]);
                i++;
            }
        }
        else if (strcmp(argv[i], "-ui-scale") == 0) {
            if (last) {
                printf("-ui-scale parameter does not specify UI scale in percent\n");
            }
            else {
                String_View text = argv[i + 1];
                if (!string_parse_int(text, params.ui_scale_percent) || params.ui_scale_percent <= 0) {
                    error("Invalid UI scale: %s", argv[i + 1]);
                }
                i++;
            }
        }
        else if (strcmp(argv[i], "-help") == 0) {
            printf("%-15s Path to the data directory. Default: %s\n", "-data-dir", get_data_directory().data());
            printf("%-15s UI scale in percent. Default: scaling of the display.\n", "-ui-scale");
            printf("%-15s Help attempt (shows this information).\n", "-help");
            params.requested_help_info = true;
        }
        else {
            params.input_file = argv[i];
        }
    }
    return params;
}

static void glfw_error_callback(int error, const char* description)
{
    fprintf(stderr, "GLFW error: %s\n", description);
}

static void glfw_key_callback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
    if (action == GLFW_PRESS) {
        if (key == GLFW_KEY_Q && mods == GLFW_MOD_CONTROL) {
            glfwSetWindowShouldClose(window, GLFW_TRUE);
        } else if (key == GLFW_KEY_F11 || key == GLFW_KEY_ENTER && mods == GLFW_MOD_ALT) {
            static int last_window_xpos, last_window_ypos;
            static int last_window_width, last_window_height;

            VK_CHECK(vkDeviceWaitIdle(vk.device));
            GLFWmonitor* monitor = glfwGetWindowMonitor(window);
            if (monitor == nullptr) {
                Window_State* window_state = (Window_State*)glfwGetWindowUserPointer(window);
                glfwGetWindowPos(window, &last_window_xpos, &last_window_ypos);
                last_window_width = window_state->width;
                last_window_height = window_state->height;

                monitor = glfwGetPrimaryMonitor();
                const GLFWvidmode* mode = glfwGetVideoMode(monitor);
                glfwSetWindowMonitor(window, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
            } else {
                glfwSetWindowMonitor(window, nullptr, last_window_xpos, last_window_ypos, last_window_width, last_window_height, 0);
            }
        }
    }
}

static void glfw_drop_callback(GLFWwindow* window, int path_count, const char** paths)
{
    Window_State* window_state = (Window_State*)glfwGetWindowUserPointer(window);
    const String path = paths[0];
    if (is_scene_file(path)) {
        window_state->yar->unload_project();
        window_state->yar->load_project(path);
    }
}

static void glfw_content_scale_callback(GLFWwindow* window, float xscale, float yscale)
{
    UI::set_dpi_scale(xscale);
}

static void check_if_swapchain_needs_something(Window_State& window_state)
{
    int width, height;
    glfwGetWindowSize(window_state.window, &width, &height);
    YAR& yar = *window_state.yar;

    bool recreate_swapchain = false;
    if (window_state.vsync != yar.vsync_enabled()) {
        window_state.vsync = yar.vsync_enabled();
        recreate_swapchain = true;
    } else if (window_state.width != width || window_state.height != height) {
        window_state.width = width;
        window_state.height = height;
        recreate_swapchain = true;
    }

    window_state.active = (width != 0 && height != 0);
    if (!window_state.active) {
        return; 
    }
    if (recreate_swapchain) {
        yar.recreate_swapchain();
    }
}

static void fit_window_size_to_monitor(int& width, int& height)
{
    GLFWmonitor* monitor = glfwGetPrimaryMonitor();
    const GLFWvidmode* mode = monitor ? glfwGetVideoMode(monitor) : nullptr;
    if (!mode) {
        return;
    }
    const float scale = min(mode->width * 0.75f / width, mode->height * 0.75f / height);
    if (scale < 1.f) {
        width = int(width * scale);
        height = int(height * scale);
    }
}

// Supported starting from Windows 11
static void set_caption_color(GLFWwindow* window)
{
#ifdef _WIN32
    const COLORREF caption_color = RGB(30, 42, 42);
    const COLORREF text_color = RGB(221, 232, 228);
    HWND hwnd = glfwGetWin32Window(window);
    DwmSetWindowAttribute(hwnd, DWMWA_CAPTION_COLOR, &caption_color, sizeof(caption_color));
    DwmSetWindowAttribute(hwnd, DWMWA_TEXT_COLOR, &text_color, sizeof(text_color));
#endif
}

static int run_realtime_renderer(const Command_Line_Params& params)
{
    glfwSetErrorCallback(glfw_error_callback);
    if (!glfwInit()) {
        error("glfwInit failed");
    }
    Window_State window_state;
    fit_window_size_to_monitor(window_state.width, window_state.height);

    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    window_state.window = glfwCreateWindow(window_state.width, window_state.height, "YAR", nullptr, nullptr);
    ASSERT(window_state.window != nullptr);
    set_caption_color(window_state.window);
    glfwSetKeyCallback(window_state.window, glfw_key_callback);
    glfwSetDropCallback(window_state.window, glfw_drop_callback);

    YAR yar{};
    yar.initialize(window_state.window, params.gpu_index);

    window_state.yar = &yar;
    window_state.active = true;
    window_state.vsync = yar.vsync_enabled();
    glfwSetWindowUserPointer(window_state.window, &window_state);

    if (params.ui_scale_percent > 0) {
        UI::set_dpi_scale(params.ui_scale_percent / 100.f);
    }
    else {
        float content_scale;
        glfwGetWindowContentScale(window_state.window, &content_scale, nullptr);
        UI::set_dpi_scale(content_scale);
        glfwSetWindowContentScaleCallback(window_state.window, glfw_content_scale_callback);
    }

    if (!params.input_file.empty()) {
        yar.load_project(params.input_file);
    }
    while (!glfwWindowShouldClose(window_state.window)) {
        if (window_state.active) {
            yar.run_frame();
        }
        glfwPollEvents();
        check_if_swapchain_needs_something(window_state);
    }
    yar.shutdown();
    glfwTerminate();
    return 0;
}

int main(int argc, char** argv)
{
    const Command_Line_Params command_line_params = parse_command_line(argc, argv);
    if (command_line_params.requested_help_info) {
        return 0;
    }
    run_realtime_renderer(command_line_params);
    return 0;
}
