#include "file_dialog.h"

#include "lib/minilib.h"

#include "glfw/glfw3.h"

#ifdef _WIN32
#define GLFW_EXPOSE_NATIVE_WIN32
#define WIN32_LEAN_AND_MEAN
#include "glfw/glfw3native.h"
#include <commdlg.h>
#endif

bool show_open_scene_dialog(GLFWwindow* window, String& path)
{
#ifdef _WIN32
    wchar_t wide_path[1024] = {};

    OPENFILENAMEW dialog{};
    dialog.lStructSize = sizeof(dialog);
    dialog.hwndOwner = glfwGetWin32Window(window);
    dialog.lpstrFilter = L"Scenes (*.pbrt, *.gltf, *.glb)\0*.pbrt;*.gltf;*.glb\0";
    dialog.lpstrFile = wide_path;
    dialog.nMaxFile = DWORD(array_size(wide_path));
    // The dialog changes the current directory unless told to keep it
    dialog.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (!GetOpenFileNameW(&dialog)) {
        return false;
    }

    // A UTF-16 unit takes at most three bytes in UTF-8
    char utf8_path[3 * array_size(wide_path)];
    if (!WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wide_path, -1, utf8_path, sizeof(utf8_path), nullptr, nullptr)) {
        return false;
    }
    path = utf8_path;
    return true;
#else
    return false;
#endif
}
