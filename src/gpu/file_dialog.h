#pragma once

struct GLFWwindow;
struct String;

// Shows the system dialog that asks for a scene file.
// Returns false if the user chose no file
bool show_open_scene_dialog(GLFWwindow* window, String& path);
