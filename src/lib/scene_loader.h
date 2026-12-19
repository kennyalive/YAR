#pragma once

#include "scene.h"

struct String;

// Tells whether the file has the extension of a supported format
bool is_scene_file(const String& input_file);

// Supported file formats: pbrt, gltf, glb
Scene load_scene(const String& input_file);

// Scene loader utilities
int add_scene_texture(const Texture_Descriptor& texture_desc, Scene* scene);
int add_scene_texture(const String& file_name, Scene* scene);
int add_scene_material_parameter(const Parameter& parameter, Scene* scene);
