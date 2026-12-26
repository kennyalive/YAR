// Contains definitions that are shared between shader and cpp code.
// For shared structures this ensures that CPU and GPU sees the same memory layout.

#ifdef __cplusplus
    #pragma once
    #include "../lib/color.h"
    #include "../lib/geometry.h"
    #include "../lib/light.h"
    #include "../lib/material.h"
    #include "../lib/vector.h"
    #define SLANG_PUBLIC
    using uint = uint32_t;
    using uint2 = struct { uint x; uint y; };
#else
    module shared;
    public typealias ColorRGB = float3;
    public typealias Vector2 = float2;
    public typealias Vector3 = float3;
    public typealias Matrix3x4 = float3x4;
    #define SLANG_PUBLIC public
#endif

// Bindings configuration.
SLANG_PUBLIC static const int GLOBAL_SET = 0;
SLANG_PUBLIC static const int GLOBAL_BINDING_SAMPLED_IMAGES = 0;
SLANG_PUBLIC static const int GLOBAL_BINDING_STORAGE_IMAGES_RGBA_F16 = 1;
SLANG_PUBLIC static const int GLOBAL_BINDING_STORAGE_IMAGES_RGBA8 = 2;
SLANG_PUBLIC static const int GLOBAL_BINDING_SAMPLER = 3;

SLANG_PUBLIC static const int SCENE_BASE_SET = 1;
SLANG_PUBLIC static const int SCENE_BASE_BINDING_INSTANCE_INFO = 0;
SLANG_PUBLIC static const int SCENE_BASE_BINDING_MESH_INFO = 1;
SLANG_PUBLIC static const int SCENE_BASE_BINDING_MESH_VERTEX_DATA = 2;
SLANG_PUBLIC static const int SCENE_BASE_BINDING_MESH_INDEX_DATA = 3;
SLANG_PUBLIC static const int SCENE_BASE_BINDING_SCENE_INFO = 5;
SLANG_PUBLIC static const int SCENE_BASE_BINDING_ACCELERATOR = 6;

SLANG_PUBLIC static const int SCENE_MATERIAL_SET = 2;
SLANG_PUBLIC static const int SCENE_MATERIAL_BINDING_LAMBERTIAN = 0;

SLANG_PUBLIC static const int SCENE_LIGHT_SET = 3;
SLANG_PUBLIC static const int SCENE_LIGHT_BINDING_POINT = 0;
SLANG_PUBLIC static const int SCENE_LIGHT_BINDING_DIRECTIONAL = 1;
SLANG_PUBLIC static const int SCENE_LIGHT_BINDING_RECT = 2;

SLANG_PUBLIC static const int KERNEL_SET = 4;

// Default texture indices.
SLANG_PUBLIC static const int None_Texture_Index = 0;
SLANG_PUBLIC static const int First_Project_Image = 100;

//===========================================================
// Shared structures.
// C++ definitions are in the GPU_Types namespace.
//===========================================================
#ifdef __cplusplus
namespace GPU_Types {
#endif

//
// Main types
//
SLANG_PUBLIC struct Geometry_Handle {
    int type;
    SLANG_PUBLIC int index;
#ifdef __cplusplus
    void init(const ::Geometry_Handle& data) {
        type = static_cast<int>(data.type);
        index = data.index;
    }
#endif
};

SLANG_PUBLIC struct Material_Handle {
    SLANG_PUBLIC int type;
    SLANG_PUBLIC int index;
#ifdef __cplusplus
    void init(const ::Material_Handle& data) {
        type = static_cast<int>(data.type);
        index = data.index;
    }
#endif
};

struct Light_Handle {
    int type;
    int index;
#ifdef __cplusplus
    void init(const ::Light_Handle& data) {
        type = static_cast<int>(data.type);
        index = data.index;
    }
#endif
};

SLANG_PUBLIC struct Instance_Info {
    SLANG_PUBLIC Material_Handle material;
    SLANG_PUBLIC Geometry_Handle geometry;

    SLANG_PUBLIC int area_light_index; // -1 if not an area light
    float pad0;
    float pad1;
    float pad2;
   
    Matrix3x4 object_to_world_transform;
};

//
// Per-frame parameters
//
SLANG_PUBLIC struct Frame_Params
{
    SLANG_PUBLIC uint frame_index;
    SLANG_PUBLIC uint swapchain_image_index;
    SLANG_PUBLIC uint2 pad;

    SLANG_PUBLIC Matrix3x4 camera_to_world;

    SLANG_PUBLIC uint2 viewport_size;
    SLANG_PUBLIC float tan_fovy_over_2;
    SLANG_PUBLIC uint z_is_up;

    // Ensure frame params occupy [0..128) range.
    // Shader custom range is [128..256).
    uint reserved[12]; 
};

//
// Global scene information
//
SLANG_PUBLIC struct Scene_Info
{
    SLANG_PUBLIC uint point_light_count;
    SLANG_PUBLIC uint directional_light_count;
    SLANG_PUBLIC uint rect_light_count;
};

//
// Geometry
//
SLANG_PUBLIC struct Mesh_Info
{
    SLANG_PUBLIC uint first_vertex;
    SLANG_PUBLIC uint first_index;
};

//
// Materials
//
SLANG_PUBLIC struct Lambertian_Material {
    SLANG_PUBLIC float r, g, b; // albedo in [0, 1] range
    SLANG_PUBLIC int albedo_texture_index;
    SLANG_PUBLIC float u_scale;
    SLANG_PUBLIC float v_scale;
};

//
// Lights
//
SLANG_PUBLIC struct Point_Light {
    SLANG_PUBLIC Vector3 position;
    float pad0;
    SLANG_PUBLIC ColorRGB intensity;
    float pad1;

#ifdef __cplusplus
    void init(const ::Point_Light &data) {
        position = data.position;
        pad0 = 0.f;

        intensity = data.intensity;
        pad1 = 0.f;
    }
#endif
};

SLANG_PUBLIC struct Directional_Light {
    SLANG_PUBLIC Vector3 direction;
    float pad0;
    SLANG_PUBLIC ColorRGB irradiance;
    float pad1;

#ifdef __cplusplus
    void init(const ::Directional_Light &data) {
        direction = data.direction;
        pad0 = 0.f;
        irradiance = data.irradiance;
        pad1 = 0.f;
    }
#endif
};

SLANG_PUBLIC struct Rect_Light {
    SLANG_PUBLIC Matrix3x4 light_to_world_transform;

    SLANG_PUBLIC ColorRGB emitted_radiance;
    float pad0;

    SLANG_PUBLIC Vector2 size;
    SLANG_PUBLIC float area;
    SLANG_PUBLIC int shadow_ray_count;

#ifdef __cplusplus
    void init(const ::Diffuse_Rectangular_Light &data) {
        light_to_world_transform = data.light_to_world_transform;

        emitted_radiance = data.emitted_radiance;
        pad0 = 0.f;

        size = data.size;
        area = data.size.x * data.size.y;
        shadow_ray_count = data.sample_count;
    }
#endif
};

//
// Kernel specific parameters
//
SLANG_PUBLIC struct Apply_Tonemap_Params
{
    SLANG_PUBLIC uint output_image_index;
    SLANG_PUBLIC uint tonemap_index;
};

SLANG_PUBLIC struct Copy_To_Swapchain_Params
{
    SLANG_PUBLIC uint tonemap_index;
    SLANG_PUBLIC uint swapchain_first_image_index;
};

SLANG_PUBLIC struct Blur_Background_Params
{
    SLANG_PUBLIC uint2 size;
    SLANG_PUBLIC uint2 direction; // zero for the pass that shrinks the image
    SLANG_PUBLIC uint source_index;
    SLANG_PUBLIC uint target_index;
    SLANG_PUBLIC float deviation; // in pixels of the small image
};

SLANG_PUBLIC struct Path_Tracing_Params
{
    SLANG_PUBLIC uint output_image_index;
    SLANG_PUBLIC uint accumulation_index;
};

SLANG_PUBLIC struct Direct_Lighting_Params
{
    SLANG_PUBLIC uint output_image_index;
};

#ifdef __cplusplus
} // namespace GPU_Types
#endif
