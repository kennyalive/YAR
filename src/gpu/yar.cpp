#include <math.h>
#include "lib/common.h"
#include "lib/minilib.h"
#include "yar.h"

#include "file_dialog.h"
#include "shaders/shared.slang"
#include "vk.h"

#include "lib/matrix.h"
#include "lib/scene_loader.h"
#include "ref/reference_renderer.h"
#include "ref/scene_context.h"

#include "glfw/glfw3.h"
#include "imgui/imgui.h"
#include "imgui/imgui_impl_vulkan.h"

void YAR::initialize(GLFWwindow* window, int gpu_index) {
    this->window = window;

    const char* instance_extensions[] = {
        VK_KHR_SURFACE_EXTENSION_NAME,
#ifdef VK_USE_PLATFORM_WIN32_KHR
        VK_KHR_WIN32_SURFACE_EXTENSION_NAME,
#endif
        VK_EXT_DEBUG_UTILS_EXTENSION_NAME
    };
    const char* device_extensions[] = {
        VK_KHR_SWAPCHAIN_EXTENSION_NAME,
        VK_EXT_ROBUSTNESS_2_EXTENSION_NAME, // nullDescriptor feature
        VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME, // imgui v1.90.6 WIP uses extension endpoints instead of core
        VK_EXT_DESCRIPTOR_HEAP_EXTENSION_NAME,
        VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME,
        VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME, // required by VK_KHR_acceleration_structure
        VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME,
    };
    // use non-srgb formats for swapchain images, so we can render to swapchain from compute,
    // also it means we should do srgb encoding manually.
    const VkFormat surface_formats[] = { VK_FORMAT_R8G8B8A8_UNORM };

    // Specify required features.
    VkPhysicalDeviceFeatures2 features2{ VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2 };
    Vk_PNexer pnexer(features2);

    VkPhysicalDeviceBufferDeviceAddressFeatures buffer_device_address_features{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_BUFFER_DEVICE_ADDRESS_FEATURES };
    buffer_device_address_features.bufferDeviceAddress = VK_TRUE;
    pnexer.next(buffer_device_address_features);

    VkPhysicalDeviceDescriptorHeapFeaturesEXT descriptor_heap_features{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DESCRIPTOR_HEAP_FEATURES_EXT };
    descriptor_heap_features.descriptorHeap = VK_TRUE;
    pnexer.next(descriptor_heap_features);

    VkPhysicalDeviceDescriptorIndexingFeatures descriptor_indexing_features{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DESCRIPTOR_INDEXING_FEATURES };
    descriptor_indexing_features.runtimeDescriptorArray = VK_TRUE;
    pnexer.next(descriptor_indexing_features);

    VkPhysicalDeviceSynchronization2Features synchronization2_features{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SYNCHRONIZATION_2_FEATURES };
    synchronization2_features.synchronization2 = VK_TRUE;
    pnexer.next(synchronization2_features);

    VkPhysicalDeviceDynamicRenderingFeatures dynamic_rendering_features{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DYNAMIC_RENDERING_FEATURES };
    dynamic_rendering_features.dynamicRendering = VK_TRUE;
    pnexer.next(dynamic_rendering_features);

    VkPhysicalDeviceAccelerationStructureFeaturesKHR acceleration_structure_features{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR };
    acceleration_structure_features.accelerationStructure = VK_TRUE;
    pnexer.next(acceleration_structure_features);

    VkPhysicalDeviceRayTracingPipelineFeaturesKHR ray_tracing_pipeline_features{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_PIPELINE_FEATURES_KHR };
    ray_tracing_pipeline_features.rayTracingPipeline = VK_TRUE;
    pnexer.next(ray_tracing_pipeline_features);

    VkPhysicalDeviceRobustness2FeaturesEXT robustness2_features{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ROBUSTNESS_2_FEATURES_EXT };
    robustness2_features.nullDescriptor = VK_TRUE;
    pnexer.next(robustness2_features);

    Vk_Init_Params vk_init_params;
    vk_init_params.error_reporter = &error;
    vk_init_params.physical_device_index = gpu_index;
    vk_init_params.vsync = vsync;
    vk_init_params.instance_extensions = instance_extensions;
    vk_init_params.device_extensions = device_extensions;
    vk_init_params.device_create_info_pnext = (const VkBaseInStructure*)&features2;
    vk_init_params.supported_surface_formats = surface_formats;
    vk_init_params.surface_usage_flags = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
    vk_initialize(window, vk_init_params);

    // Device properties.
    {
        VkPhysicalDeviceProperties2 physical_device_properties { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2 };
        vkGetPhysicalDeviceProperties2(vk.physical_device, &physical_device_properties);

        printf("Device: %s\n", physical_device_properties.properties.deviceName);
        printf("Vulkan API version: %d.%d.%d\n",
            VK_VERSION_MAJOR(physical_device_properties.properties.apiVersion),
            VK_VERSION_MINOR(physical_device_properties.properties.apiVersion),
            VK_VERSION_PATCH(physical_device_properties.properties.apiVersion)
        );

        printf("\n");
        printf("VkPhysicalDeviceRayTracingPipelinePropertiesKHR:\n");
        printf("  shaderGroupHandleSize = %u\n", vk.ray_tracing_pipeline_properties.shaderGroupHandleSize);
        printf("  maxRayRecursionDepth = %u\n", vk.ray_tracing_pipeline_properties.maxRayRecursionDepth);
        printf("  maxShaderGroupStride = %u\n", vk.ray_tracing_pipeline_properties.maxShaderGroupStride);
        printf("  shaderGroupBaseAlignment = %u\n", vk.ray_tracing_pipeline_properties.shaderGroupBaseAlignment);
        printf("  maxRayDispatchInvocationCount = %u\n", vk.ray_tracing_pipeline_properties.maxRayDispatchInvocationCount);
        printf("  shaderGroupHandleAlignment = %u\n", vk.ray_tracing_pipeline_properties.shaderGroupHandleAlignment);
        printf("  maxRayHitAttributeSize = %u\n", vk.ray_tracing_pipeline_properties.maxRayHitAttributeSize);
    }

    uint8_t red[4] = { 255, 0, 0, 255 };
    none_texture = vk_create_texture(1, 1, VK_FORMAT_R8G8B8A8_UNORM, false, red, 4, "none_texture_1x1");

    descriptor_heap_layout.initialize();
    const uint32_t descriptor_data_size = descriptor_heap_layout.get_total_descriptor_data_size(0);
    descriptor_heap.create(descriptor_data_size);

    const Array<VkDescriptorSetAndBindingMappingEXT> descriptor_mappings = descriptor_heap_layout.get_descriptor_mappings();

    kernels.create_kernels(descriptor_heap_layout);
    path_tracing_renderer.initialize(descriptor_mappings, time_keeper);
    direct_lighting_renderer.initialize(descriptor_mappings, time_keeper);

    write_common_descriptors();
    create_resolution_dependent_resources();

    UI_Init_Params ui_init_params;
    ui_init_params.vsync = &vsync;
    ui_init_params.active_renderer = &active_renderer;
    ui_init_params.background = &kernels.blur_background.image;
    ui.initialize(window, ui_init_params);

    timer_frame = time_keeper.allocate_timer("Frame");
    timer_ui = time_keeper.allocate_timer("UI");
    time_keeper.initialize_timers();
    ui.frame_time_scope = timer_frame;
}

void YAR::shutdown() {
    thread_join(reference_renderer_thread);
    VK_CHECK(vkDeviceWaitIdle(vk.device));

    ui.shutdown();

    descriptor_heap.destroy();
    kernels.destroy_kernels();

    destroy_resolution_dependent_resources();

    path_tracing_renderer.destroy();
    direct_lighting_renderer.destroy();

    if (gpu_scene.loaded) {
        gpu_scene.destroy();
    }
    none_texture.destroy();
    vk_shutdown();
}

void YAR::recreate_swapchain()
{
    VK_CHECK(vkDeviceWaitIdle(vk.device));

    const VkExtent2D previous_size = vk.surface_size;
    vk_destroy_swapchain();
    vk_create_swapchain(vsync);

    if (vk.surface_size.width != previous_size.width || vk.surface_size.height != previous_size.height) {
        destroy_resolution_dependent_resources();
        create_resolution_dependent_resources();
    }
    else {
        write_resolution_dependent_descriptors();
    }
}

void YAR::create_resolution_dependent_resources()
{
    path_tracing_renderer.create_resolution_dependent_resources();
    path_tracing_renderer.activate();

    direct_lighting_renderer.create_resolution_dependent_resources();

    write_resolution_dependent_descriptors();
}

void YAR::destroy_resolution_dependent_resources()
{
    path_tracing_renderer.destroy_resolution_dependent_resources();
    direct_lighting_renderer.destroy_resolution_dependent_resources();
}

void YAR::write_resolution_dependent_descriptors()
{
    uint32_t swapchain_image_offset = descriptor_heap_layout.get_image_descriptor_offset(Image_Descriptor_Index::swapchain_first_image);
    if (vk.swapchain_info.images.size() > max_swapchain_image_descriptors) {
        error("Too many swapchain images (%u), max_swapchain_image_descriptors = %u\n",
            (uint32_t)vk.swapchain_info.images.size(), max_swapchain_image_descriptors);
    }
    for (size_t i = 0; i < vk.swapchain_info.images.size(); i++) {
        descriptor_heap.write_image_descriptor(vk.swapchain_info.images[i], vk.surface_format.format,
            VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, swapchain_image_offset);
        swapchain_image_offset += vk_image_descriptor_size();
    }
    for (size_t i = vk.swapchain_info.images.size(); i < max_swapchain_image_descriptors; i++) {
        descriptor_heap.write_null_image_descriptor(VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, swapchain_image_offset);
        swapchain_image_offset += vk_image_descriptor_size();
    }
    path_tracing_renderer.write_resolution_dependent_descriptors(descriptor_heap, descriptor_heap_layout);
    direct_lighting_renderer.write_resolution_dependent_descriptors(descriptor_heap, descriptor_heap_layout);
}

void YAR::write_common_descriptors()
{
    uint32_t none_image_offset = descriptor_heap_layout.get_image_descriptor_offset(Image_Descriptor_Index::none);
    descriptor_heap.write_image_descriptor(none_texture.handle, none_texture.format, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, none_image_offset);

    const Vk_Image& background = kernels.blur_background.image;
    const uint32_t background_offset = descriptor_heap_layout.get_image_descriptor_offset(Image_Descriptor_Index::background);
    descriptor_heap.write_image_descriptor(background.handle, background.format, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, background_offset);

    const Vk_Image& background_temp = kernels.blur_background.temp_image;
    const uint32_t background_temp_offset = descriptor_heap_layout.get_image_descriptor_offset(Image_Descriptor_Index::background_temp);
    descriptor_heap.write_image_descriptor(background_temp.handle, background_temp.format, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, background_temp_offset);

    VkSamplerCreateInfo sampler_create_info{ VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO };
    descriptor_heap.write_sampler_descriptor(sampler_create_info, descriptor_heap_layout.image_sampler);
}

static void set_window_title(GLFWwindow* window, String_View project_path)
{
    if (project_path.size == 0) {
        glfwSetWindowTitle(window, "YAR");
        return;
    }
    // Scene files are often named just "scene", add the parent directory in this case
    String_View name = path_filename(project_path);
    if (string_equals_ignore_case(path_stem(project_path), "scene")) {
        const size_t name_offset = path_parent(path_parent(project_path)).size;
        name = {project_path.data + name_offset, project_path.size - name_offset};
    }
    glfwSetWindowTitle(window, string_concat("YAR - ", name).data());
}

// Returns the name that the interface shows for the project
static String_View get_project_name(String_View project_path)
{
    // Sketchfab and Bitterli scenes are all named "scene", use the name of the directory in this case
    String_View name = path_stem(project_path);
    if (string_equals_ignore_case(name, "scene")) {
        String_View directory = path_parent(project_path);
        if (directory.size > 0) {
            directory.size--; // drop the trailing separator
        }
        const String_View directory_name = path_filename(directory);
        if (directory_name.size > 0) {
            name = directory_name;
        }
    }
    return name;
}

void YAR::activate_renderer()
{
    if (active_renderer == 0) {
        path_tracing_renderer.activate();
    }
    else if (active_renderer == 1) {
        direct_lighting_renderer.activate();
    }
}

void YAR::load_project(const String& input_file)
{
    ASSERT(scene.type == Scene_Type::none);
    VK_CHECK(vkDeviceWaitIdle(vk.device));

    scene = load_scene(input_file);
    gpu_scene.load(scene);

    const uint32_t descriptor_data_size = descriptor_heap_layout.get_total_descriptor_data_size(uint32_t(gpu_scene.images.size()));
    if (descriptor_data_size > descriptor_heap.resource_reserved_region_offset) {
        descriptor_heap.destroy();
        descriptor_heap.create(descriptor_data_size);
        write_common_descriptors();
        write_resolution_dependent_descriptors();
    }
    gpu_scene.write_descriptors(descriptor_heap, descriptor_heap_layout);

    vk_execute(vk.command_pools[0], vk.queue, [this](VkCommandBuffer command_buffer) {
        descriptor_heap.bind(command_buffer);
        kernels.patch_materials.dispatch(command_buffer);
    });

    flying_camera.initialize(scene.view_points[0], scene.z_is_up);
    ui.scene_loaded = true;
    ui.project_name = get_project_name(input_file);
    set_window_title(window, input_file);

    activate_renderer();
}

void YAR::unload_project()
{
    if (scene.type == Scene_Type::none) {
        return;
    }

    thread_join(reference_renderer_thread);
    VK_CHECK(vkDeviceWaitIdle(vk.device));

    gpu_scene.clear_descriptors(descriptor_heap, descriptor_heap_layout);
    gpu_scene.destroy();
    scene = Scene{};
    flying_camera = Flying_Camera{};
    ui.scene_loaded = false;
    ui.project_name = String{};
    set_window_title(window, "");
}

void YAR::run_frame()
{
    ui.reference_renderer_running = reference_renderer_running.load();
    if (!ui.reference_renderer_running) {
        thread_join(reference_renderer_thread);
    }

    if (!gpu_scene.loaded) {
        timer_frame->nested_timers = {timer_ui};
        ui.accumulated_spp = 0;
    }
    else if (active_renderer == 0) {
        timer_frame->nested_timers = {
            path_tracing_renderer.timer_draw,
            path_tracing_renderer.timer_tonemap,
            path_tracing_renderer.timer_compute_copy,
            timer_ui
        };
        ui.accumulated_spp = path_tracing_renderer.accumulation_index;
    }
    else if (active_renderer == 1) {
        timer_frame->nested_timers = {
            direct_lighting_renderer.timer_draw,
            direct_lighting_renderer.timer_tonemap,
            direct_lighting_renderer.timer_compute_copy,
            timer_ui
        };
        ui.accumulated_spp = 1;
    }

    ui.run_imgui();

    if (last_frame_time == 0.0) { // initialize
        last_frame_time = glfwGetTime();
    }
    double current_time = glfwGetTime();
    double dt = current_time - last_frame_time;
    last_frame_time = current_time;

    if (flying_camera.update(dt)) {
        path_tracing_renderer.on_camera_changed();
    }

    if (ui.param_changed(&active_renderer)) {
        activate_renderer();
    }
    if (ui.param_changed(&vsync)) {
        recreate_swapchain();
    }
    if (ui.requests.restart_accumulation) {
        path_tracing_renderer.accumulation_index = 0;
    }
    if (ui.requests.render_reference) {
        start_reference_renderer();
    }
    if (ui.requests.open_project) {
        String path;
        if (show_open_scene_dialog(window, path) && is_scene_file(path)) {
            unload_project();
            load_project(path);
        }
    }
    if (ui.requests.unload_project) {
        unload_project();
    }
    if (ui.requests.write_camera_file) {
        write_camera_file();
    }
    if (ui.requests.quit) {
        glfwSetWindowShouldClose(window, GLFW_TRUE);
    }
    draw_frame();
    frame_index++;

    // Nothing can be drawn after this until the swapchain gets the new size
    if (ui.requests.toggle_full_screen) {
        toggle_full_screen();
    }
}

void YAR::draw_frame() {
    // With vsync, two frames in flight can start in pairs, so the frame time
    // alternates between short and long. Submit one frame at a time instead
    if (vsync) {
        vk_wait_for_submitted_frames();
    }
    vk_begin_frame();
    time_keeper.retrieve_query_results(); // get timestamp values from the previous frame
    timer_frame->start();
    descriptor_heap.bind(vk.command_buffer);

    // Set per-frame parameters
    static_assert(sizeof(GPU_Types::Frame_Params) == 128); // Vulkan guarantees 256 min limit
    GPU_Types::Frame_Params frame_params{};
    frame_params.frame_index = frame_index;
    frame_params.swapchain_image_index = vk.swapchain_image_index;
    frame_params.camera_to_world = flying_camera.get_camera_pose();
    frame_params.viewport_size = { vk.surface_size.width, vk.surface_size.height };
    frame_params.tan_fovy_over_2 = tanf(radians(scene.camera_fov_y / 2.f));
    frame_params.z_is_up = uint32_t(scene.z_is_up);

    VkPushDataInfoEXT push_data_info{ VK_STRUCTURE_TYPE_PUSH_DATA_INFO_EXT };
    push_data_info.offset = 0;
    push_data_info.data.address = &frame_params;
    push_data_info.data.size = sizeof(frame_params);
    vkCmdPushDataEXT(vk.command_buffer, &push_data_info);

    vk_cmd_image_barrier(vk.command_buffer, vk.swapchain_info.images[vk.swapchain_image_index],
        VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, 0, VK_IMAGE_LAYOUT_UNDEFINED,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT, VK_IMAGE_LAYOUT_GENERAL);

    if (gpu_scene.loaded) {
        if (active_renderer == 0) {
            path_tracing_renderer.render(kernels);
        }
        else if (active_renderer == 1) {
            direct_lighting_renderer.render(kernels);
        }
    }

    draw_imgui();

    vk_cmd_image_barrier(vk.command_buffer, vk.swapchain_info.images[vk.swapchain_image_index],
        VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
        VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR);

    timer_frame->stop();
    vk_end_frame();
}

void YAR::draw_imgui()
{
    VK_TIME_SCOPE(timer_ui);

    ImGui::Render();

    if (gpu_scene.loaded && ui.background_blur > 0.f) {
        kernels.blur_background.dispatch(ui.background_blur);
    }

    vk_cmd_image_barrier(vk.command_buffer, vk.swapchain_info.images[vk.swapchain_image_index],
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT, VK_IMAGE_LAYOUT_GENERAL,
        VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);

    VkRenderingAttachmentInfo color_attachment{ VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO };
    color_attachment.imageView = vk.swapchain_info.image_views[vk.swapchain_image_index];
    color_attachment.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    if (scene.type == Scene_Type::none) {
        // Clear background if not project is loaded
        color_attachment.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        color_attachment.clearValue.color.float32[3] = 1.0; // (0, 0, 0, 1)
    }
    else {
        color_attachment.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    }
    color_attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;

    VkRenderingInfo rendering_info{ VK_STRUCTURE_TYPE_RENDERING_INFO };
    rendering_info.renderArea.extent = vk.surface_size;
    rendering_info.layerCount = 1;
    rendering_info.colorAttachmentCount = 1;
    rendering_info.pColorAttachments = &color_attachment;

    vkCmdBeginRendering(vk.command_buffer, &rendering_info);
    ImGui_ImplVulkan_RenderDrawData(ImGui::GetDrawData(), vk.command_buffer);
    vkCmdEndRendering(vk.command_buffer);
}

void YAR::toggle_full_screen()
{
    static int last_window_xpos, last_window_ypos;
    static int last_window_width, last_window_height;

    VK_CHECK(vkDeviceWaitIdle(vk.device));
    if (glfwGetWindowMonitor(window) == nullptr) {
        glfwGetWindowPos(window, &last_window_xpos, &last_window_ypos);
        glfwGetWindowSize(window, &last_window_width, &last_window_height);

        GLFWmonitor* monitor = glfwGetPrimaryMonitor();
        const GLFWvidmode* mode = glfwGetVideoMode(monitor);
        glfwSetWindowMonitor(window, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
    }
    else {
        glfwSetWindowMonitor(window, nullptr, last_window_xpos, last_window_ypos, last_window_width, last_window_height, 0);
    }
}

void YAR::write_camera_file()
{
    Matrix3x4 camera_pose = flying_camera.get_camera_pose();
    Scoped_File f = fs_open("camera.txt", "w");
    if (!f) {
        error("Failed to open camera.txt");
    }

    for (int i = 0; i < 3; i++) {
        fprintf(f, "%f, %f, %f, %f,\n", camera_pose.a[i][0], camera_pose.a[i][1], camera_pose.a[i][2], camera_pose.a[i][3]);
    }
    fprintf(f, "\n");

    Vector3 from, to, up;
    get_pbrt_lookat_from_camera_pose(camera_pose, scene.z_is_up, from, to, up);
    fprintf(f, "pbrt: LookAt %f %f %f  %f %f %f  %f %f %f\n",
        from.x, from.y, from.z, to.x, to.y, to.z, up.x, up.y, up.z);
}

void YAR::start_reference_renderer()
{
    ASSERT(scene.type != Scene_Type::none);
    ASSERT(!reference_renderer_thread.handle);

    reference_renderer_config.thread_count = ui.ref_thread_count;

    Raytracer_Config raytracer_config = scene.raytracer_config;
    int k = (int)ceil(sqrt(double(ui.ref_spp)));
    raytracer_config.x_pixel_sample_count = k;
    raytracer_config.y_pixel_sample_count = k;

    reference_renderer_overrides.raytracer_config = raytracer_config;
    reference_renderer_overrides.camera_pose = flying_camera.get_camera_pose();

    // Launch rendering thread
    reference_renderer_running.store(true);
    reference_renderer_thread = thread_start([](void* data) {
        static_cast<YAR*>(data)->thread_run_reference_renderer();
    }, this);
}

void YAR::thread_run_reference_renderer()
{
    // Init scene context
    Scene_Context scene_ctx;
    init_scene_context(scene_ctx, scene, reference_renderer_config, reference_renderer_overrides);

    // Render
    double variance_estimate = 0.0;
    float render_time = 0.f;
    Image image = render_scene(scene_ctx, &variance_estimate, &render_time);

    // Save results
    EXR_Write_Params write_params;
    const String image_filename = "image.exr";
    if (!write_openexr_image(image_filename, image, write_params)) {
        printf("Failed to save rendered image: %s\n", image_filename.data());
    }
    else {
        printf("Saved output image to %s\n\n", image_filename.data());
    }
    reference_renderer_running.store(false);
}
