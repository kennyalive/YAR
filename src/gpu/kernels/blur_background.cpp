#include "lib/common.h"
#include "blur_background.h"
#include "../descriptor_heap_layout.h"

#include "shaders/shared.slang"

// The blur hides the low resolution, so the size does not depend on the window
static const uint32_t image_width = 192;
static const uint32_t image_height = 108;

static Vk_Image create_background_image(const char* name)
{
    Vk_Image image = vk_create_image(image_width, image_height, VK_FORMAT_R16G16B16A16_SFLOAT,
        VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, name);

    vk_execute(vk.command_pools[0], vk.queue, [&image](VkCommandBuffer command_buffer) {
        vk_cmd_image_barrier(command_buffer, image.handle,
            VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, 0, VK_IMAGE_LAYOUT_UNDEFINED,
            VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, 0, VK_IMAGE_LAYOUT_GENERAL);
        });
    return image;
}

void Blur_Background::create(const Array<VkDescriptorSetAndBindingMappingEXT>& descriptor_mappings)
{
    Vk_Shader_Module shader(load_spirv("blur_background"));
    pipeline = vk_create_compute_pipeline(shader.handle, descriptor_mappings, "blur_background_pipeline");
    image = create_background_image("background_image");
    temp_image = create_background_image("background_temp_image");
}

void Blur_Background::destroy()
{
    vkDestroyPipeline(vk.device, pipeline, nullptr);
    image.destroy();
    temp_image.destroy();
}

static void dispatch_pass(uint32_t source_index, uint32_t target_index, uint2 direction, float deviation)
{
    const uint32_t group_size = 8; // according to shader
    const uint32_t group_count_x = (image_width + group_size - 1) / group_size;
    const uint32_t group_count_y = (image_height + group_size - 1) / group_size;

    GPU_Types::Blur_Background_Params params{};
    params.size = { image_width, image_height };
    params.direction = direction;
    params.source_index = source_index;
    params.target_index = target_index;
    params.deviation = deviation;

    VkPushDataInfoEXT push_data_info{ VK_STRUCTURE_TYPE_PUSH_DATA_INFO_EXT };
    push_data_info.offset = sizeof(GPU_Types::Frame_Params);
    push_data_info.data.address = &params;
    push_data_info.data.size = sizeof(params);
    vkCmdPushDataEXT(vk.command_buffer, &push_data_info);

    vkCmdDispatch(vk.command_buffer, group_count_x, group_count_y, 1);
}

static void sync_access(VkImage image, VkPipelineStageFlags2 src_stage, VkAccessFlags2 src_access,
    VkPipelineStageFlags2 dst_stage, VkAccessFlags2 dst_access)
{
    vk_cmd_image_barrier(vk.command_buffer, image,
        src_stage, src_access, VK_IMAGE_LAYOUT_GENERAL,
        dst_stage, dst_access, VK_IMAGE_LAYOUT_GENERAL);
}

void Blur_Background::dispatch(float deviation) const
{
    const VkPipelineStageFlags2 compute = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    const VkPipelineStageFlags2 fragment = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    const VkAccessFlags2 read = VK_ACCESS_SHADER_READ_BIT;
    const VkAccessFlags2 write = VK_ACCESS_SHADER_WRITE_BIT;

    const uint32_t swapchain_image_index = uint32_t(Image_Descriptor_Index::swapchain_first_image) + vk.swapchain_image_index;
    const uint32_t image_index = uint32_t(Image_Descriptor_Index::background);
    const uint32_t temp_image_index = uint32_t(Image_Descriptor_Index::background_temp);
    const float deviation_x = deviation * float(image_width) / float(vk.surface_size.width);
    const float deviation_y = deviation * float(image_height) / float(vk.surface_size.height);

    vkCmdBindPipeline(vk.command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);

    // Shrink
    sync_access(vk.swapchain_info.images[vk.swapchain_image_index], compute, write, compute, read);
    sync_access(image.handle, fragment, 0, compute, write); // the previous frame can still read the image
    dispatch_pass(swapchain_image_index, image_index, { 0, 0 }, 0.f);

    // Blur
    sync_access(image.handle, compute, write, compute, read);
    dispatch_pass(image_index, temp_image_index, { 1, 0 }, deviation_x);
    sync_access(temp_image.handle, compute, write, compute, read);
    dispatch_pass(temp_image_index, image_index, { 0, 1 }, deviation_y);

    sync_access(image.handle, compute, write, fragment, read);
}
