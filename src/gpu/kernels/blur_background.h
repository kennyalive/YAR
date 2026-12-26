#pragma once

#include "../vk.h"

// Creates a small blurred copy of the rendered image.
// The interface shows it behind its panels
struct Blur_Background {
    VkPipeline pipeline;
    Vk_Image image;
    Vk_Image temp_image;

    void create(const Array<VkDescriptorSetAndBindingMappingEXT>& descriptor_mappings);
    void destroy();
    void dispatch(float deviation) const; // in pixels of the rendered image
};
