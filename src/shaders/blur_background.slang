import shared;
import resources;

struct Push_Data
{
    Frame_Params frame;
    Blur_Background_Params local;
}
[[vk::push_constant]]
Push_Data data;

// Returns the average color of the pixels covered by the texel
float3 shrink(uint2 id)
{
    const uint2 first = id * data.frame.viewport_size / data.local.size;
    const uint2 last = max((id + 1) * data.frame.viewport_size / data.local.size, first + 1);
    const uint2 count = (last - first + 1) / 2; // every second pixel is enough

    float3 sum = 0.0;
    for (uint y = 0; y < count.y; y++) {
        for (uint x = 0; x < count.x; x++) {
            sum += storage_images_rgba8[data.local.source_index][first + 2 * uint2(x, y)].rgb;
        }
    }
    const float3 color = sum / (count.x * count.y);

    // Increase the saturation, a blurred image looks pale
    const float luminance = dot(color, float3(0.2126, 0.7152, 0.0722));
    return lerp(float3(luminance), color, 1.4);
}

float3 blur(uint2 id)
{
    const float deviation = data.local.deviation;
    const int radius = int(ceil(3.0 * deviation));
    const float exponent_scale = -0.5 / (deviation * deviation);

    float3 sum = 0.0;
    float weight_sum = 0.0;
    for (int i = -radius; i <= radius; i++) {
        const int2 pos = clamp(int2(id) + i * int2(data.local.direction), 0, int2(data.local.size) - 1);
        const float weight = exp(exponent_scale * i * i);
        sum += weight * storage_images_rgba_f16[data.local.source_index][pos].rgb;
        weight_sum += weight;
    }
    return sum / weight_sum;
}

[numthreads(8, 8, 1)]
void main(uint2 id: SV_DispatchThreadID)
{
    if (all(id < data.local.size)) {
        const float3 color = all(data.local.direction == 0) ? shrink(id) : blur(id);
        storage_images_rgba_f16[data.local.target_index][id] = float4(color, 1.0);
    }
}
