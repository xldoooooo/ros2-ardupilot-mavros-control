// Linux-only boundary between UE's Vulkan RHI and the locally built CUDA/NVENC library.
// Include the host's Vulkan declarations first. No allocator or C++ runtime crosses this ABI.
#pragma once
#include <stdint.h>

struct FFarmNvencApi
{
    // Reserve at most eight in-flight copies per lens. A slot is reusable after Encode returns.
    static constexpr int Slots = 8;
    void* (*Open)(VkPhysicalDevice, VkDevice, uint32_t GraphicsFamily, int Width, int Height, int Fps, int Bitrate);
    void (*Close)(void* Lens);
    // Source is BGRA8 in TRANSFER_SRC_OPTIMAL on the graphics queue.
    bool (*Copy)(void* Lens, int Slot, VkCommandBuffer Cmd, VkImage Source);
    // Call in exposure order, after the copy fence. Gray and Bgra are optional caller-owned
    // host buffers. Packet remains valid until the next Encode on this lens.
    bool (*Encode)(void* Lens, int Slot, bool Record, bool First, uint8_t* Gray, uint8_t* Bgra,
                   const uint8_t** Packet, int* Bytes, bool* Keyframe);
    const char* (*Error)();
};

extern "C" const FFarmNvencApi* FarmNvencV1();
