// Exercise the Linux Vulkan copy / CUDA / NVENC boundary without loading Unreal.
// Keep the raw downloads here. Only small, framed Annex B packets go to Python.
#include <vulkan/vulkan.h>
#include "FarmNvencApi.h"

#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr int Width = 1920, Tile = 64;
constexpr int Burst = 6;  // Six navigation copies and three per side share a fence.
constexpr int Restart = 48;  // Request an IDR away from either one-second GOP boundary.
static_assert(Burst <= FFarmNvencApi::Slots);
using Bgra = std::array<uint8_t, 4>;
constexpr Bgra Colors[] = {{0, 0, 255, 255}, {0, 255, 0, 255}, {255, 0, 0, 255},
                           {0, 255, 255, 255}, {255, 255, 255, 255}};

#define VK_TRY(call) do { VkResult r = (call); if (r != VK_SUCCESS) \
    throw std::runtime_error(std::string(#call) + " returned " + std::to_string(r)); } while (0)

struct Lens {
    int height, fps, bitrate;
    VkImage image{};
    VkDeviceMemory memory{};
    void *encoder{};
};

struct Probe {
    const FFarmNvencApi *api = FarmNvencV1();
    VkInstance instance{};
    VkPhysicalDevice gpu{};
    VkDevice device{};
    VkQueue queue{};
    VkCommandPool pool{};
    VkCommandBuffer cmd{};
    VkFence fence{};
    VkBuffer tiles{};
    VkDeviceMemory upload{};
    Lens lenses[3] = {{1200, 60, 6000000}, {1080, 30, 3000000}, {1080, 30, 3000000}};
    std::vector<uint8_t> gray, bgra;

    ~Probe() {
        if (device) {
            vkDeviceWaitIdle(device);
            for (auto &lens : lenses) {
                if (lens.encoder) api->Close(lens.encoder);
                vkDestroyImage(device, lens.image, nullptr);
                vkFreeMemory(device, lens.memory, nullptr);
            }
            vkDestroyBuffer(device, tiles, nullptr);
            vkFreeMemory(device, upload, nullptr);
            vkDestroyFence(device, fence, nullptr);
            vkDestroyCommandPool(device, pool, nullptr);
            vkDestroyDevice(device, nullptr);
        }
        if (instance) vkDestroyInstance(instance, nullptr);
    }

    VkDeviceMemory allocate(VkMemoryRequirements need, VkMemoryPropertyFlags flags) {
        VkPhysicalDeviceMemoryProperties props;
        vkGetPhysicalDeviceMemoryProperties(gpu, &props);
        for (uint32_t i = 0; i < props.memoryTypeCount; ++i) {
            if (!(need.memoryTypeBits & (1u << i)) || (props.memoryTypes[i].propertyFlags & flags) != flags)
                continue;
            VkMemoryAllocateInfo info{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, nullptr, need.size, i};
            VkDeviceMemory memory;
            VK_TRY(vkAllocateMemory(device, &info, nullptr, &memory));
            return memory;
        }
        throw std::runtime_error("no suitable Vulkan memory type");
    }

    void open() {
        if (!api) throw std::runtime_error("FarmNvencV1 unavailable");
        VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
        app.apiVersion = VK_API_VERSION_1_1;
        VkInstanceCreateInfo create{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
        create.pApplicationInfo = &app;
        VK_TRY(vkCreateInstance(&create, nullptr, &instance));
        uint32_t count;
        VK_TRY(vkEnumeratePhysicalDevices(instance, &count, nullptr));
        std::vector<VkPhysicalDevice> devices(count);
        VK_TRY(vkEnumeratePhysicalDevices(instance, &count, devices.data()));
        for (auto candidate : devices) {
            VkPhysicalDeviceProperties props;
            vkGetPhysicalDeviceProperties(candidate, &props);
            if (props.vendorID != 0x10de) continue;
            gpu = candidate;
            std::fprintf(stderr, "Vulkan GPU %s\n", props.deviceName);
            break;
        }
        if (!gpu) throw std::runtime_error("no NVIDIA Vulkan GPU");
        vkGetPhysicalDeviceQueueFamilyProperties(gpu, &count, nullptr);
        std::vector<VkQueueFamilyProperties> families(count);
        vkGetPhysicalDeviceQueueFamilyProperties(gpu, &count, families.data());
        uint32_t family = 0;
        while (family < count && !(families[family].queueFlags & VK_QUEUE_GRAPHICS_BIT)) ++family;
        if (family == count) throw std::runtime_error("no graphics queue");
        float priority = 1.f;
        VkDeviceQueueCreateInfo queues{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO, nullptr, 0, family, 1, &priority};
        const char *extension = VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME;
        VkDeviceCreateInfo dev{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
        dev.queueCreateInfoCount = dev.enabledExtensionCount = 1;
        dev.pQueueCreateInfos = &queues;
        dev.ppEnabledExtensionNames = &extension;
        VK_TRY(vkCreateDevice(gpu, &dev, nullptr, &device));
        vkGetDeviceQueue(device, family, 0, &queue);
        VkCommandPoolCreateInfo p{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO, nullptr, 0, family};
        VK_TRY(vkCreateCommandPool(device, &p, nullptr, &pool));
        VkCommandBufferAllocateInfo cb{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, nullptr, pool,
                                       VK_COMMAND_BUFFER_LEVEL_PRIMARY, 1};
        VK_TRY(vkAllocateCommandBuffers(device, &cb, &cmd));
        VkFenceCreateInfo f{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        VK_TRY(vkCreateFence(device, &f, nullptr, &fence));
        VkMemoryRequirements need;
        VkBufferCreateInfo buf{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
        buf.size = sizeof(Colors) * Tile * Tile;
        buf.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
        VK_TRY(vkCreateBuffer(device, &buf, nullptr, &tiles));
        vkGetBufferMemoryRequirements(device, tiles, &need);
        upload = allocate(need, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        VK_TRY(vkBindBufferMemory(device, tiles, upload, 0));
        void *mapped;
        VK_TRY(vkMapMemory(device, upload, 0, buf.size, 0, &mapped));
        auto *dst = static_cast<uint8_t *>(mapped);
        for (auto color : Colors)
            for (int i = 0; i < Tile * Tile; ++i, dst += 4) std::memcpy(dst, color.data(), 4);
        vkUnmapMemory(device, upload);
        for (auto &lens : lenses) {
            VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
            image.imageType = VK_IMAGE_TYPE_2D;
            image.format = VK_FORMAT_B8G8R8A8_UNORM;
            image.extent = {Width, uint32_t(lens.height), 1};
            image.mipLevels = image.arrayLayers = 1;
            image.samples = VK_SAMPLE_COUNT_1_BIT;
            image.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
            VK_TRY(vkCreateImage(device, &image, nullptr, &lens.image));
            vkGetImageMemoryRequirements(device, lens.image, &need);
            lens.memory = allocate(need, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
            VK_TRY(vkBindImageMemory(device, lens.image, lens.memory, 0));
            lens.encoder = api->Open(gpu, device, family, Width, lens.height, lens.fps, lens.bitrate);
            if (!lens.encoder) throw std::runtime_error(api->Error());
        }
        gray.resize(Width * lenses[0].height);
        bgra.resize(4 * gray.size());
    }

    // Four asymmetric corners check orientation. A white stripe encodes lens (y) and sequence (x).
    void draw(int eye, int seq) {
        auto &lens = lenses[eye];
        VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = lens.image;
        b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        auto barrier = [&](VkImageLayout layout, VkAccessFlags access) {
            b.newLayout = layout;
            b.dstAccessMask = access;
            vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 0, 0, nullptr, 0, nullptr, 1, &b);
            b.oldLayout = layout;
            b.srcAccessMask = access;
        };
        barrier(VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_ACCESS_TRANSFER_WRITE_BIT);
        VkClearColorValue black{{0, 0, 0, 1}};
        vkCmdClearColorImage(cmd, b.image, b.newLayout, &black, 1, &b.subresourceRange);
        barrier(VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_ACCESS_TRANSFER_WRITE_BIT);
        VkBufferImageCopy regions[5]{};
        for (int i = 0; i < 5; ++i) {
            auto &r = regions[i];
            r.bufferOffset = i * Tile * Tile * 4;
            r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            r.imageOffset = {i & 1 ? Width - Tile : 0, i & 2 ? lens.height - Tile : 0, 0};
            r.imageExtent = {Tile, Tile, 1};
        }
        regions[4].imageOffset = {16 * seq, 224 + 160 * eye, 0};
        regions[4].imageExtent.width = 16;
        vkCmdCopyBufferToImage(cmd, tiles, b.image, b.newLayout, 5, regions);
        barrier(VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_ACCESS_TRANSFER_READ_BIT);
        if (!api->Copy(lens.encoder, seq % api->Slots, cmd, lens.image)) throw std::runtime_error(api->Error());
    }

    void encode(int eye, int seq, bool record) {
        auto &lens = lenses[eye];
        bool first = record && (seq == 0 || seq == Restart / (eye ? 2 : 1));
        bool key = false;
        const uint8_t *packet = nullptr;
        int bytes = 0;
        if (!api->Encode(lens.encoder, seq % api->Slots, record, first, eye ? nullptr : gray.data(),
                         first ? bgra.data() : nullptr, &packet, &bytes, &key))
            throw std::runtime_error(api->Error());
        auto sample = [&](int x, int y, Bgra color) {
            int i = y * Width + x;
            if (first && std::memcmp(bgra.data() + 4 * i, color.data(), 4))
                throw std::runtime_error("checkpoint BGRA mismatch");
            int mono = (114 * color[0] + 587 * color[1] + 299 * color[2] + 500) / 1000;
            if (!eye && std::abs(int(gray[i]) - mono) > 1) throw std::runtime_error("navigation gray mismatch");
        };
        for (int i = 0; i < 4; ++i)
            sample(i & 1 ? Width - 32 : 32, i & 2 ? lens.height - 32 : 32, Colors[i]);
        sample(16 * seq + 8, 256 + 160 * eye, Colors[4]);
        sample(16 * ((seq + 1) % 120) + 8, 256 + 160 * eye, {0, 0, 0, 255});
        if (!record) {
            if (bytes || key) throw std::runtime_error("video outside recording window");
            return;
        }
        if (!packet || bytes <= 0 || (first && !key)) throw std::runtime_error("missing packet or IDR");
        uint32_t header[] = {uint32_t(eye), uint32_t(seq), uint32_t(key), uint32_t(bytes)};
        if (std::fwrite(header, sizeof(header), 1, stdout) != 1 || std::fwrite(packet, bytes, 1, stdout) != 1)
            throw std::runtime_error("packet output failed");
    }

    void batch(int tick, bool record) {
        auto exposures = [&](auto action) {
            if (!record) return action(0, (tick + 73) % 120);
            for (int i = tick; i < tick + Burst; ++i) {
                action(0, i);
                if (!(i % 2)) {
                    action(1, i / 2);
                    action(2, i / 2);
                }
            }
        };
        VK_TRY(vkResetCommandPool(device, pool, 0));
        VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        VK_TRY(vkBeginCommandBuffer(cmd, &begin));
        exposures([&](int eye, int seq) { draw(eye, seq); });
        VK_TRY(vkEndCommandBuffer(cmd));
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &cmd;
        VK_TRY(vkQueueSubmit(queue, 1, &submit, fence));
        VK_TRY(vkWaitForFences(device, 1, &fence, VK_TRUE, UINT64_MAX));
        VK_TRY(vkResetFences(device, 1, &fence));
        exposures([&](int eye, int seq) { encode(eye, seq, record); });
    }
};
} // namespace

int main() try {
    Probe probe;
    probe.open();
    using Clock = std::chrono::steady_clock;
    auto start = Clock::now();
    for (int tick = 0; tick < 120; tick += Burst) {
        if (tick == 0 || tick == Restart) probe.batch(tick, false);
        probe.batch(tick, true);
    }
    probe.batch(120, false);
    std::fflush(stdout);
    std::fprintf(stderr, "120/60/60 + 3 gray-only, unpaced (copy, fence, encode, stdout) %.3f s\n",
                 std::chrono::duration<double>(Clock::now() - start).count());
    return 0;
} catch (const std::exception &e) {
    std::fprintf(stderr, "NVENC probe failed: %s\n", e.what());
    return 1;
}
