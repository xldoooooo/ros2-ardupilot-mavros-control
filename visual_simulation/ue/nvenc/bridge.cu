// Linux Vulkan image to NVENC. Only the encoded access unit, the requested
// mono8 image and occasional stills leave GPU memory. No UE headers required.
#include <vulkan/vulkan.h>
#include <cuda.h>
#include <cuda_runtime.h>
#include <unistd.h>
#include <cstring>
#include <memory>
#include "FarmNvencApi.h"
#include "../../nvenc_session.h"

namespace {
thread_local std::string lastError;

void vkCheck(VkResult result, const char *op) {
    if (result != VK_SUCCESS) throw std::runtime_error(std::string(op) + ": " + std::to_string(result));
}

void cudaCheck(cudaError_t result) {
    if (result != cudaSuccess) throw std::runtime_error(cudaGetErrorString(result));
}

// The ICD and CUDA ordinal need not agree on machines with several adapters.
int matchingDevice(VkPhysicalDevice physical) {
    VkPhysicalDeviceIDProperties id{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES};
    VkPhysicalDeviceProperties2 properties{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, &id};
    vkGetPhysicalDeviceProperties2(physical, &properties);
    int count = 0;
    cudaCheck(cudaGetDeviceCount(&count));
    for (int i = 0; i < count; ++i) {
        cudaDeviceProp prop{};
        cudaCheck(cudaGetDeviceProperties(&prop, i));
        if (std::memcmp(id.deviceUUID, prop.uuid.bytes, VK_UUID_SIZE) == 0) return i;
    }
    throw std::runtime_error("Vulkan device has no matching CUDA UUID");
}

// BGRA8 is the final, already distorted camera texture. Keep full-range luma.
__global__ void toGray(const uchar4 *bgra, uint8_t *gray, int pixels) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < pixels) {
        const uchar4 p = bgra[i];
        gray[i] = (1868 * p.x + 9617 * p.y + 4899 * p.z + 8192) >> 14;
    }
}

struct Slot {
    VkBuffer buffer{};
    VkDeviceMemory memory{};
    cudaExternalMemory_t external{};
    void *pixels = nullptr;
    NV_ENC_REGISTERED_PTR input = nullptr;
    bool shared = false;
};

struct Lens {
    VkDevice device;
    uint32_t family, width, height;
    int ordinal;
    Slot slots[FFarmNvencApi::Slots];
    NvencSession session;
    cudaStream_t stream{};
    uint8_t *luma = nullptr;
    std::string packet;

    Lens(VkDevice dev, uint32_t queue, int w, int h, int gpu)
        : device(dev), family(queue), width(w), height(h), ordinal(gpu), session(w, h) {}

    ~Lens() {
        cudaSetDevice(ordinal);
        if (stream) cudaStreamSynchronize(stream);
        for (auto &slot : slots) {
            session.detach(slot.input);
            if (slot.pixels) cudaFree(slot.pixels);
            if (slot.external) cudaDestroyExternalMemory(slot.external);
            if (slot.buffer) vkDestroyBuffer(device, slot.buffer, nullptr);
            if (slot.memory) vkFreeMemory(device, slot.memory, nullptr);
        }
        if (luma) cudaFree(luma);
        if (stream) cudaStreamDestroy(stream);
    }

    // Each allocation backs exactly one exportable, tightly packed BGRA buffer.
    void allocate(Slot &slot, const VkPhysicalDeviceMemoryProperties &types, PFN_vkGetMemoryFdKHR exportFd) {
        constexpr auto kind = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
        VkExternalMemoryBufferCreateInfo ext{VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO, nullptr, kind};
        VkBufferCreateInfo buffer{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, &ext};
        buffer.size = VkDeviceSize(width) * height * 4;
        buffer.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        buffer.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        vkCheck(vkCreateBuffer(device, &buffer, nullptr, &slot.buffer), "vkCreateBuffer");
        VkMemoryRequirements req{};
        vkGetBufferMemoryRequirements(device, slot.buffer, &req);
        uint32_t type = 0;
        for (; type < types.memoryTypeCount; ++type)
            if ((req.memoryTypeBits & (1u << type)) &&
                (types.memoryTypes[type].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) break;
        if (type == types.memoryTypeCount) throw std::runtime_error("no device-local Vulkan memory");
        VkMemoryDedicatedAllocateInfo dedicated{VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO};
        dedicated.buffer = slot.buffer;
        VkExportMemoryAllocateInfo share{VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO, &dedicated, kind};
        VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, &share, req.size, type};
        vkCheck(vkAllocateMemory(device, &allocation, nullptr, &slot.memory), "vkAllocateMemory");
        vkCheck(vkBindBufferMemory(device, slot.buffer, slot.memory, 0), "vkBindBufferMemory");
        VkMemoryGetFdInfoKHR info{VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR, nullptr, slot.memory, kind};
        cudaExternalMemoryHandleDesc desc{};
        desc.type = cudaExternalMemoryHandleTypeOpaqueFd;
        desc.size = req.size;
        desc.flags = cudaExternalMemoryDedicated;
        vkCheck(exportFd(device, &info, &desc.handle.fd), "vkGetMemoryFdKHR");
        auto imported = cudaImportExternalMemory(&slot.external, &desc);
        if (imported != cudaSuccess) close(desc.handle.fd); // CUDA owns the FD only on success.
        cudaCheck(imported);
        cudaExternalMemoryBufferDesc mapping{};
        mapping.size = buffer.size;
        cudaCheck(cudaExternalMemoryGetMappedBuffer(&slot.pixels, slot.external, &mapping));
        slot.input = session.attach(NV_ENC_INPUT_RESOURCE_TYPE_CUDADEVICEPTR, slot.pixels, NV_ENC_BUFFER_FORMAT_ARGB);
    }

    void initialize(VkPhysicalDevice physical, int fps, int bitrate) {
        auto exportFd = reinterpret_cast<PFN_vkGetMemoryFdKHR>(vkGetDeviceProcAddr(device, "vkGetMemoryFdKHR"));
        if (!exportFd) throw std::runtime_error("VK_KHR_external_memory_fd was not enabled");
        cudaCheck(cudaSetDevice(ordinal));
        cudaCheck(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking));
        CUcontext context{};
        if (cuCtxGetCurrent(&context) != CUDA_SUCCESS || !context) throw std::runtime_error("missing CUDA context");
        session.open(NV_ENC_DEVICE_TYPE_CUDA, context, fps, 1, bitrate);
        VkPhysicalDeviceMemoryProperties types{};
        vkGetPhysicalDeviceMemoryProperties(physical, &types);
        for (auto &slot : slots) allocate(slot, types, exportFd);
        cudaCheck(cudaMalloc(&luma, width * height));
    }

    // The caller's GPU fence covers the copy and release to CUDA.
    // Never acquire a previously used buffer before NVENC unlock.
    void copy(Slot &slot, VkCommandBuffer cmd, VkImage image) {
        VkBufferMemoryBarrier barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
        barrier.buffer = slot.buffer;
        barrier.size = VK_WHOLE_SIZE;
        if (slot.shared) {
            barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
            barrier.dstQueueFamilyIndex = family;
            barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 0, 0, nullptr, 1, &barrier, 0, nullptr);
        }
        VkBufferImageCopy region{};
        region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        region.imageExtent = {width, height, 1};
        vkCmdCopyImageToBuffer(cmd, image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, slot.buffer, 1, &region);
        barrier.srcQueueFamilyIndex = family;
        barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = 0;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
                             0, 0, nullptr, 1, &barrier, 0, nullptr);
        slot.shared = true;
    }

    bool encode(Slot &slot, bool record, bool first, uint8_t *gray, uint8_t *bgra) {
        cudaCheck(cudaSetDevice(ordinal));
        const int pixels = width * height;
        if (gray) {
            toGray<<<(pixels + 255) / 256, 256, 0, stream>>>(static_cast<const uchar4 *>(slot.pixels), luma, pixels);
            cudaCheck(cudaGetLastError());
            cudaCheck(cudaMemcpyAsync(gray, luma, pixels, cudaMemcpyDeviceToHost, stream));
        }
        if (bgra) cudaCheck(cudaMemcpyAsync(bgra, slot.pixels, size_t(pixels) * 4, cudaMemcpyDeviceToHost, stream));
        if (gray || bgra) cudaCheck(cudaStreamSynchronize(stream));
        packet.clear();
        if (!record) return false;
        auto result = session.encode(slot.input, first);
        packet = std::move(result.first);
        return result.second;
    }
};

void *openLens(VkPhysicalDevice gpu, VkDevice device, uint32_t queue, int w, int h, int fps, int rate) {
    try {
        if (!gpu || !device || w <= 0 || h <= 0 || ((w | h) & 1) || int64_t(w) * h > INT32_MAX / 4 ||
            fps <= 0 || rate <= 0) throw std::runtime_error("invalid lens description");
        auto lens = std::make_unique<Lens>(device, queue, w, h, matchingDevice(gpu));
        lens->initialize(gpu, fps, rate);
        return lens.release();
    } catch (const std::exception &e) {
        lastError = e.what();
        return nullptr;
    }
}

bool copyImage(void *handle, int slot, VkCommandBuffer cmd, VkImage image) {
    if (!handle || !cmd || !image || unsigned(slot) >= FFarmNvencApi::Slots) {
        lastError = "invalid Vulkan copy request";
        return false;
    }
    auto &lens = *static_cast<Lens *>(handle);
    lens.copy(lens.slots[slot], cmd, image);
    return true;
}

bool encodeImage(void *handle, int slot, bool record, bool first, uint8_t *gray, uint8_t *bgra,
                 const uint8_t **packet, int *bytes, bool *key) {
    try {
        if (!handle || unsigned(slot) >= FFarmNvencApi::Slots || !bytes || !packet || !key ||
            (!record && (first || !gray || bgra))) throw std::runtime_error("invalid NVENC output request");
        auto &lens = *static_cast<Lens *>(handle);
        *key = lens.encode(lens.slots[slot], record, first, gray, bgra);
        *packet = record ? reinterpret_cast<const uint8_t *>(lens.packet.data()) : nullptr;
        *bytes = int(lens.packet.size());
        return true;
    } catch (const std::exception &e) {
        lastError = e.what();
        return false;
    }
}
} // namespace

extern "C" __attribute__((visibility("default"))) const FFarmNvencApi *FarmNvencV1() {
    static const FFarmNvencApi api{openLens, [](void *p) { delete static_cast<Lens *>(p); },
                                   copyImage, encodeImage, []() { return lastError.c_str(); }};
    return &api;
}
