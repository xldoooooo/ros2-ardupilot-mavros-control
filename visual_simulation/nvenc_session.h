// One low-latency H.264 session per lens. The GPU backend owns the input
// resources and releases them before destroying the session.
#pragma once
#include <algorithm>
#include <dlfcn.h>
#include <ffnvcodec/nvEncodeAPI.h>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
class NvencSession {
    NV_ENCODE_API_FUNCTION_LIST api{};
    void *encoder = nullptr;
    NV_ENC_OUTPUT_PTR output = nullptr;
    uint64_t sequence = 0;
    int width, height;

    void check(NVENCSTATUS code, const char *operation) const {
        if (code == NV_ENC_SUCCESS) return;
        auto detail = encoder && api.nvEncGetLastErrorString ? api.nvEncGetLastErrorString(encoder) : nullptr;
        throw std::runtime_error(std::string("NVENC ") + operation + " " + std::to_string(code) +
                                 (detail ? std::string(" ") + detail : ""));
    }

    static void require(bool ok, const char *message) {
        if (!ok) throw std::runtime_error(message);
    }

  public:
    NvencSession(int w, int h) : width(w), height(h) {}
    NvencSession(const NvencSession &) = delete;
    ~NvencSession() {
        if (output) api.nvEncDestroyBitstreamBuffer(encoder, output);
        if (encoder) api.nvEncDestroyEncoder(encoder);
    }

    void open(NV_ENC_DEVICE_TYPE type, void *device, unsigned num, unsigned den, unsigned bitrate) {
        // Ordinary EGL runs must work on hosts without an NVIDIA driver.
        static auto lib = dlopen("libnvidia-encode.so.1", RTLD_NOW | RTLD_LOCAL);
        require(lib, "NVENC driver libnvidia-encode.so.1 unavailable");
        auto create = reinterpret_cast<decltype(&NvEncodeAPICreateInstance)>(dlsym(lib, "NvEncodeAPICreateInstance"));
        require(create, "NVENC driver missing NvEncodeAPICreateInstance");
        api.version = NV_ENCODE_API_FUNCTION_LIST_VER;
        check(create(&api), "API");
        NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS open{};
        open.version = NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS_VER;
        open.apiVersion = NVENCAPI_VERSION;
        open.deviceType = type;
        open.device = device;
        check(api.nvEncOpenEncodeSessionEx(&open, &encoder), "open session");

        NV_ENC_INITIALIZE_PARAMS init{};
        init.version = NV_ENC_INITIALIZE_PARAMS_VER;
        init.encodeGUID = NV_ENC_CODEC_H264_GUID;
        init.presetGUID = NV_ENC_PRESET_P4_GUID;
        init.tuningInfo = NV_ENC_TUNING_INFO_LOW_LATENCY;
        init.encodeWidth = init.darWidth = width;
        init.encodeHeight = init.darHeight = height;
        init.frameRateNum = num;
        init.frameRateDen = den;
        init.enablePTD = 1;
        NV_ENC_PRESET_CONFIG preset{};
        preset.version = NV_ENC_PRESET_CONFIG_VER;
        preset.presetCfg.version = NV_ENC_CONFIG_VER;
        check(api.nvEncGetEncodePresetConfigEx(encoder, init.encodeGUID, init.presetGUID, init.tuningInfo, &preset),
              "H.264 preset");
        auto &config = preset.presetCfg;
        config.frameIntervalP = 1;
        config.gopLength = std::max(1u, (num + den / 2) / den);
        config.rcParams.rateControlMode = NV_ENC_PARAMS_RC_VBR;
        config.rcParams.averageBitRate = bitrate;
        config.rcParams.enableLookahead = 0;
        config.rcParams.lookaheadDepth = 0;
        config.rcParams.zeroReorderDelay = 1;
        auto &h264 = config.encodeCodecConfig.h264Config;
        h264.idrPeriod = config.gopLength;
        h264.repeatSPSPPS = 1;
        init.encodeConfig = &config;
        check(api.nvEncInitializeEncoder(encoder, &init), "initialize");
        NV_ENC_CREATE_BITSTREAM_BUFFER bits{};
        bits.version = NV_ENC_CREATE_BITSTREAM_BUFFER_VER;
        check(api.nvEncCreateBitstreamBuffer(encoder, &bits), "create output");
        output = bits.bitstreamBuffer;
    }

    NV_ENC_REGISTERED_PTR attach(NV_ENC_INPUT_RESOURCE_TYPE type, void *input, NV_ENC_BUFFER_FORMAT format) {
        NV_ENC_REGISTER_RESOURCE reg{};
        reg.version = NV_ENC_REGISTER_RESOURCE_VER;
        reg.resourceType = type;
        reg.resourceToRegister = input;
        reg.width = width;
        reg.height = height;
        reg.pitch = width * 4;
        reg.bufferFormat = format;
        check(api.nvEncRegisterResource(encoder, &reg), "register input");
        return reg.registeredResource;
    }

    void detach(NV_ENC_REGISTERED_PTR resource) {
        if (resource) api.nvEncUnregisterResource(encoder, resource);
    }

    // The no-reorder preset must produce exactly one access unit for this exposure.
    std::pair<std::string, bool> encode(NV_ENC_REGISTERED_PTR resource, bool first) {
        NV_ENC_MAP_INPUT_RESOURCE map{};
        map.version = NV_ENC_MAP_INPUT_RESOURCE_VER;
        map.registeredResource = resource;
        check(api.nvEncMapInputResource(encoder, &map), "map texture");
        NV_ENC_PIC_PARAMS pic{};
        pic.version = NV_ENC_PIC_PARAMS_VER;
        pic.inputWidth = width;
        pic.inputHeight = height;
        pic.inputPitch = width * 4;
        pic.inputBuffer = map.mappedResource;
        pic.bufferFmt = map.mappedBufferFmt;
        pic.pictureStruct = NV_ENC_PIC_STRUCT_FRAME;
        pic.outputBitstream = output;
        pic.inputTimeStamp = ++sequence;
        if (first) pic.encodePicFlags = NV_ENC_PIC_FLAG_FORCEIDR | NV_ENC_PIC_FLAG_OUTPUT_SPSPPS;
        NV_ENC_LOCK_BITSTREAM bits{};
        bits.version = NV_ENC_LOCK_BITSTREAM_VER;
        bits.outputBitstream = output;
        auto status = api.nvEncEncodePicture(encoder, &pic);
        if (status == NV_ENC_SUCCESS) status = api.nvEncLockBitstream(encoder, &bits);
        auto unmapped = api.nvEncUnmapInputResource(encoder, map.mappedResource);
        check(status, "encode/lock");
        std::string packet(static_cast<const char *>(bits.bitstreamBufferPtr), bits.bitstreamSizeInBytes);
        check(api.nvEncUnlockBitstream(encoder, output), "unlock");
        check(unmapped, "unmap");
        bool key = bits.pictureType == NV_ENC_PIC_TYPE_IDR;
        require(bits.outputTimeStamp == sequence && !packet.empty() && (!first || key),
                "NVENC exposure association failed");
        return {std::move(packet), key};
    }
};
}
