// One low-latency NVENC session per recording lens. Only the EGL owner
// touches its registered texture. No host image goes into the encoder.
#pragma once
#include <ffnvcodec/nvEncodeAPI.h>
#include <memory>
#include <unordered_map>

namespace {
class VideoTexture {
    NV_ENCODE_API_FUNCTION_LIST api{};
    void *encoder = nullptr;
    NV_ENC_REGISTERED_PTR resource = nullptr;
    NV_ENC_OUTPUT_PTR output = nullptr;
    GLuint texture = 0, mono = 0, convert = 0;
    uint64_t sequence = 0;
    int width, height;

    void check(NVENCSTATUS code, const char *operation) const {
        if (code == NV_ENC_SUCCESS) return;
        auto detail = encoder && api.nvEncGetLastErrorString ? api.nvEncGetLastErrorString(encoder) : nullptr;
        throw std::runtime_error(std::string("NVENC ") + operation + " " + std::to_string(code) +
                                 (detail ? std::string(" ") + detail : ""));
    }

    // Read only full-range mono8 for the shared navigation source.
    void navigation(unsigned char *gray) {
        if (!convert) {
            const char *source = R"(#version 430
                layout(local_size_x=16, local_size_y=16) in;
                layout(binding=0,rgba8) readonly uniform image2D camera;
                layout(binding=1,r8) writeonly uniform image2D luma;
                void main() {
                    ivec2 p = ivec2(gl_GlobalInvocationID.xy);
                    if (any(greaterThanEqual(p, imageSize(luma)))) return;
                    float y = dot(imageLoad(camera, p).rgb, vec3(0.299, 0.587, 0.114));
                    imageStore(luma, p, vec4(y));
                })";
            GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
            glShaderSource(shader, 1, &source, nullptr);
            glCompileShader(shader);
            convert = glCreateProgram();
            glAttachShader(convert, shader);
            glDeleteShader(shader);
            glLinkProgram(convert);
            GLint linked;
            glGetProgramiv(convert, GL_LINK_STATUS, &linked);
            require(linked, "NVENC navigation shader requires OpenGL 4.3");
            glGenTextures(1, &mono);
            glBindTexture(GL_TEXTURE_2D, mono);
            glTexStorage2D(GL_TEXTURE_2D, 1, GL_R8, width, height);
        }
        glUseProgram(convert);
        glBindImageTexture(0, texture, 0, GL_FALSE, 0, GL_READ_ONLY, GL_RGBA8);
        glBindImageTexture(1, mono, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_R8);
        glDispatchCompute((width + 15) / 16, (height + 15) / 16, 1);
        glMemoryBarrier(GL_TEXTURE_UPDATE_BARRIER_BIT);
        glUseProgram(0);
        glBindTexture(GL_TEXTURE_2D, mono);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RED, GL_UNSIGNED_BYTE, gray);
        glBindTexture(GL_TEXTURE_2D, 0);
    }

  public:
    VideoTexture(int w, int h) : width(w), height(h) {}
    VideoTexture(const VideoTexture &) = delete;
    ~VideoTexture() {
        if (output) api.nvEncDestroyBitstreamBuffer(encoder, output);
        if (resource) api.nvEncUnregisterResource(encoder, resource);
        if (encoder) api.nvEncDestroyEncoder(encoder);
        if (texture) glDeleteTextures(1, &texture);
        if (mono) glDeleteTextures(1, &mono);
        if (convert) glDeleteProgram(convert);
    }

    void open(unsigned num, unsigned den, unsigned bitrate) {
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
        open.deviceType = NV_ENC_DEVICE_TYPE_OPENGL;
        check(api.nvEncOpenEncodeSessionEx(&open, &encoder), "OpenGL session");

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

        glGenTextures(1, &texture);
        glBindTexture(GL_TEXTURE_2D, texture);
        glTexStorage2D(GL_TEXTURE_2D, 1, GL_RGBA8, width, height);
        glBindTexture(GL_TEXTURE_2D, 0);
        require(glGetError() == GL_NO_ERROR, "NVENC texture allocation failed");
        NV_ENC_INPUT_RESOURCE_OPENGL_TEX gl{texture, GL_TEXTURE_2D};
        NV_ENC_REGISTER_RESOURCE reg{};
        reg.version = NV_ENC_REGISTER_RESOURCE_VER;
        reg.resourceType = NV_ENC_INPUT_RESOURCE_TYPE_OPENGL_TEX;
        reg.resourceToRegister = &gl;
        reg.width = width;
        reg.height = height;
        reg.pitch = width * 4;
        reg.bufferFormat = NV_ENC_BUFFER_FORMAT_ABGR; // Little-endian RGBA8.
        check(api.nvEncRegisterResource(encoder, &reg), "register texture");
        resource = reg.registeredResource;
        NV_ENC_CREATE_BITSTREAM_BUFFER bits{};
        bits.version = NV_ENC_CREATE_BITSTREAM_BUFFER_VER;
        check(api.nvEncCreateBitstreamBuffer(encoder, &bits), "create output");
        output = bits.bitstreamBuffer;
    }

    // The no-reorder preset must produce exactly one access unit for this exposure.
    std::pair<std::string, bool> capture(int w, int h, bool first, unsigned char *gray, bool record) {
        require(w == width && h == height, "NVENC lens dimensions changed");
        glBindTexture(GL_TEXTURE_2D, texture);
        glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 0, 0, width, height);
        glBindTexture(GL_TEXTURE_2D, 0);
        if (gray) navigation(gray);
        require(glGetError() == GL_NO_ERROR, "NVENC framebuffer copy failed");
        if (!record) {
            require(gray, "non-recorded capture needs a navigation reader");
            return {};
        }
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
