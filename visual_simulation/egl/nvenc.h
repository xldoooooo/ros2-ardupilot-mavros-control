// One low-latency NVENC session per recording lens. Only the EGL owner
// touches its registered texture. No host image goes into the encoder.
#pragma once
#include "../nvenc_session.h"
#include <memory>
#include <unordered_map>

namespace {
class VideoTexture {
    NvencSession session;
    NV_ENC_REGISTERED_PTR resource = nullptr;
    GLuint texture = 0, mono = 0, convert = 0;
    int width, height;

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
    VideoTexture(int w, int h) : session(w, h), width(w), height(h) {}
    VideoTexture(const VideoTexture &) = delete;
    ~VideoTexture() {
        session.detach(resource);
        if (texture) glDeleteTextures(1, &texture);
        if (mono) glDeleteTextures(1, &mono);
        if (convert) glDeleteProgram(convert);
    }

    void open(unsigned num, unsigned den, unsigned bitrate) {
        session.open(NV_ENC_DEVICE_TYPE_OPENGL, nullptr, num, den, bitrate);
        glGenTextures(1, &texture);
        glBindTexture(GL_TEXTURE_2D, texture);
        glTexStorage2D(GL_TEXTURE_2D, 1, GL_RGBA8, width, height);
        glBindTexture(GL_TEXTURE_2D, 0);
        require(glGetError() == GL_NO_ERROR, "NVENC texture allocation failed");
        NV_ENC_INPUT_RESOURCE_OPENGL_TEX gl{texture, GL_TEXTURE_2D};
        resource = session.attach(NV_ENC_INPUT_RESOURCE_TYPE_OPENGL_TEX, &gl, NV_ENC_BUFFER_FORMAT_ABGR);
    }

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
        return session.encode(resource, first);
    }
};
}
