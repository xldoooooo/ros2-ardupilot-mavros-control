// GPU skinning and tier-local LED shadows on the existing EGL pbuffer.
// One indexed buffer per linked GLB prototype. Dynamic data is one RGBA texel per organ.
#pragma once
#include <array>
#include <cmath>
#include <string>

namespace {
using Vector = std::array<float, 3>;

GLuint program(const char *vertex, const char *fragment) {
    GLuint id = glCreateProgram();
    for (auto stage : {GL_VERTEX_SHADER, GL_FRAGMENT_SHADER}) {
        GLuint shader = glCreateShader(stage);
        auto text = stage == GL_VERTEX_SHADER ? vertex : fragment;
        glShaderSource(shader, 1, &text, nullptr);
        glCompileShader(shader);
        int ok;
        glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char message[2048]{};
            glGetShaderInfoLog(shader, sizeof(message), nullptr, message);
            throw std::runtime_error(message);
        }
        glAttachShader(id, shader);
        glDeleteShader(shader);
    }
    glLinkProgram(id);
    int ok;
    glGetProgramiv(id, GL_LINK_STATUS, &ok);
    require(ok, "EGL crop shader link failed");
    return id;
}

// A half-space AABB test includes the full bend range before either pass.
struct Instance {
    int prototype, base;
    Vector position, half;
    bool visible(const double *matrix) const {
        for (int axis = 0; axis < 3; ++axis) {
            for (int sign : {-1, 1}) {
                auto distance = matrix[15] + sign * matrix[12 + axis];
                for (int a = 0; a < 3; ++a) {
                    double n = matrix[4 * a + 3] + sign * matrix[4 * a + axis];
                    distance += position[a] * n + half[a] * std::abs(n);
                }
                if (distance < 0) return false;
            }
        }
        return true;
    }
};

struct Canopy {
    struct Mesh {
        GLuint vao;
        int count;
    };
    std::vector<Mesh> meshes;
    std::vector<Instance> instances;
    GLuint atlas, lookup, depth, fbo, lighting = 0, shadow, floor = 0;
    float fanAngle = 0;
    int rows = 0;
    float pitch, lip, levels, edge, gain;
    double shade_ms = 0;

    void init(GLuint texture, const std::string &vs, const std::string &fs, float p, float z, float n, float y, float exposure) {
        pitch = p;
        lip = z;
        levels = n;
        edge = y;
        gain = exposure;
        atlas = texture;
        lighting = program(vs.c_str(), fs.c_str());
        floor = program(R"(#version 330 compatibility
            out vec2 uv;
            out vec3 p;
            void main() {
                p = gl_Vertex.xyz;
                uv = gl_MultiTexCoord0.xy;
                gl_Position = gl_ModelViewMatrix * gl_Vertex;
            })", R"(#version 330
            in vec2 uv;
            in vec3 p;
            out vec4 color;
            uniform sampler2D slab;
            uniform vec3 eye, body;
            uniform float edge;
            void main() {
                vec3 base = texture(slab,uv).rgb;
                vec3 d = p - body;
                vec3 ray = (p-eye)/max(.015,eye.z-p.z);
                float reflection = abs(abs(p.y+.58*ray.y)-edge);
                float wet = pow(clamp(base.g*1.3,0.,1.),2.);
                float occlusion = exp(-dot(d.xy,d.xy)/(.033+.027*abs(d.z)));
                float beam = .20*exp(-reflection*reflection*80.)*wet;
                color = vec4(base*(1.-.36*occlusion) + vec3(1.,.96,.98)*beam,1.);
            })");
        shadow = program(vs.c_str(), "#version 330\nvoid main(){}");
        glGenTextures(1, &lookup);
        glGenTextures(1, &depth);
        for (auto id : {lookup, depth}) {
            glBindTexture(GL_TEXTURE_2D, id);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, id == depth ? GL_LINEAR : GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, id == depth ? GL_LINEAR : GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        }
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 1536, 1536, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
        glGenFramebuffers(1, &fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depth, 0);
        glReadBuffer(GL_NONE);
        glDrawBuffer(GL_NONE);
        require(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE, "incomplete shadow map");
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    void add(const Array<float> &v, const Array<unsigned> &indices) {
        require(v.ndim() == 2 && v.shape(1) == 14 && indices.size() > 0 &&
                *std::max_element(indices.data(), indices.data() + indices.size()) < v.shape(0), "invalid crop mesh");
        GLuint vao, buffers[2];
        glGenVertexArrays(1, &vao);
        glBindVertexArray(vao);
        glGenBuffers(2, buffers);
        glBindBuffer(GL_ARRAY_BUFFER, buffers[0]);
        glBufferData(GL_ARRAY_BUFFER, v.nbytes(), v.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffers[1]);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.nbytes(), indices.data(), GL_STATIC_DRAW);
        size_t offset = 0;
        GLuint attr = 0;
        for (int components : {3, 3, 2, 2, 4}) {
            glEnableVertexAttribArray(attr);
            glVertexAttribPointer(attr++, components, GL_FLOAT, GL_FALSE, 14 * sizeof(float), reinterpret_cast<void *>(offset));
            offset += components * sizeof(float);
        }
        glBindVertexArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        meshes.push_back({vao, int(indices.size())});
    }

    void state(const Array<float> &wind) {
        require(wind.ndim() == 2 && wind.shape(1) == 4 && wind.shape(0) % 256 == 0, "invalid crop LUT");
        glBindTexture(GL_TEXTURE_2D, lookup);
        if (rows != wind.shape(0) / 256) {
            rows = wind.shape(0) / 256;
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, 256, rows, 0, GL_RGBA, GL_FLOAT, nullptr);
        }
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 256, rows, GL_RGBA, GL_FLOAT, wind.data());
    }

    void draw(const double *matrix, const float *eye, const float *body, int w, int h) {
        if (!lighting) return;
        auto start = Clock::now();
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, lookup);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, atlas);
        float clip[16];
        std::copy_n(matrix, 16, clip);
        for (GLuint pass : {shadow, lighting}) {
            bool cast = pass == shadow;
            glUseProgram(pass);
            auto uniform = [pass](const char *key) {return glGetUniformLocation(pass, key);};
            glUniform1i(uniform("isDepth"), cast);
            glUniform1i(uniform("windMap"), 1);
            glUniform4f(uniform("farm"), pitch, lip, levels, edge);
            glUniform3fv(uniform("eye"), 1, eye);
            glUniform1f(uniform("fanAngle"), fanAngle);
            if (cast) {
                glBindFramebuffer(GL_FRAMEBUFFER, fbo);
                glViewport(0, 0, 1536, 1536);
                glClear(GL_DEPTH_BUFFER_BIT);
            } else {
                glBindFramebuffer(GL_FRAMEBUFFER, 0);
                glViewport(0, 0, w, h);
                glUniformMatrix4fv(uniform("clip"), 1, GL_FALSE, clip);
                glUniform1i(uniform("atlas"), 0);
                glUniform1f(uniform("gain"), gain);
                glUniform3fv(uniform("body"), 1, body);
                glActiveTexture(GL_TEXTURE2);
                glBindTexture(GL_TEXTURE_2D, depth);
                glUniform1i(uniform("shadowMap"), 2);
                glActiveTexture(GL_TEXTURE0);
            }
            GLint base = uniform("base");
            GLint center = uniform("center");
            for (auto &item : instances) {
                if (cast ? (item.base < 0 || std::abs(item.position[0] - eye[0]) > 2 + item.half[0])
                         : !item.visible(matrix)) continue;
                glUniform1i(base, item.base);
                glUniform3fv(center, 1, item.position.data());
                auto &mesh = meshes[item.prototype];
                glBindVertexArray(mesh.vao);
                glDrawElements(GL_TRIANGLES, mesh.count, GL_UNSIGNED_INT, nullptr);
            }
            if (cast) {
                glFinish();
                shade_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
            }
        }
        glActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, 0);
        glActiveTexture(GL_TEXTURE0);
        glUseProgram(floor);
        glUniform3fv(glGetUniformLocation(floor, "eye"), 1, eye);
        glUniform3fv(glGetUniformLocation(floor, "body"), 1, body);
        glUniform1f(glGetUniformLocation(floor, "edge"), edge);
        glBindVertexArray(0);
    }
};
} // namespace
