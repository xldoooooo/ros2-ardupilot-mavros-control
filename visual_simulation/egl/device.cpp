// Optional EGL device renderer. Uses a private depth-tested pbuffer on the
// calling thread. There is no X11, Wayland, Qt, ROS or hardware camera API.
#define GL_GLEXT_PROTOTYPES
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <dlfcn.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <vector>

namespace py = pybind11;
using Clock = std::chrono::steady_clock;
template <class T> using Array = py::array_t<T, py::array::c_style | py::array::forcecast>;

void require(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

#include "canopy.h"
#ifdef STRAWBERRY_NVENC
#include "nvenc.h"
#endif

namespace {
struct Context {
    EGLDisplay display = EGL_NO_DISPLAY;
    EGLContext context = EGL_NO_CONTEXT;
    EGLSurface surface = EGL_NO_SURFACE;

    ~Context() {
        if (display == EGL_NO_DISPLAY)
            return;
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (surface != EGL_NO_SURFACE)
            eglDestroySurface(display, surface);
        if (context != EGL_NO_CONTEXT)
            eglDestroyContext(display, context);
        eglTerminate(display);
    }
};

class Renderer {
    Context ctx;
#ifdef STRAWBERRY_NVENC
    std::unordered_map<std::string, std::unique_ptr<VideoTexture>> video;
#endif
    Canopy crop;
    Vector eye{}, body{};
    int width, height;
    struct Layer {
        GLuint list;
        int label;
        Instance bounds;
        bool ground;
    };
    std::vector<Layer> lists;
    // Stencil indices belong to the current view, never to a particular aisle.
    std::array<int, 256> labels{};
    std::vector<GLuint> textures;

    void check_current() const {
        require(eglGetCurrentContext() == ctx.context, "EGL context not current on this thread");
    }

  public:
    void farm(int atlas, const std::string &vs, const std::string &fs, float pitch,
              float lip, float levels, float edge, float gain) {
        check_current();
        crop.init(textures.at(atlas), vs, fs, pitch, lip, levels, edge, gain);
    }

    void prototype(const Array<float> &vertices, const Array<unsigned> &indices) {
        check_current();
        crop.add(vertices, indices);
    }

    void racks(const std::vector<std::array<float, 5>> &rows, bool lamps) {
        check_current();
        crop.layout(rows, lamps);
    }

    void instance(int id, int base, Vector center, Vector half, int rack) {
        crop.meshes.at(id);
        require(rack >= -1 && rack < int(crop.racks.size()), "unknown rack id");
        crop.instances.push_back({id, base, center, half, rack});
    }

    void motion(const Array<float> &values, Vector camera, Vector vehicle, float fan) {
        check_current();
        eye = camera;
        body = vehicle;
        crop.shadowX = eye[0];
        crop.fanAngle = fan;
        crop.state(values);
    }

    // Camera-dependent lighting uses the actual eye. Nearby lenses share only the
    // vehicle-centred four-metre light map, and never a colour or depth image.
    void view(Vector camera) {
        check_current();
        eye = camera;
        float anchor = std::abs(eye[0] - body[0]) <= .30f ? body[0] : eye[0];
        if (anchor != crop.shadowX) crop.shadowReady = false;
        crop.shadowX = anchor;
    }

    double shadow_ms() const { return crop.shade_ms; }

    // Select an explicit EGL device. Reject software renderers in the Python probe.
    Renderer(int w, int h, int index) : width(w), height(h) {
        auto devices = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
        auto open =
            reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
        require(devices && open, "EGL_EXT_platform_device unavailable");
        EGLDeviceEXT ids[16];
        EGLint n = 0;
        require(devices(16, ids, &n) && index >= 0 && index < n, "EGL device not found");
        ctx.display = open(EGL_PLATFORM_DEVICE_EXT, ids[index], nullptr);
        require(eglInitialize(ctx.display, nullptr, nullptr), "EGL initialization failed");
        require(eglBindAPI(EGL_OPENGL_API), "desktop OpenGL unavailable");
        EGLint attrs[] = {EGL_SURFACE_TYPE,
                          EGL_PBUFFER_BIT,
                          EGL_RENDERABLE_TYPE,
                          EGL_OPENGL_BIT,
                          EGL_RED_SIZE,
                          8,
                          EGL_GREEN_SIZE,
                          8,
                          EGL_BLUE_SIZE,
                          8,
                          EGL_DEPTH_SIZE,
                          24,
                          EGL_STENCIL_SIZE,
                          8,
                          EGL_NONE};
        EGLConfig config;
        require(eglChooseConfig(ctx.display, attrs, &config, 1, &n) && n, "no depth pbuffer config");
        EGLint size[] = {EGL_WIDTH, w, EGL_HEIGHT, h, EGL_NONE};
        ctx.surface = eglCreatePbufferSurface(ctx.display, config, size);
        require(ctx.surface != EGL_NO_SURFACE, "EGL pbuffer allocation failed");
        ctx.context = eglCreateContext(ctx.display, config, EGL_NO_CONTEXT, nullptr);
        require(ctx.context != EGL_NO_CONTEXT &&
                    eglMakeCurrent(ctx.display, ctx.surface, ctx.surface, ctx.context),
                "EGL makeCurrent failed");
        // WSL's D3D12 core registers thread destructors that run after eglTerminate.
        // Keep their code mapped without loading a driver or retaining the EGL context.
        if (renderer().rfind("D3D12", 0) == 0) {
            if (void *core = dlopen("libd3d12core.so", RTLD_LAZY | RTLD_NOLOAD | RTLD_NODELETE))
                dlclose(core);
        }
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_STENCIL_TEST);
        glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
        glDepthFunc(GL_LEQUAL);
        glClearColor(0.22f, 0.25f, 0.28f, 1.0f);
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glMatrixMode(GL_MODELVIEW);
    }

    std::string renderer() const {
        check_current();
        return reinterpret_cast<const char *>(glGetString(GL_RENDERER));
    }

    int texture(const Array<unsigned char> &image) {
        check_current();
        require(image.ndim() == 3 && image.shape(2) == 3, "BGR texture required");
        GLuint id;
        glGenTextures(1, &id);
        glBindTexture(GL_TEXTURE_2D, id);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, image.shape(1), image.shape(0), 0, GL_BGR, GL_UNSIGNED_BYTE,
                     image.data());
        glGenerateMipmap(GL_TEXTURE_2D);
        require(glGetError() == GL_NO_ERROR, "texture upload failed");
        textures.push_back(id);
        return textures.size() - 1;
    }

    // The factory exporter emits immutable indexed triangles. Cache them once.
    void mesh(int texture, const Array<float> &vertices, const Array<unsigned> &indices, int label, bool ground) {
        check_current();
        require(vertices.ndim() == 2 && vertices.shape(1) == 5 && indices.size() > 0 &&
                    indices.size() % 3 == 0,
                "expected XYZUV and triangle indices");
        GLuint id = glGenLists(1);
        GLuint image = textures.at(texture);
        require(id && *std::max_element(indices.data(), indices.data() + indices.size()) < vertices.shape(0),
                "invalid mesh");
        Vector lower{INFINITY, INFINITY, INFINITY}, upper{-INFINITY, -INFINITY, -INFINITY};
        glNewList(id, GL_COMPILE);
        glBindTexture(GL_TEXTURE_2D, image);
        glBegin(GL_TRIANGLES);
        for (py::ssize_t i = 0; i < indices.size(); ++i) {
            const auto v = vertices.data() + 5 * indices.data()[i];
            for (int k = 0; k < 3; k++) {
                lower[k] = std::min(lower[k], v[k]);
                upper[k] = std::max(upper[k], v[k]);
            }
            glTexCoord2fv(v + 3);
            glVertex3fv(v);
        }
        glEnd();
        glEndList();
        require(glGetError() == GL_NO_ERROR, "triangle upload failed");
        Instance bounds{};
        for (int k = 0; k < 3; k++) {
            bounds.position[k] = (lower[k] + upper[k]) / 2;
            bounds.half[k] = (upper[k] - lower[k]) / 2 + 1e-5f;
        }
        lists.push_back({id, label, bounds, ground});
    }

    void open_video(const std::string &name, int w, int h, unsigned num, unsigned den, unsigned bitrate) {
        check_current();
        require(!name.empty() && num && den && bitrate && w > 0 && h > 0 && w <= width && h <= height,
                "invalid NVENC settings");
#ifdef STRAWBERRY_NVENC
        auto encoder = std::make_unique<VideoTexture>(w, h);
        encoder->open(num, den, bitrate);
        video[name] = std::move(encoder);
#else
        throw std::runtime_error("NVENC unavailable: bash visual_simulation/egl/build.sh --nvenc");
#endif
    }

    // Positive camera Y goes down and row zero is read first, so no CPU flip.
    py::tuple capture(int w, int h, const Array<double> &matrix, const Array<float> &quads,
                      unsigned skip, unsigned covers, const std::string &lane, bool read, bool first, bool mono,
                      bool record) {
        check_current();
        require(w > 0 && w <= width && h > 0 && h <= height && matrix.size() == 16 &&
                    quads.size() % 12 == 0 && covers <= lists.size() && skip <= lists.size() - covers,
                "invalid frame dimensions or geometry");
        Array<unsigned char> pixels, gray;
        if (read) pixels = Array<unsigned char>({h, w, 3});
        if (mono) gray = Array<unsigned char>({h, w});
        auto *destination = read ? pixels.mutable_data() : nullptr;
#ifdef STRAWBERRY_NVENC
        auto *luma = mono ? gray.mutable_data() : nullptr;
#endif
        std::pair<std::string, bool> packet;
        Clock::time_point rendered;
        auto begin = Clock::now();
        {
            py::gil_scoped_release release;
            glViewport(0, 0, w, h);
            glLoadMatrixd(matrix.data());
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
            glEnable(GL_TEXTURE_2D);
            glColor3f(1, 1, 1);
            crop.draw(matrix.data(), eye.data(), body.data(), w, h);
            // Persistent covers follow the switchable marker layer in the display lists.
            auto visible = [&](size_t i) {
                return (i < lists.size() - covers - skip || i >= lists.size() - covers) &&
                       lists[i].bounds.visible(matrix.data());
            };
            // The slab, tape, paper and stains share a plane. Writing depth for each
            // triangulation would quantize the same surface differently at a tilt.
            // Test against real geometry, composite the ink, then commit depth once.
            const Layer *slab = nullptr;
            glStencilFunc(GL_ALWAYS, 0, 255);
            glDepthMask(GL_FALSE);
            for (size_t i = 0; i < lists.size(); ++i) {
                if (!lists[i].ground) continue;
                if (visible(i)) glCallList(lists[i].list);
                if (!slab) {
                    slab = &lists[i];
                    if (crop.floor) glUseProgram(0);  // Keep calibrated print contrast.
                }
            }
            glDepthMask(GL_TRUE);
            if (slab) {
                glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
                glCallList(slab->list);
                glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
            }
            size_t used = 0;
            for (size_t i = 0; i < lists.size(); ++i) {
                const auto &layer = lists[i];
                if (!layer.ground && visible(i)) {
                    if (layer.label) {
                        require(++used < labels.size(), "over 255 target centres in a single EGL frustum");
                        labels[used] = layer.label;
                    }
                    glStencilFunc(GL_ALWAYS, layer.label ? int(used) : 0, 255);
                    glCallList(layer.list);
                }
            }
            glStencilFunc(GL_ALWAYS, 0, 255);
            glDisable(GL_TEXTURE_2D);
            glColor3ub(130, 111, 97);
            glBegin(GL_QUADS);
            for (py::ssize_t i = 0; i < quads.size(); i += 3)
                glVertex3fv(quads.data() + i);
            glEnd();
            glFinish();
            // No Python work between the draw fence and the readback.
            rendered = Clock::now();
            if (read) glReadPixels(0, 0, w, h, GL_BGR, GL_UNSIGNED_BYTE, destination);
#ifdef STRAWBERRY_NVENC
            if (!lane.empty()) packet = video.at(lane)->capture(w, h, first, luma, record);
#else
            require(lane.empty() && read && !first && !mono && record, "EGL was built without NVENC");
#endif
        }
        auto end = Clock::now();
        require(glGetError() == GL_NO_ERROR, "EGL frame readback failed");
        using Ms = std::chrono::duration<double, std::milli>;
        if (!lane.empty())
            return py::make_tuple(read ? py::object(pixels) : py::none(), Ms(rendered - begin).count(),
                                  Ms(end - rendered).count(), py::bytes(packet.first), packet.second,
                                  mono ? py::object(gray) : py::none());
        return py::make_tuple(pixels, Ms(rendered - begin).count(), Ms(end - rendered).count());
    }

    // Read the actual front surface only when depth of field is requested.
    Array<float> depth(int w, int h) const {
        check_current();
        require(w > 0 && w <= width && h > 0 && h <= height, "invalid depth extent");
        Array<float> data({h, w});
        {
            py::gil_scoped_release release;
            glReadPixels(0, 0, w, h, GL_DEPTH_COMPONENT, GL_FLOAT, data.mutable_data());
        }
        require(glGetError() == GL_NO_ERROR, "EGL depth readback failed");
        return data;
    }

    // Resolve the frontmost surface at a projected plate centre, including moving occluders.
    int label(int x, int y) const {
        check_current();
        require(x >= 0 && y >= 0 && x < width && y < height, "label outside pbuffer");
        unsigned char value = 0;
        glReadPixels(x, y, 1, 1, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, &value);
        require(glGetError() == GL_NO_ERROR, "EGL stencil readback failed");
        return labels[value];
    }
};
} // namespace

PYBIND11_MODULE(_warehouse, m) {
    py::class_<Renderer>(m, "Renderer")
        .def(py::init<int, int, int>())
        .def_property_readonly("renderer", &Renderer::renderer)
        .def("texture", &Renderer::texture)
        .def("farm", &Renderer::farm)
        .def("prototype", &Renderer::prototype)
        .def("racks", &Renderer::racks)
        .def("instance", &Renderer::instance, py::arg("id"), py::arg("base"), py::arg("center"),
             py::arg("half"), py::arg("rack") = -1)
        .def("motion", &Renderer::motion)
        .def("view", &Renderer::view)
        .def("depth", &Renderer::depth)
        .def_property_readonly("shadow_ms", &Renderer::shadow_ms)
        .def("mesh", &Renderer::mesh, py::arg("image"), py::arg("vertices"), py::arg("indices"),
             py::arg("label") = 0, py::arg("ground") = false)
        .def("open_video", &Renderer::open_video)
        .def("capture", &Renderer::capture, py::arg("w"), py::arg("h"), py::arg("matrix"), py::arg("quads"),
             py::arg("skip"), py::arg("covers"), py::arg("lane") = "", py::arg("read") = true,
             py::arg("first") = false, py::arg("mono") = false, py::arg("record") = true)
        .def("label", &Renderer::label);
}
