// Reduced-order wake and organ modes for the visual simulator. Units are ENU SI.
// Python retains all state, including the delay line, so snapshots can seek
// without replaying unrelated frames. See physics.md for the approximations.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace {
struct Vec {
    float x, y, z;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec operator*(float f) const { return {x * f, y * f, z * f}; }
    float dot(Vec b) const { return x * b.x + y * b.y + z * b.z; }
    float norm2() const { return dot(*this); }
    Vec cross(Vec b) const { return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x}; }
};

// Keep the layout in sync with the contiguous float32 tables in dynamics.py.
struct Organ {
    Vec tip, normal, stem;
    float drag, inv_mass, omega2, damping, limit, length, fruit, fan;
    float face_y, normal_y;
};
struct Block {
    float min_x, max_x, forced, moving;
};
struct State {
    Vec bend, velocity, wind, force;
    float twist, twist_rate;
};
struct Rotor {
    Vec hub;
    float induced;
};
struct Wake {
    Vec axis, velocity;
    Rotor rotors[4];
};
struct World {
    Vec background;
    float radius, edge, ground, turbulence, seed, dt, convection;
    float spin[4];
};
static_assert(sizeof(Organ) == 19 * sizeof(float) && sizeof(State) == 14 * sizeof(float));
static_assert(sizeof(Block) == 4 * sizeof(float));
static_assert(sizeof(Wake) == 22 * sizeof(float) && sizeof(World) == 14 * sizeof(float));

// Match the current 65-slot history without fixing the ABI to that length.
constexpr int cached_offsets = 65;
struct Delayed {
    const Wake *past;
    Vec shift;
};

Delayed delayed(const World &w, const Wake *history, int count, int head, int offset) {
    const Wake &past = history[(head + count - offset) % count];
    Vec drift = past.velocity * 0.18f + w.background;
    return {&past, drift * (w.dt * offset)};
}

// Sample an earlier disk position. Delay is based on nominal convection so
// the wake arrives after spin-up and persists briefly after a rotor stops.
Vec jet(const World &w, const Wake *history, int count, int head, const Delayed *offsets, Vec point, const Organ &o) {
    const auto &current = history[head];
    Vec sum{};
    float speed2 = 0;
    for (int i = 0; i < 4; ++i) {
        Vec delta = point - current.rotors[i].hub;
        float delay = std::sqrt(delta.norm2()) / (w.convection * w.dt);
        int offset = std::min(count - 1, int(delay + 0.5f));
        const auto sample = offset < cached_offsets ? offsets[offset] : delayed(w, history, count, head, offset);
        const Wake &past = *sample.past;
        const Rotor &rotor = past.rotors[i];
        if (rotor.induced == 0) continue;
        // Retarded positions include body translation; a small part of its
        // cross-flow momentum and the background wind advect the jet.
        delta = point - rotor.hub - sample.shift;
        float s = delta.dot(past.axis);
        Vec radial = delta - past.axis * s;
        float radius = w.radius;
        float downstream = std::max(0.f, s);
        float sigma = 0.81f * radius + 0.15f * downstream;
        float r2 = radial.norm2() / (sigma * sigma);
        if (r2 > 48.f || s < -6.f * radius) continue;
        float axial = 1.f + s / std::sqrt(s * s + radius * radius);
        float speed = rotor.induced * axial * radius / (radius + 0.14f * downstream);
        float core = std::exp(-0.5f * r2);
        float edge = std::exp(-0.21f * r2);
        Vec swirl = past.axis.cross(radial) * (-w.spin[i] * 0.06f * core);
        Vec flow = (past.axis * core + (swirl - radial * (0.092f * edge)) * (1.f / sigma)) * speed;
        // Blend into a radial wall jet close to the floor.
        float floor = std::clamp(1.f - (point.z - w.ground) / (1.8f * radius), 0.f, 1.f);
        float redirected = std::max(0.f, -flow.z) * floor * floor;
        flow.z += redirected;
        float scale = redirected / std::sqrt(radial.x * radial.x + radial.y * radial.y + 0.001f);
        flow.x += scale * radial.x;
        flow.y += scale * radial.y;
        speed2 += flow.norm2();
        sum = sum + flow;
    }
    // Merge overlapping jets by dynamic pressure, keeping cancellations.
    if (sum.norm2() > speed2) sum = sum * std::sqrt(speed2 / sum.norm2());
    // Attenuate penetration beyond the tray edge and divert normal flow.
    float depth = (o.normal_y ? (o.face_y - point.y) * o.normal_y : std::abs(point.y) - w.edge) / w.radius;
    float blockage = std::clamp((depth + 0.6f) * 0.56f, 0.f, 0.85f);
    sum.z -= 0.32f * std::abs(sum.y) * blockage;
    sum.y *= 1.f - blockage;
    return sum * (1.f / (1.f + std::max(depth, 0.f)));
}

// Smoothly interpolate a deterministic, advected one-dimensional noise band.
// Adjacent organs sample the same eddy without sharing a synchronous oscillator.
float band(float distance) {
    auto sample = [](std::uint32_t x) {
        x ^= x >> 16;
        x *= 0x7feb352dU;
        x ^= x >> 15;
        x *= 0x846ca68bU;
        x ^= x >> 16;
        return float(x >> 8) * (1.f / 8388608.f) - 1.f;
    };
    float cell = std::floor(distance);
    auto i = static_cast<std::uint32_t>(static_cast<std::int64_t>(cell));
    float f = distance - cell;
    return sample(i) + f * f * (3.f - 2.f * f) * (sample(i + 1) - sample(i));
}

// Three non-parallel bands. With no airflow the perturbation is exactly zero.
Vec gust(Vec p, Vec v, float t, const World &w) {
    float a = band(2.6f * p.x + 1.7f * p.z + 0.8f * p.y - 5.3f * t + w.seed);
    float b = band(5.1f * p.y - 5.8f * p.z - 2.0f * p.x - 12.3f * t - w.seed);
    float c = band(7.9f * p.z - 3.2f * p.x + 5.8f * p.y - 18.7f * t + 3.3f * w.seed);
    return v + Vec{a - b, b + c, a + c} * (w.turbulence * std::sqrt(v.norm2()));
}

// Semi-implicit damped bending and torsion, with finite mode travel. Fruit
// follows an inextensible pedicel about its rest direction.
void respond(const Organ &o, State &s, float dt) {
    Vec relative = s.wind - s.velocity;
    float projected = std::abs(relative.dot(o.normal));
    float speed = std::sqrt(relative.norm2());
    float pressure = o.drag * (o.fruit ? speed : 0.14f * speed + 0.86f * projected);
    s.force = relative * pressure;
    Vec load = s.force - o.stem * ((o.fruit ? 1.f : 0.70f) * s.force.dot(o.stem));
    // Reconfiguration reduces the bending load when the blade folds into
    // the flow. Approach the travel limit progressively instead of sticking.
    if (!o.fruit) {
        float scale = o.inv_mass / (o.omega2 * o.limit);
        load = load * (1.f / std::sqrt(1.f + load.norm2() * scale * scale));
    }
    // Bound the drag impulse of an effectively massless blade in the jet core.
    float drag = dt * pressure * o.inv_mass;
    Vec accel = load * (o.inv_mass / (1.f + drag)) - s.bend * o.omega2;
    s.velocity = (s.velocity + accel * dt) * (1.f / (1.f + dt * o.damping));
    s.bend = s.bend + s.velocity * dt;
    if (s.bend.norm2() > o.limit * o.limit) {
        Vec out = s.bend * (1.f / std::sqrt(s.bend.norm2()));
        s.bend = out * o.limit;
        s.velocity = s.velocity - out * std::max(0.f, s.velocity.dot(out));
    }
    if (o.fruit) {
        Vec arm = s.bend + o.stem * o.length;
        Vec direction = arm * (1.f / std::sqrt(arm.norm2()));
        s.bend = direction * o.length - o.stem * o.length;
        s.velocity = s.velocity - direction * s.velocity.dot(direction);
    } else {
        float torque = o.stem.cross(o.normal).dot(s.force);
        float alpha = torque * (2.1f * o.inv_mass / o.length) - 2.56f * o.omega2 * s.twist;
        s.twist_rate = (s.twist_rate + alpha * dt) / (1.f + 1.6f * dt * o.damping);
        s.twist = std::clamp(s.twist + s.twist_rate * dt, -0.65f, 0.65f);
    }
}
}  // namespace

// Evaluate the near field once per fixed physics tick. Continue every residual
// vibration outside it until both energy and displacement become negligible.
extern "C" void plant_step_v2(std::size_t n, const Organ *organs, State *state, const World *world,
                           const Wake *history, int count, int head, float t, Block *blocks, std::size_t span) {
    const World &w = *world;
    float left = history[head].rotors[0].hub.x;
    float right = left;
    bool powered = false;
    for (int j = 0; j < count; ++j) {
        for (const Rotor &r : history[j].rotors) {
            if (r.induced == 0) continue;
            powered = true;
            left = std::min(left, r.hub.x);
            right = std::max(right, r.hub.x);
        }
    }
    // Finite axial support along the aisle, with a smooth outer fade.
    const float extent = 15.f * w.radius;
    Delayed offsets[cached_offsets];
    if (powered) {
        for (int i = 0; i < std::min(count, cached_offsets); ++i)
            offsets[i] = delayed(w, history, count, head, i);
    }
    // The existing wake support is finite in X. Skip only wholly quiescent
    // spans outside it. Forced spans and residual motion are always integrated.
    for (std::size_t first = 0; first < n; first += span) {
        Block &block = blocks[first / span];
        bool near = powered && std::max(left - block.max_x, block.min_x - right) < extent;
        if (!block.forced && !block.moving && !near) continue;
        block.moving = 0;
        const auto end = std::min(first + span, n);
        for (std::size_t i = first; i < end; ++i) {
            State &s = state[i];
            const Organ &o = organs[i];
            float outside = std::max(left - o.tip.x, o.tip.x - right);
            bool wake = powered && outside < extent;
            Vec wind = w.background;
            wind.x += o.fan;
            if (wake) {
                float fade = std::min(1.f, (extent - outside) / (3.f * w.radius));
                wind = wind + jet(w, history, count, head, offsets, o.tip + s.bend, o) * fade;
            }
            if (wind.norm2() == 0.f && s.bend.norm2() < 1.e-14f && s.velocity.norm2() < 1.e-12f
                && std::abs(s.twist) < 1.e-6f && std::abs(s.twist_rate) < 1.e-5f) {
                if (s.wind.norm2() != 0.f || s.bend.norm2() != 0.f || s.twist != 0.f) s = {};
                continue;
            }
            s.wind = gust(o.tip, wind, t, w);
            respond(o, s, w.dt);
            block.moving = 1;
        }
    }
}

// One selection and peak calculation for dense EGL texels or sparse UE rows.
extern "C" std::size_t plant_pack_v2(std::size_t n, const State *state, const Block *blocks, std::size_t span,
                                     float *pixels, std::int32_t *ids, float *peak, bool sparse) {
    static_assert(sizeof(float) == sizeof(std::int32_t));
    std::size_t count = 0;
    float largest = 0;
    for (std::size_t first = 0; first < n; first += span) {
        if (!blocks[first / span].moving) continue;
        const auto end = std::min(first + span, n);
        for (std::size_t i = first; i < end; ++i) {
            const auto &s = state[i];
            if (s.bend.x == 0 && s.bend.y == 0 && s.bend.z == 0 && s.twist == 0) continue;
            ids[count] = static_cast<std::int32_t>(i);
            float *delta = pixels + (sparse ? 5 * count : 4 * i);
            if (sparse) {
                // UE ORGAN starts with an integer ID, not a numeric float conversion.
                std::memcpy(delta, ids + count, sizeof(std::int32_t));
                ++delta;
            }
            ++count;
            delta[0] = s.bend.x;
            delta[1] = s.bend.y;
            delta[2] = s.bend.z;
            delta[3] = s.twist;
            largest = std::max(largest, s.bend.norm2());
        }
    }
    *peak = std::sqrt(largest);
    return count;
}
