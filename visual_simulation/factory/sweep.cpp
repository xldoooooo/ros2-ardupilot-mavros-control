// Static greenhouse audit. A hierarchy over consecutive track samples discards
// whole intervals only when their ENU hull cannot improve the signed minimum.
// Keep the same five centres and chord interpolation as scanner.clearance.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace {
struct Point {
    double x, y, z;
    Point operator+(Point q) const { return {x + q.x, y + q.y, z + q.z}; }
    Point operator-(Point q) const { return {x - q.x, y - q.y, z - q.z}; }
    Point operator*(double k) const { return {x * k, y * k, z * k}; }
};
struct Sample { double t; Point p; double roll, pitch, yaw; };
struct Box { Point center, half; };
struct Gap { double distance, t; };
static_assert(sizeof(Sample) == 7 * sizeof(double) && sizeof(Box) == 6 * sizeof(double));
static_assert(sizeof(Gap) == 2 * sizeof(double));

struct Hull {
    Point low, high;
    void extend(Point p) {
        low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
        high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
    }
    double bound(const Box &b) const {
        auto axis = [](double lo, double hi, double c) { return std::max({lo - c, c - hi, 0.}); };
        Point q = Point{axis(low.x, high.x, b.center.x), axis(low.y, high.y, b.center.y),
                        axis(low.z, high.z, b.center.z)} - b.half;
        const double outer = std::max({q.x, q.y, q.z});
        if (outer <= 0.) return outer;
        q = {std::max(q.x, 0.), std::max(q.y, 0.), std::max(q.z, 0.)};
        return std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    }
};
struct Node {
    Hull hull;
    size_t first, last, left = 0, right = 0;
};

struct Track {
    const Sample *samples;
    std::vector<Point> path;
    std::vector<Node> nodes;

    size_t build(size_t first, size_t last) {
        Node n{{path[first], path[first]}, first, last};
        if (last - first <= 16) {
            for (size_t i = first + 1; i <= last; ++i) n.hull.extend(path[i]);
        } else {
            const size_t mid = first + (last - first) / 2;
            n.left = build(first, mid);
            n.right = build(mid, last);
            n.hull = nodes[n.left].hull;
            n.hull.extend(nodes[n.right].hull.low);
            n.hull.extend(nodes[n.right].hull.high);
        }
        nodes.push_back(n);
        return nodes.size() - 1;
    }

    void visit(size_t node, const Box &box, Gap &best) const {
        const Node &n = nodes[node];
        const double lower = n.hull.bound(box);
        if (lower > best.distance || (lower == best.distance && samples[n.first].t >= best.t)) return;
        if (n.right) {
            size_t a = n.left, b = n.right;
            if (nodes[b].hull.bound(box) < nodes[a].hull.bound(box)) std::swap(a, b);
            visit(a, box, best);
            visit(b, box, best);
            return;
        }
        auto update = [&](Point p, double t) {
            const double d = Hull{p, p}.bound(box);
            if (d < best.distance || (d == best.distance && t < best.t)) best = {d, t};
        };
        for (size_t i = n.first; i <= n.last; ++i) update(path[i], samples[i].t);
        for (size_t i = n.first; i < n.last; ++i) {
            const Point start = path[i], delta = path[i + 1] - start;
            Hull segment{start, start};
            segment.extend(path[i + 1]);
            if (segment.bound(box) >= best.distance) continue;
            // Same convex one-dimensional search as the original NumPy audit.
            double a = 0, b = 1;
            for (int j = 0; j < 32; ++j) {
                const double lo = (2 * a + b) / 3, hi = (a + 2 * b) / 3;
                const Point l = start + delta * lo, h = start + delta * hi;
                if (Hull{l, l}.bound(box) <= Hull{h, h}.bound(box)) b = hi;
                else a = lo;
            }
            const double u = (a + b) / 2;
            update(start + delta * u, samples[i].t + (samples[i + 1].t - samples[i].t) * u);
        }
    }
};
}  // namespace

// One path at a time keeps working storage independent of the number of boxes.
extern "C" int sweep_static(const Sample *rows, size_t count, const Box *boxes, size_t n,
                            double forward, double left, Gap *out) {
    if (!count) return -1;
    try {
        Track track{rows, {}, {}};
        track.path.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            const auto &s = rows[i];
            const double sr = std::sin(s.roll), cr = std::cos(s.roll);
            const double sp = std::sin(s.pitch), cp = std::cos(s.pitch);
            const double sy = std::sin(s.yaw), cy = std::cos(s.yaw);
            const Point x{cy * cp, sy * cp, -sp};
            const Point y{cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr};
            track.path.push_back(s.p + (x * forward + y * left));
        }
        const auto root = track.build(0, count - 1);
        for (size_t i = 0; i < n; ++i) {
            out[i] = {std::numeric_limits<double>::infinity(), rows[0].t};
            track.visit(root, boxes[i], out[i]);
        }
        return 0;
    } catch (...) {
        return -1;
    }
}
