#include "MeshDrawing.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <unordered_map>

namespace ctrl3d::geom {

namespace {

using P2 = std::array<double, 2>;
using P3 = std::array<double, 3>;  // x and y in the view's plane, z towards the eye
constexpr float kNothing = -1e30f;
constexpr double kSharp = 0.82;  // the cosine two faces' normals come to at a sharp edge: 35 degrees

// How near to the eye the bodies come, for every small square of the view.
class Depth {
public:
    Depth(P2 low, P2 high) {
        m_low = low;
        const double w = high[0] - low[0], h = high[1] - low[1];
        m_cell = std::max({w, h, 1e-6}) / 1800.0;
        m_w = static_cast<int>(w / m_cell) + 3, m_h = static_cast<int>(h / m_cell) + 3;
        m_z.assign(static_cast<std::size_t>(m_w) * static_cast<std::size_t>(m_h), kNothing);
    }
    double cell() const { return m_cell; }
    void add(const P3& a, const P3& b, const P3& c) {
        const P3 p[3] = {{gx(a[0]), gy(a[1]), a[2]}, {gx(b[0]), gy(b[1]), b[2]}, {gx(c[0]), gy(c[1]), c[2]}};
        const double area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
        if (std::abs(area) < 1e-12) return;
        const int x0 = std::max(0, static_cast<int>(std::ceil(std::min({p[0][0], p[1][0], p[2][0]})))), x1 = std::min(m_w - 1, static_cast<int>(std::max({p[0][0], p[1][0], p[2][0]})));
        const int y0 = std::max(0, static_cast<int>(std::ceil(std::min({p[0][1], p[1][1], p[2][1]})))), y1 = std::min(m_h - 1, static_cast<int>(std::max({p[0][1], p[1][1], p[2][1]})));
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const double v = ((x - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (y - p[0][1])) / area;
                const double w = ((p[1][0] - p[0][0]) * (y - p[0][1]) - (x - p[0][0]) * (p[1][1] - p[0][1])) / area;
                if (v < -1e-9 || w < -1e-9 || v + w > 1.0 + 1e-9) continue;
                float& z = m_z[static_cast<std::size_t>(y) * static_cast<std::size_t>(m_w) + static_cast<std::size_t>(x)];
                z = std::max(z, static_cast<float>(p[0][2] + v * (p[1][2] - p[0][2]) + w * (p[2][2] - p[0][2])));
            }
        }
    }
    // The nearest and the farthest it comes to the eye in the squares about a point.
    std::array<float, 2> about(double x, double y, int reach) const {
        const int cx = static_cast<int>(std::lround(gx(x))), cy = static_cast<int>(std::lround(gy(y)));
        std::array<float, 2> out{kNothing, 1e30f};
        for (int j = cy - reach; j <= cy + reach; ++j) {
            for (int i = cx - reach; i <= cx + reach; ++i) {
                const float z = i < 0 || j < 0 || i >= m_w || j >= m_h ? kNothing : m_z[static_cast<std::size_t>(j) * static_cast<std::size_t>(m_w) + static_cast<std::size_t>(i)];
                out[0] = std::max(out[0], z), out[1] = std::min(out[1], z);
            }
        }
        return out;
    }

private:
    double gx(double x) const { return (x - m_low[0]) / m_cell + 1.0; }
    double gy(double y) const { return (y - m_low[1]) / m_cell + 1.0; }
    P2 m_low{};
    double m_cell = 1.0;
    int m_w = 0, m_h = 0;
    std::vector<float> m_z;
};

// The points of a line that bend it by more than 'tol'.
void thinned(const std::vector<P3>& in, std::size_t a, std::size_t b, double tol, std::vector<P2>& out) {
    double most = tol;
    std::size_t at = 0;
    const double dx = in[b][0] - in[a][0], dy = in[b][1] - in[a][1], length = std::hypot(dx, dy);
    for (std::size_t i = a + 1; i < b; ++i) {
        const double px = in[i][0] - in[a][0], py = in[i][1] - in[a][1];
        // From the stretch between the ends, not from the line on: a ring seen edge on runs back over itself.
        const double t = length < 1e-9 ? 0.0 : std::clamp((px * dx + py * dy) / (length * length), 0.0, 1.0);
        const double off = std::hypot(px - t * dx, py - t * dy);
        if (off > most) most = off, at = i;
    }
    if (at != 0) {
        thinned(in, a, at, tol, out);
        thinned(in, at, b, tol, out);
    } else {
        out.push_back({in[b][0], in[b][1]});
    }
}

// The pieces of a line for which 'seen' holds, those shorter than 'least' left out.
template <typename Seen>
std::vector<std::vector<P2>> pieces(const std::vector<P3>& line, double step, double least, double tol, const Seen& seen) {
    std::vector<std::vector<P2>> out;
    std::vector<P3> run;
    double length = 0.0;
    const auto end = [&] {
        if (run.size() > 1 && length >= least) {
            std::vector<P2> kept{{run.front()[0], run.front()[1]}};
            thinned(run, 0, run.size() - 1, tol, kept);
            out.push_back(std::move(kept));
        }
        run.clear(), length = 0.0;
    };
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        const P3 &a = line[i], &b = line[i + 1];
        const int parts = std::max(1, static_cast<int>(std::ceil(std::hypot(b[0] - a[0], b[1] - a[1]) / step)));
        for (int k = i == 0 ? 0 : 1; k <= parts; ++k) {
            const double t = static_cast<double>(k) / parts;
            const P3 p{a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t};
            if (!seen(p)) {
                end();
                continue;
            }
            if (!run.empty()) length += std::hypot(p[0] - run.back()[0], p[1] - run.back()[1]);
            run.push_back(p);
        }
    }
    end();
    return out;
}

}  // namespace

void drawMeshes(ProjectedView& view, const std::vector<float>& meshes, const std::vector<float>& solids, const core::ViewOrientation& looks) {
    if (meshes.size() < 9) return;
    const core::Vec3d up = looks.up();
    const auto flat = [&](const std::vector<float>& from) {
        std::vector<P3> out(from.size() / 3);
        for (std::size_t i = 0; i < out.size(); ++i) {
            const double x = from[i * 3], y = from[i * 3 + 1], z = from[i * 3 + 2];
            out[i] = {x * looks.right[0] + y * looks.right[1] + z * looks.right[2], x * up[0] + y * up[1] + z * up[2], x * looks.eye[0] + y * looks.eye[1] + z * looks.eye[2]};
        }
        return out;
    };
    const std::vector<P3> body = flat(meshes), others = flat(solids);
    P2 low{1e300, 1e300}, high{-1e300, -1e300}, ownLow = low, ownHigh = high;
    for (const P3& p : body)
        for (int k = 0; k < 2; ++k) ownLow[k] = std::min(ownLow[k], p[k]), ownHigh[k] = std::max(ownHigh[k], p[k]);
    low = ownLow, high = ownHigh;
    for (const P3& p : others)
        for (int k = 0; k < 2; ++k) low[k] = std::min(low[k], p[k]), high[k] = std::max(high[k], p[k]);

    Depth mesh(low, high), solid(low, high);
    for (std::size_t i = 0; i + 2 < body.size(); i += 3) mesh.add(body[i], body[i + 1], body[i + 2]);
    for (std::size_t i = 0; i + 2 < others.size(); i += 3) solid.add(others[i], others[i + 1], others[i + 2]);
    const double cell = mesh.cell(), bias = cell * 2.5;

    // What the meshes cover of the edges that are there.
    if (!others.empty()) {
        std::vector<ProjectedEdge> kept;
        for (ProjectedEdge& edge : view.edges) {
            if (edge.kind == ProjectedEdge::Kind::Hidden || edge.kind == ProjectedEdge::Kind::HiddenSmooth) {
                kept.push_back(std::move(edge));
                continue;
            }
            // An edge that is seen lies on the nearest of the solids there.
            const auto seen = [&](const P3& p) {
                const float covering = mesh.about(p[0], p[1], 0)[0];
                return covering == kNothing || covering <= solid.about(p[0], p[1], 1)[0] + bias;
            };
            std::vector<P3> line;
            for (const P2& p : edge.points) line.push_back({p[0], p[1], 0.0});
            bool whole = true;
            for (std::size_t i = 0; whole && i + 1 < line.size(); ++i) {
                const int parts = 1 + static_cast<int>(std::hypot(line[i + 1][0] - line[i][0], line[i + 1][1] - line[i][1]) / cell);
                for (int k = 0; whole && k <= parts; ++k) {
                    const double t = static_cast<double>(k) / parts;
                    whole = seen({line[i][0] + (line[i + 1][0] - line[i][0]) * t, line[i][1] + (line[i + 1][1] - line[i][1]) * t, 0.0});
                }
            }
            if (whole) {
                kept.push_back(std::move(edge));
                continue;
            }
            for (std::vector<P2>& piece : pieces(line, cell, cell * 2.0, cell * 0.05, seen)) {
                ProjectedEdge part;
                part.kind = edge.kind, part.thin = edge.thin;
                part.points = std::move(piece);
                kept.push_back(std::move(part));
            }
        }
        view.edges = std::move(kept);
    }

    // The corners the triangles share, and which triangles meet at each edge.
    std::map<std::array<long long, 3>, std::uint32_t> known;
    std::vector<P3> corners;
    std::vector<std::uint32_t> index(body.size());
    for (std::size_t i = 0; i < body.size(); ++i) {
        const auto [at, added] = known.try_emplace({std::llround(body[i][0] * 200.0), std::llround(body[i][1] * 200.0), std::llround(body[i][2] * 200.0)}, static_cast<std::uint32_t>(corners.size()));
        if (added) corners.push_back(body[i]);
        index[i] = at->second;
    }
    struct Side {
        P3 normal[2]{};
        int count = 0;
    };
    std::unordered_map<std::uint64_t, Side> sides;
    sides.reserve(body.size());
    for (std::size_t i = 0; i + 2 < body.size(); i += 3) {
        const P3 &a = body[i], &b = body[i + 1], &c = body[i + 2];
        const P3 u{b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
        P3 n{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
        const double length = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        if (length < 1e-12) continue;
        for (double& k : n) k /= length;
        for (int k = 0; k < 3; ++k) {
            const std::uint32_t p = index[i + static_cast<std::size_t>(k)], q = index[i + static_cast<std::size_t>((k + 1) % 3)];
            if (p == q) continue;
            Side& side = sides[(static_cast<std::uint64_t>(std::min(p, q)) << 32) | std::max(p, q)];
            if (side.count < 2) side.normal[side.count] = n;
            ++side.count;
        }
    }
    // Sharp edges, open ones, and where the surface turns away from the eye; joined end to end.
    std::map<std::uint32_t, std::vector<std::uint32_t>> next;
    for (const auto& [key, side] : sides) {
        const P3 &n = side.normal[0], &m = side.normal[1];
        const bool drawn = side.count != 2 || n[0] * m[0] + n[1] * m[1] + n[2] * m[2] < kSharp || (n[2] > 1e-6) != (m[2] > 1e-6);
        if (!drawn) continue;
        const auto p = static_cast<std::uint32_t>(key >> 32), q = static_cast<std::uint32_t>(key & 0xffffffffu);
        next[p].push_back(q), next[q].push_back(p);
    }
    const auto seen = [&](const P3& p) { return p[2] + bias >= std::max(mesh.about(p[0], p[1], 1)[1], solid.about(p[0], p[1], 1)[1]); };
    const auto take = [&](std::uint32_t p, std::uint32_t q) {
        std::erase(next[p], q), std::erase(next[q], p);
    };
    const auto walk = [&](std::uint32_t from) {
        std::vector<P3> line{corners[from]};
        std::uint32_t at = from;
        while (!next[at].empty()) {
            // On in the direction it came, where there is a choice.
            std::uint32_t to = next[at].front();
            if (next[at].size() > 1 && line.size() > 1) {
                double best = -2.0;
                const P3 &a = line[line.size() - 2], &b = line.back();
                for (const std::uint32_t each : next[at]) {
                    const P3& c = corners[each];
                    const double l = std::sqrt(std::pow(b[0] - a[0], 2) + std::pow(b[1] - a[1], 2) + std::pow(b[2] - a[2], 2)) * std::sqrt(std::pow(c[0] - b[0], 2) + std::pow(c[1] - b[1], 2) + std::pow(c[2] - b[2], 2));
                    const double along = l < 1e-12 ? -1.0 : ((b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) + (b[2] - a[2]) * (c[2] - b[2])) / l;
                    if (along > best) best = along, to = each;
                }
            }
            take(at, to);
            line.push_back(corners[to]);
            at = to;
        }
        for (std::vector<P2>& piece : pieces(line, cell, cell * 8.0, cell * 0.35, seen)) {
            ProjectedEdge edge;
            edge.points = std::move(piece);
            view.edges.push_back(std::move(edge));
        }
    };
    std::vector<std::uint32_t> ends, rest;
    for (const auto& [corner, to] : next) (to.size() == 1 ? ends : rest).push_back(corner);
    for (const std::uint32_t each : ends) if (!next[each].empty()) walk(each);
    for (const std::uint32_t each : rest) while (!next[each].empty()) walk(each);

    if (others.empty() && view.box == std::array<double, 4>{0.0, 0.0, 0.0, 0.0}) {
        view.box = {ownLow[0], ownLow[1], ownHigh[0], ownHigh[1]};
    } else {
        view.box = {std::min(view.box[0], ownLow[0]), std::min(view.box[1], ownLow[1]), std::max(view.box[2], ownHigh[0]), std::max(view.box[3], ownHigh[1])};
    }
}

}  // namespace ctrl3d::geom
