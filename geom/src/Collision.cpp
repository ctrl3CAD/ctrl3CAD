#include "ctrl3d/geom/Collision.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <numeric>

namespace ctrl3d::geom {

namespace {

using Vec = std::array<double, 3>;

Vec sub(const Vec& a, const Vec& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec cross(const Vec& a, const Vec& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

struct Box {
    Vec low{1e300, 1e300, 1e300};
    Vec high{-1e300, -1e300, -1e300};

    void add(const Vec& p) {
        for (int k = 0; k < 3; ++k) {
            low[k] = std::min(low[k], p[k]);
            high[k] = std::max(high[k], p[k]);
        }
    }
    bool valid() const { return low[0] <= high[0]; }
    bool meets(const Box& other, double slack = 0.0) const {
        for (int k = 0; k < 3; ++k) {
            if (low[k] > other.high[k] + slack || other.low[k] > high[k] + slack) {
                return false;
            }
        }
        return true;
    }
};

// The box round a box after a placement.
Box moved(const Box& box, const core::Transform& t) {
    Box result;
    for (int corner = 0; corner < 8; ++corner) {
        result.add(t.apply({(corner & 1) != 0 ? box.high[0] : box.low[0], (corner & 2) != 0 ? box.high[1] : box.low[1],
                            (corner & 4) != 0 ? box.high[2] : box.low[2]}));
    }
    return result;
}

struct Triangle {
    Vec v[3];
    double off = 0.0;  // how far the true surface may lie from it; 0 on a flat face
    Vec normal{0.0, 0.0, 0.0};
    Vec in[3];  // it where the body is smaller by 'off' and a hair: what must cut another to collide
};

struct Node {
    Box box;
    int left = -1, right = -1;  // children, or -1 for a leaf
    int first = 0, count = 0;   // triangles of a leaf
};

// One component: its triangles in its own coordinates and a tree over them.
struct Collider {
    std::size_t triangleCount = 0, vertexCount = 0;  // of its parts of the mesh: the key it is kept under
    Box box;
    double size = 0.0;
    double off = 0.0;  // the most any of its triangles may be off
    bool built = false;
    std::vector<Vec> samples;  // a few points of each of its parts: is it wholly inside another?
    std::vector<Triangle> triangles;
    std::vector<Node> nodes;

    int build(int first, int count) {
        Node node;
        for (int i = first; i < first + count; ++i) {
            for (const Vec& p : triangles[static_cast<std::size_t>(i)].v) {
                node.box.add(p);
            }
        }
        const int index = static_cast<int>(nodes.size());
        nodes.push_back(node);
        if (count <= 4) {
            nodes[static_cast<std::size_t>(index)].first = first;
            nodes[static_cast<std::size_t>(index)].count = count;
            return index;
        }
        int axis = 0;
        for (int k = 1; k < 3; ++k) {
            if (node.box.high[k] - node.box.low[k] > node.box.high[axis] - node.box.low[axis]) {
                axis = k;
            }
        }
        const auto middle = triangles.begin() + first + count / 2;
        std::nth_element(triangles.begin() + first, middle, triangles.begin() + first + count,
                         [axis](const Triangle& a, const Triangle& b) {
                             return a.v[0][axis] + a.v[1][axis] + a.v[2][axis] <
                                    b.v[0][axis] + b.v[1][axis] + b.v[2][axis];
                         });
        const int left = build(first, count / 2);
        const int right = build(first + count / 2, count - count / 2);
        nodes[static_cast<std::size_t>(index)].left = left;
        nodes[static_cast<std::size_t>(index)].right = right;
        return index;
    }
};

// How far each triangle may lie from the true surface it stands for, read from the mesh itself: along an
// edge whose ends have the normals n0 and n1 a curve bulges e . (n1 - n0) / 8. The normals are averaged over
// the triangles of the same face that meet there at no more than a smooth surface's angle, so a flat face and
// a sharp edge give nothing. 'corners' are the triangles' vertices in the mesh, 'faces' their faces; 'most'
// is what the mesh was made to, 'hair' what flat faces may go into each other,
// 'rounding' how exact the corners are.
void measureOff(std::vector<Triangle>& triangles, const std::vector<std::array<std::uint32_t, 3>>& corners,
                const std::vector<std::uint32_t>& faces, double most, double hair, double rounding) {
    constexpr double kSmooth = 0.766;  // cos 40 degrees
    std::vector<Vec> normals(triangles.size());
    std::vector<std::pair<std::uint64_t, std::uint32_t>> meet;  // face and vertex -> a triangle there
    meet.reserve(triangles.size() * 3);
    for (std::size_t t = 0; t < triangles.size(); ++t) {
        const Triangle& tri = triangles[t];
        Vec n = cross(sub(tri.v[1], tri.v[0]), sub(tri.v[2], tri.v[0]));
        const double length = std::sqrt(dot(n, n));
        if (length > 1e-14) n = {n[0] / length, n[1] / length, n[2] / length};
        normals[t] = n;
        for (const std::uint32_t corner : corners[t]) {
            meet.emplace_back((static_cast<std::uint64_t>(faces[t]) << 32U) | corner, static_cast<std::uint32_t>(t));
        }
    }
    std::sort(meet.begin(), meet.end());
    for (std::size_t t = 0; t < triangles.size(); ++t) {
        Triangle& tri = triangles[t];
        const Vec& own = normals[t];
        Vec at[3];
        for (int k = 0; k < 3; ++k) {
            const std::uint64_t key = (static_cast<std::uint64_t>(faces[t]) << 32U) | corners[t][static_cast<std::size_t>(k)];
            Vec sum{0.0, 0.0, 0.0};
            for (auto it = std::lower_bound(meet.begin(), meet.end(), std::make_pair(key, std::uint32_t{0}));
                 it != meet.end() && it->first == key; ++it) {
                const Vec& n = normals[it->second];
                if (dot(n, own) < kSmooth) continue;
                for (int i = 0; i < 3; ++i) sum[i] += n[i];
            }
            const double length = std::sqrt(dot(sum, sum));
            at[k] = length > 1e-14 ? Vec{sum[0] / length, sum[1] / length, sum[2] / length} : own;
        }
        // The corners are rounded, and a needle's normal with them: over its length that would look like a bulge.
        double longest = 0.0, bulge = 0.0;
        for (int k = 0; k < 3; ++k) {
            const Vec edge = sub(tri.v[(k + 1) % 3], tri.v[k]);
            longest = std::max(longest, std::sqrt(dot(edge, edge)));
        }
        const Vec twice = cross(sub(tri.v[1], tri.v[0]), sub(tri.v[2], tri.v[0]));
        const double low = longest > 0.0 ? std::sqrt(dot(twice, twice)) / longest : 0.0;  // its height over the longest side
        for (int k = 0; k < 3; ++k) {
            const int next = (k + 1) % 3;
            const Vec edge = sub(tri.v[next], tri.v[k]), turn = sub(at[next], at[k]);
            const double by = std::abs(dot(edge, turn)), noise = 4.0 * rounding * std::sqrt(dot(edge, edge)) / std::max(low, 1e-9);
            bulge = std::max(bulge, (by > noise ? by : std::min(by, 1.2 * low * std::sqrt(dot(turn, turn)))) / 8.0);
        }
        // Twice: at a face's border the normals are only half as far apart as they should be.
        tri.off = std::min(2.0 * bulge, most);
        tri.normal = own;
    }
    // The body made smaller by that much: every corner moves so that each of the faces meeting there goes in by
    // its own 'off' and a hair. A hole grows and the flat face round it with it, and no face leaves its neighbours.
    using Place = std::array<long long, 3>;  // to a micrometre
    std::vector<std::pair<Place, std::uint32_t>> places;
    places.reserve(triangles.size() * 3);
    for (std::size_t t = 0; t < triangles.size(); ++t) {
        for (std::uint32_t k = 0; k < 3; ++k) {
            const Vec& p = triangles[t].v[k];
            places.emplace_back(Place{std::llround(p[0] * 1e3), std::llround(p[1] * 1e3), std::llround(p[2] * 1e3)},
                                static_cast<std::uint32_t>(t) * 3U + k);
        }
    }
    std::sort(places.begin(), places.end());
    for (std::size_t from = 0, to = 0; from < places.size(); from = to) {
        // The least squares of n . d = -by over the faces there, held down where they say nothing.
        double m[3][3] = {}, r[3] = {}, largest = 0.0;
        for (to = from; to < places.size() && places[to].first == places[from].first; ++to) {
            const Triangle& tri = triangles[places[to].second / 3U];
            const double by = tri.off + hair;
            largest = std::max(largest, by);
            for (int a = 0; a < 3; ++a) {
                for (int b = 0; b < 3; ++b) m[a][b] += tri.normal[a] * tri.normal[b];
                r[a] -= tri.normal[a] * by;
            }
        }
        for (int a = 0; a < 3; ++a) m[a][a] += 1e-3 * static_cast<double>(to - from);
        const Vec x{m[0][0], m[1][0], m[2][0]}, y{m[0][1], m[1][1], m[2][1]}, z{m[0][2], m[1][2], m[2][2]}, right{r[0], r[1], r[2]};
        const double det = dot(x, cross(y, z));
        Vec d{dot(right, cross(y, z)) / det, dot(x, cross(right, z)) / det, dot(x, cross(y, right)) / det};
        const double length = std::sqrt(dot(d, d));
        if (length > 4.0 * largest) {  // a needle's point would run away
            for (double& each : d) each *= 4.0 * largest / length;
        }
        for (std::size_t k = from; k < to; ++k) {
            Triangle& tri = triangles[places[k].second / 3U];
            const Vec& p = tri.v[places[k].second % 3U];
            tri.in[places[k].second % 3U] = {p[0] + d[0], p[1] + d[1], p[2] + d[2]};
        }
    }
}

// Whether two triangles go through each other deeper than 'depth': each
// must reach at least that far to both sides of the other's plane, and the
// pieces they cut out of the line where the planes meet must overlap by
// more than 'along'.
bool cross(const Vec (&a)[3], const Vec (&b)[3], double depth, double along) {
    const auto plane = [](const Vec (&t)[3], Vec& normal) {
        normal = cross(sub(t[1], t[0]), sub(t[2], t[0]));
        const double length = std::sqrt(dot(normal, normal));
        if (length < 1e-14) {
            return false;
        }
        normal = {normal[0] / length, normal[1] / length, normal[2] / length};
        return true;
    };
    Vec na, nb;
    if (!plane(a, na) || !plane(b, nb)) {
        return false;
    }
    double da[3], db[3];
    for (int i = 0; i < 3; ++i) {
        da[i] = dot(nb, sub(a[i], b[0]));
        db[i] = dot(na, sub(b[i], a[0]));
    }
    const auto through = [depth](const double* d) {
        return std::max({d[0], d[1], d[2]}) >= depth && std::min({d[0], d[1], d[2]}) <= -depth;
    };
    if (!through(da) || !through(db)) {
        return false;
    }
    const Vec line = cross(na, nb);
    int axis = 0;
    for (int k = 1; k < 3; ++k) {
        if (std::abs(line[k]) > std::abs(line[axis])) {
            axis = k;
        }
    }
    if (std::abs(line[axis]) < 1e-12) {
        return false;  // the planes are parallel
    }
    // Where the triangle's two crossing sides meet the other plane, along the line.
    const auto span = [axis](const Vec (&t)[3], const double* d, double& from, double& to) {
        const bool up[3] = {d[0] >= 0.0, d[1] >= 0.0, d[2] >= 0.0};
        const int lone = up[0] == up[1] ? 2 : up[0] == up[2] ? 1 : 0;
        const int others[2] = {(lone + 1) % 3, (lone + 2) % 3};
        double at[2];
        for (int k = 0; k < 2; ++k) {
            const double part = d[lone] / (d[lone] - d[others[k]]);
            at[k] = t[lone][axis] + (t[others[k]][axis] - t[lone][axis]) * part;
        }
        from = std::min(at[0], at[1]);
        to = std::max(at[0], at[1]);
    };
    double a0, a1, b0, b1;
    span(a, da, a0, a1);
    span(b, db, b0, b1);
    // More than what the rounding of a long part's mesh and place makes of edges that only touch.
    return (std::min(a1, b1) - std::max(a0, b0)) * std::sqrt(dot(line, line)) > along * std::abs(line[axis]) + 1e-3 * depth;
}

// The nearest two points of segments pq and rs: the squared distance.
double segmentGap2(const Vec& p, const Vec& q, const Vec& r, const Vec& t) {
    const Vec d1 = sub(q, p), d2 = sub(t, r), w = sub(p, r);
    const double a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, w);
    double s = 0.0, u = 0.0;
    if (a < 1e-18 && e < 1e-18) return dot(w, w);
    if (a < 1e-18) {
        u = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = dot(d1, w);
        if (e < 1e-18) {
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = dot(d1, d2), den = a * e - b * b;
            s = den > 1e-18 ? std::clamp((b * f - c * e) / den, 0.0, 1.0) : 0.0;
            u = (b * s + f) / e;
            if (u < 0.0) {
                u = 0.0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (u > 1.0) {
                u = 1.0;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    const Vec x{p[0] + d1[0] * s - r[0] - d2[0] * u, p[1] + d1[1] * s - r[1] - d2[1] * u, p[2] + d1[2] * s - r[2] - d2[2] * u};
    return dot(x, x);
}

// A point's squared distance to a triangle, when it lies over the triangle (else the edges answer).
bool overTriangle(const Vec& p, const Triangle& t, double& gap2) {
    const Vec n = cross(sub(t.v[1], t.v[0]), sub(t.v[2], t.v[0]));
    const double nn = dot(n, n);
    if (nn < 1e-18) return false;
    for (int i = 0; i < 3; ++i) {
        if (dot(cross(sub(t.v[(i + 1) % 3], t.v[i]), sub(p, t.v[i])), n) < 0.0) return false;
    }
    const double h = dot(sub(p, t.v[0]), n);
    gap2 = h * h / nn;
    return true;
}

// Whether two triangles come nearer than 'gap' (without crossing).
bool near(const Triangle& a, const Triangle& b, double gap) {
    const double g2 = gap * gap;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (segmentGap2(a.v[i], a.v[(i + 1) % 3], b.v[j], b.v[(j + 1) % 3]) < g2) return true;
        }
    }
    double d2 = 0.0;
    for (int i = 0; i < 3; ++i) {
        if (overTriangle(a.v[i], b, d2) && d2 < g2) return true;
        if (overTriangle(b.v[i], a, d2) && d2 < g2) return true;
    }
    return false;
}

// How often a line from 'p' along 'direction' goes through the triangles of a tree; 'sure' becomes false when
// it grazes an edge, where the count says nothing.
int crossings(const Collider& c, const Vec& p, const Vec& direction, bool& sure) {
    int count = 0;
    std::vector<int> stack{0};
    while (!stack.empty()) {
        const Node& node = c.nodes[static_cast<std::size_t>(stack.back())];
        stack.pop_back();
        double from = 0.0, to = 1e300;
        for (int k = 0; k < 3; ++k) {
            const double a = (node.box.low[k] - 1e-9 - p[k]) / direction[k], b = (node.box.high[k] + 1e-9 - p[k]) / direction[k];
            from = std::max(from, std::min(a, b));
            to = std::min(to, std::max(a, b));
        }
        if (from > to) continue;
        if (node.left >= 0) {
            stack.push_back(node.left);
            stack.push_back(node.right);
            continue;
        }
        for (int i = node.first; i < node.first + node.count; ++i) {
            const Triangle& t = c.triangles[static_cast<std::size_t>(i)];
            const Vec e1 = sub(t.v[1], t.v[0]), e2 = sub(t.v[2], t.v[0]), h = cross(direction, e2);
            const double det = dot(e1, h);
            if (std::abs(det) < 1e-14) continue;
            const Vec s = sub(p, t.v[0]), q = cross(s, e1);
            const double u = dot(s, h) / det, v = dot(direction, q) / det;
            if (u < -1e-9 || v < -1e-9 || u + v > 1.0 + 1e-9) continue;
            if (u < 1e-9 || v < 1e-9 || u + v > 1.0 - 1e-9) sure = false;
            if (dot(e2, q) / det > 0.0) ++count;
        }
    }
    return count;
}

// Whether a point is nearer than 'gap' to a triangle of the tree.
bool nearSurface(const Collider& c, const Vec& p, double gap) {
    Box round;
    round.add({p[0] - gap, p[1] - gap, p[2] - gap});
    round.add({p[0] + gap, p[1] + gap, p[2] + gap});
    std::vector<int> stack{0};
    while (!stack.empty()) {
        const Node& node = c.nodes[static_cast<std::size_t>(stack.back())];
        stack.pop_back();
        if (!node.box.meets(round)) continue;
        if (node.left >= 0) {
            stack.push_back(node.left);
            stack.push_back(node.right);
            continue;
        }
        for (int i = node.first; i < node.first + node.count; ++i) {
            const Triangle& t = c.triangles[static_cast<std::size_t>(i)];
            double d2 = 0.0;
            if (overTriangle(p, t, d2) && d2 < gap * gap) return true;
            for (int k = 0; k < 3; ++k) {
                if (segmentGap2(p, p, t.v[k], t.v[(k + 1) % 3]) < gap * gap) return true;
            }
        }
    }
    return false;
}

// Whether a point is well inside a closed body: a line out of it goes through the surface an odd number of times both ways.
bool inside(const Collider& c, const Vec& p, double gap) {
    for (int k = 0; k < 3; ++k) {
        if (p[k] <= c.box.low[k] + gap || p[k] >= c.box.high[k] - gap) return false;
    }
    if (nearSurface(c, p, gap)) return false;
    const Vec way{0.5377, 0.7141, 0.4482}, back{-0.5377, -0.7141, -0.4482};
    bool sure = true;
    const int out = crossings(c, p, way, sure), other = crossings(c, p, back, sure);
    return sure && out % 2 == 1 && other % 2 == 1;
}

}  // namespace

struct CollisionChecker::Impl {
    std::map<core::ComponentId, Collider> colliders;
    double clearance = 0.0;
};

void CollisionChecker::setClearance(double mm) { m_impl->clearance = std::max(0.0, mm); }
double CollisionChecker::clearance() const { return m_impl->clearance; }

CollisionChecker::CollisionChecker() : m_impl(std::make_unique<Impl>()) {}
CollisionChecker::~CollisionChecker() = default;

void CollisionChecker::clear() {
    m_impl->colliders.clear();
}

std::vector<CollisionPair> CollisionChecker::check(const Mesh& mesh, const std::vector<AssemblyPart>& parts,
                                                   const std::vector<core::Component>& shown,
                                                   const std::vector<core::Component>& now,
                                                   const std::vector<core::ComponentId>& movers,
                                                   const std::vector<CollisionPair>& ignored,
                                                   double relativeDeflection) {
    const auto placementIn = [](const std::vector<core::Component>& list, core::ComponentId id) -> const core::Transform* {
        for (const core::Component& component : list) {
            if (component.id == id) {
                return &component.placement;
            }
        }
        return nullptr;
    };
    const auto vertex = [&](std::size_t index) -> Vec {
        const std::size_t at = index * 3;
        return {mesh.positions[at], mesh.positions[at + 1], mesh.positions[at + 2]};
    };

    // The components there are to ask about, each with its box in its own
    // coordinates; triangles and trees wait until a pair comes close.
    std::map<core::ComponentId, std::pair<std::size_t, std::size_t>> sizes;
    for (const AssemblyPart& part : parts) {
        sizes[part.component].first += part.triangles;
        sizes[part.component].second += part.vertices;
    }
    std::vector<core::ComponentId> present;
    for (const auto& [id, size] : sizes) {
        const core::Transform* placed = placementIn(shown, id);
        if (placed == nullptr || placementIn(now, id) == nullptr || size.first == 0) {
            continue;
        }
        Collider& collider = m_impl->colliders[id];
        if (collider.triangleCount != size.first || collider.vertexCount != size.second || !collider.box.valid()) {
            collider = Collider{};
            collider.triangleCount = size.first;
            collider.vertexCount = size.second;
            const core::Transform inverse = placed->inverse();
            for (const AssemblyPart& part : parts) {
                if (part.component != id) {
                    continue;
                }
                const std::size_t end = std::min(part.firstVertex + part.vertices, mesh.positions.size() / 3);
                for (std::size_t v = part.firstVertex; v < end; ++v) {
                    collider.box.add(inverse.apply(vertex(v)));
                }
            }
            if (collider.box.valid()) {
                const Vec across = sub(collider.box.high, collider.box.low);
                collider.size = std::sqrt(dot(across, across));
            }
        }
        if (collider.box.valid()) {
            present.push_back(id);
        }
    }
    const auto prepare = [&](core::ComponentId id) -> Collider& {
        Collider& collider = m_impl->colliders[id];
        if (collider.built) {
            return collider;
        }
        collider.built = true;
        const core::Transform inverse = placementIn(shown, id)->inverse();
        const std::size_t all = mesh.indices.size() / 3;
        std::vector<std::array<std::uint32_t, 3>> corners;
        std::vector<std::uint32_t> faces;
        const std::size_t end3 = mesh.positions.size() / 3;
        for (const AssemblyPart& part : parts) {
            if (part.component != id) {
                continue;
            }
            const std::size_t end = std::min(part.firstTriangle + part.triangles, all);
            for (std::size_t t = part.firstTriangle; t < end; ++t) {
                Triangle triangle;
                bool whole = true;
                for (int corner = 0; corner < 3; ++corner) {
                    const std::size_t index = mesh.indices[t * 3 + static_cast<std::size_t>(corner)];
                    whole = whole && index * 3 + 2 < mesh.positions.size();
                    if (whole) {
                        triangle.v[corner] = inverse.apply(vertex(index));
                    }
                }
                if (whole) {
                    collider.triangles.push_back(triangle);
                    corners.push_back({mesh.indices[t * 3], mesh.indices[t * 3 + 1], mesh.indices[t * 3 + 2]});
                    faces.push_back(t < mesh.triangleFace.size() ? mesh.triangleFace[t] : 0U);
                }
            }
            const std::size_t vertices = part.firstVertex < end3 ? std::min(part.vertices, end3 - part.firstVertex) : 0;
            for (std::size_t k = 0; k < 4 && vertices > 0; ++k) {
                collider.samples.push_back(inverse.apply(vertex(part.firstVertex + k * (vertices - 1) / 3)));
            }
        }
        double furthest = 0.0;  // from the origin, where the mesh's single precision is worst
        for (const AssemblyPart& part : parts) {
            if (part.component != id) continue;
            for (std::size_t v = part.firstVertex; v < std::min(end3, part.firstVertex + part.vertices); ++v) {
                const Vec p = vertex(v);
                furthest = std::max({furthest, std::abs(p[0]), std::abs(p[1]), std::abs(p[2])});
            }
        }
        measureOff(collider.triangles, corners, faces, relativeDeflection * collider.size * 3.0, 0.01 + 5e-7 * collider.size, 1.2e-7 * furthest);
        for (const Triangle& triangle : collider.triangles) {
            collider.off = std::max(collider.off, triangle.off);
        }
        collider.nodes.reserve(collider.triangles.size());
        if (!collider.triangles.empty()) {
            collider.build(0, static_cast<int>(collider.triangles.size()));
        }
        return collider;
    };

    const auto isMover = [&](core::ComponentId id) {
        return movers.empty() || std::find(movers.begin(), movers.end(), id) != movers.end();
    };
    const auto isIgnored = [&](core::ComponentId a, core::ComponentId b) {
        for (const CollisionPair& pair : ignored) {
            if ((pair.a == a && pair.b == b) || (pair.a == b && pair.b == a)) {
                return true;
            }
        }
        return false;
    };

    std::map<core::ComponentId, Box> worldBoxes;
    for (const core::ComponentId id : present) {
        worldBoxes[id] = moved(m_impl->colliders[id].box, *placementIn(now, id));
    }

    std::vector<CollisionPair> result;
    for (std::size_t i = 0; i < present.size(); ++i) {
        for (std::size_t j = i + 1; j < present.size(); ++j) {
            const core::ComponentId a = present[i], b = present[j];
            const double gap = m_impl->clearance;
            if ((!isMover(a) && !isMover(b)) || isIgnored(a, b) || !worldBoxes[a].meets(worldBoxes[b], gap)) {
                continue;
            }
            Collider& first = prepare(a);
            Collider& second = prepare(b);
            if (first.nodes.empty() || second.nodes.empty()) {
                continue;
            }
            // The rounding of a large model, over what the bodies were made smaller by.
            const double hair = 0.02 + 1e-6 * (first.size + second.size);
            // b's coordinates into a's.
            const core::Transform across = placementIn(now, a)->inverse() * *placementIn(now, b);
            bool hit = false;
            std::vector<std::pair<int, int>> stack{{0, 0}};
            while (!stack.empty() && !hit) {
                const auto [na, nb] = stack.back();
                stack.pop_back();
                const Node& nodeA = first.nodes[static_cast<std::size_t>(na)];
                const Node& nodeB = second.nodes[static_cast<std::size_t>(nb)];
                if (!nodeA.box.meets(moved(nodeB.box, across), gap)) {
                    continue;
                }
                const bool leafA = nodeA.left < 0, leafB = nodeB.left < 0;
                if (leafA && leafB) {
                    for (int s = nodeB.first; s < nodeB.first + nodeB.count && !hit; ++s) {
                        Triangle other = second.triangles[static_cast<std::size_t>(s)];
                        for (int k = 0; k < 3; ++k) {
                            other.v[k] = across.apply(other.v[k]);
                            other.in[k] = across.apply(other.in[k]);
                        }
                        for (int t = nodeA.first; t < nodeA.first + nodeA.count && !hit; ++t) {
                            const Triangle& mine = first.triangles[static_cast<std::size_t>(t)];
                            // As the meshes stand they cut each other too: a thin sheet made smaller than it is thick is turned
                            // inside out.
                            hit = (cross(mine.in, other.in, hair, mine.off + other.off) && cross(mine.v, other.v, hair, mine.off + other.off)) || (gap > 0.0 && near(mine, other, gap));
                        }
                    }
                } else if (leafB || (!leafA && dot(sub(nodeA.box.high, nodeA.box.low), sub(nodeA.box.high, nodeA.box.low)) >=
                                                   dot(sub(nodeB.box.high, nodeB.box.low), sub(nodeB.box.high, nodeB.box.low)))) {
                    // The larger of the two is the one to split.
                    stack.emplace_back(nodeA.left, nb);
                    stack.emplace_back(nodeA.right, nb);
                } else {
                    stack.emplace_back(na, nodeB.left);
                    stack.emplace_back(na, nodeB.right);
                }
            }
            // Nothing cut, yet one may be wholly inside the other: a screw in a block without a hole.
            const auto swallowed = [&](const Collider& outer, const Collider& inner, const core::Transform& to) {
                if (!outer.box.meets(moved(inner.box, to))) return false;
                const double gapInside = hair + outer.off + inner.off;
                return std::any_of(inner.samples.begin(), inner.samples.end(),
                                   [&](const Vec& p) { return inside(outer, to.apply(p), gapInside); });
            };
            hit = hit || swallowed(first, second, across) || swallowed(second, first, across.inverse());
            if (hit) {
                result.push_back({a, b});
            }
        }
    }
    return result;
}

}  // namespace ctrl3d::geom
