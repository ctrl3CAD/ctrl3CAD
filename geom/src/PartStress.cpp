#include "ctrl3d/geom/PartStress.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <thread>

namespace ctrl3d::geom {

namespace {

constexpr double kPi = 3.14159265358979323846;
using V3 = std::array<double, 3>;

// A brick of eight nodes with Wilson's bending modes: one layer of them bends as a plate should.
struct Brick {
    double K[24][24]{};
    double M = 0.0;                     // volume / 8: a node's share of it
    double strain[8][6][24]{};          // at the corners, of the nodes' movement, the inner modes with them
    double D[6][6]{};

    static void shape(double x, double y, double z, const V3& h, double dN[8][3]) {
        for (int n = 0; n < 8; ++n) {
            const double a = n & 1 ? 1.0 : -1.0, b = n & 2 ? 1.0 : -1.0, c = n & 4 ? 1.0 : -1.0;
            dN[n][0] = a * (1 + b * y) * (1 + c * z) / 8.0 * 2.0 / h[0];
            dN[n][1] = b * (1 + a * x) * (1 + c * z) / 8.0 * 2.0 / h[1];
            dN[n][2] = c * (1 + a * x) * (1 + b * y) / 8.0 * 2.0 / h[2];
        }
    }
    static void strainOf(const double d[3], int column, double B[6][33]) {
        B[0][column] = d[0], B[1][column + 1] = d[1], B[2][column + 2] = d[2];
        B[3][column] = d[1], B[3][column + 1] = d[0];
        B[4][column + 1] = d[2], B[4][column + 2] = d[1];
        B[5][column] = d[2], B[5][column + 2] = d[0];
    }
    static void matrix(double x, double y, double z, const V3& h, double B[6][33]) {
        for (int i = 0; i < 6; ++i) std::fill(B[i], B[i] + 33, 0.0);
        double dN[8][3];
        shape(x, y, z, h, dN);
        for (int n = 0; n < 8; ++n) strainOf(dN[n], 3 * n, B);
        const double at[3] = {x, y, z};
        for (int m = 0; m < 3; ++m) {
            double d[3] = {0, 0, 0};
            d[m] = -2.0 * at[m] * 2.0 / h[static_cast<std::size_t>(m)];
            strainOf(d, 24 + 3 * m, B);
        }
    }
    Brick(const V3& h, const StressMaterial& m) {
        const double l = m.E * m.nu / ((1 + m.nu) * (1 - 2 * m.nu)), g = m.E / (2 * (1 + m.nu));
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) D[i][j] = l;
            D[i][i] += 2 * g, D[i + 3][i + 3] = g;
        }
        M = h[0] * h[1] * h[2] / 8.0;
        static thread_local double full[33][33];
        for (auto& row : full) std::fill(row, row + 33, 0.0);
        const double p = 1.0 / std::sqrt(3.0);
        double B[6][33], DB[6][33];
        for (int q = 0; q < 8; ++q) {
            matrix(q & 1 ? p : -p, q & 2 ? p : -p, q & 4 ? p : -p, h, B);
            for (int i = 0; i < 6; ++i)
                for (int c = 0; c < 33; ++c) {
                    DB[i][c] = 0.0;
                    for (int k = 0; k < 6; ++k) DB[i][c] += D[i][k] * B[k][c];
                }
            for (int r = 0; r < 33; ++r)
                for (int c = 0; c < 33; ++c)
                    for (int k = 0; k < 6; ++k) full[r][c] += B[k][r] * DB[k][c] * M;
        }
        // The nine inner freedoms worked out: a = -A⁻¹ C u.
        double A[9][33];
        for (int r = 0; r < 9; ++r) {
            for (int c = 0; c < 9; ++c) A[r][c] = full[24 + r][24 + c];
            for (int c = 0; c < 24; ++c) A[r][9 + c] = -full[24 + r][c];
        }
        for (int i = 0; i < 9; ++i) {
            int best = i;
            for (int r = i + 1; r < 9; ++r)
                if (std::fabs(A[r][i]) > std::fabs(A[best][i])) best = r;
            std::swap_ranges(A[i], A[i] + 33, A[best]);
            const double pivot = A[i][i];
            for (int c = 0; c < 33; ++c) A[i][c] /= pivot;
            for (int r = 0; r < 9; ++r) {
                if (r == i) continue;
                const double f = A[r][i];
                for (int c = 0; c < 33; ++c) A[r][c] -= f * A[i][c];
            }
        }
        for (int r = 0; r < 24; ++r)
            for (int c = 0; c < 24; ++c) {
                K[r][c] = full[r][c];
                for (int k = 0; k < 9; ++k) K[r][c] += full[r][24 + k] * A[k][9 + c];
            }
        for (int r = 0; r < 24; ++r)
            for (int c = 0; c < r; ++c) K[r][c] = K[c][r] = (K[r][c] + K[c][r]) / 2.0;
        for (int n = 0; n < 8; ++n) {
            matrix(n & 1 ? 1 : -1, n & 2 ? 1 : -1, n & 4 ? 1 : -1, h, B);
            for (int i = 0; i < 6; ++i)
                for (int c = 0; c < 24; ++c) {
                    strain[n][i][c] = B[i][c];
                    for (int k = 0; k < 9; ++k) strain[n][i][c] += B[i][24 + k] * A[k][9 + c];
                }
        }
    }
};

struct Grid {
    V3 low{}, h{};
    std::array<int, 3> n{};
    std::vector<int> cellAt;                 // of every place in the box: which brick, -1 none
    std::vector<std::array<int, 8>> nodes;   // of each brick
    std::vector<float> fill;
    std::vector<std::array<int, 3>> place;
    std::vector<V3> at;                      // of each node
    std::vector<std::pair<std::size_t, std::size_t>> layers;  // bricks by their k: from, to

    std::size_t index(int i, int j, int k) const { return static_cast<std::size_t>(k) * static_cast<std::size_t>(n[1]) * static_cast<std::size_t>(n[0]) + static_cast<std::size_t>(j) * static_cast<std::size_t>(n[0]) + static_cast<std::size_t>(i); }
    // The brick a point lies in, or the nearest beside it.
    int cellOf(const V3& p) const {
        int c[3];
        for (std::size_t a = 0; a < 3; ++a) c[a] = std::clamp(static_cast<int>(std::floor((p[a] - low[a]) / h[a])), 0, n[a] - 1);
        if (const int found = cellAt[index(c[0], c[1], c[2])]; found >= 0) return found;
        int best = -1;
        double least = 1e300;
        for (int dk = -1; dk <= 1; ++dk)
            for (int dj = -1; dj <= 1; ++dj)
                for (int di = -1; di <= 1; ++di) {
                    const int i = c[0] + di, j = c[1] + dj, k = c[2] + dk;
                    if (i < 0 || j < 0 || k < 0 || i >= n[0] || j >= n[1] || k >= n[2]) continue;
                    const int cell = cellAt[index(i, j, k)];
                    if (cell < 0) continue;
                    const double dx = (i + 0.5) - (p[0] - low[0]) / h[0], dy = (j + 0.5) - (p[1] - low[1]) / h[1], dz = (k + 0.5) - (p[2] - low[2]) / h[2];
                    if (const double d = dx * dx + dy * dy + dz * dz; d < least) least = d, best = cell;
                }
        return best;
    }
    // The shares of a brick's nodes at a point, kept inside it.
    std::array<double, 8> shares(int cell, const V3& p) const {
        double t[3];
        const auto& c = place[static_cast<std::size_t>(cell)];
        for (std::size_t a = 0; a < 3; ++a) t[a] = std::clamp((p[a] - low[a]) / h[a] - c[a], 0.0, 1.0);
        std::array<double, 8> out;
        for (int n_ = 0; n_ < 8; ++n_) out[static_cast<std::size_t>(n_)] = (n_ & 1 ? t[0] : 1 - t[0]) * (n_ & 2 ? t[1] : 1 - t[1]) * (n_ & 4 ? t[2] : 1 - t[2]);
        return out;
    }
};

V3 point(const Mesh& m, std::uint32_t i) { return {m.positions[3 * i], m.positions[3 * i + 1], m.positions[3 * i + 2]}; }
V3 operator-(const V3& a, const V3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
V3 cross(const V3& a, const V3& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double norm(const V3& a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

double volumeOf(const Mesh& m) {
    double six = 0.0;
    for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
        const V3 a = point(m, m.indices[t]), b = point(m, m.indices[t + 1]), c = point(m, m.indices[t + 2]), n = cross(b, c);
        six += a[0] * n[0] + a[1] * n[1] + a[2] * n[2];
    }
    return std::fabs(six) / 6.0;
}

// Rays along Z through the mesh, three by three in each brick: how much of it they are inside.
bool fillGrid(const Mesh& mesh, Grid& g) {
    constexpr int kRays = 3;
    const int rx = g.n[0] * kRays, ry = g.n[1] * kRays;
    std::vector<std::vector<std::pair<float, float>>> hits(static_cast<std::size_t>(rx) * static_cast<std::size_t>(ry));  // z, way
    const double sx = g.h[0] / kRays, sy = g.h[1] / kRays;
    // A little beside the middle, off the edges a drawing likes to have there.
    const double x0 = g.low[0] + sx * 0.50137, y0 = g.low[1] + sy * 0.49871;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        const V3 a = point(mesh, mesh.indices[t]), b = point(mesh, mesh.indices[t + 1]), c = point(mesh, mesh.indices[t + 2]);
        const double area = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
        if (std::fabs(area) < 1e-14) continue;
        const int i0 = std::max(0, static_cast<int>(std::ceil((std::min({a[0], b[0], c[0]}) - x0) / sx))), i1 = std::min(rx - 1, static_cast<int>(std::floor((std::max({a[0], b[0], c[0]}) - x0) / sx)));
        const int j0 = std::max(0, static_cast<int>(std::ceil((std::min({a[1], b[1], c[1]}) - y0) / sy))), j1 = std::min(ry - 1, static_cast<int>(std::floor((std::max({a[1], b[1], c[1]}) - y0) / sy)));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                const double x = x0 + i * sx, y = y0 + j * sy;
                const double u = ((b[0] - x) * (c[1] - y) - (c[0] - x) * (b[1] - y)) / area, v = ((c[0] - x) * (a[1] - y) - (a[0] - x) * (c[1] - y)) / area, w = 1.0 - u - v;
                if (u < 0 || v < 0 || w < 0) continue;
                hits[static_cast<std::size_t>(j) * static_cast<std::size_t>(rx) + static_cast<std::size_t>(i)].push_back({static_cast<float>(u * a[2] + v * b[2] + w * c[2]), area < 0 ? 1.0f : -1.0f});
            }
    }
    std::vector<float> full(static_cast<std::size_t>(g.n[0]) * static_cast<std::size_t>(g.n[1]) * static_cast<std::size_t>(g.n[2]), 0.0f);
    const auto add = [&](int i, int j, double from, double to) {
        const double a = (from - g.low[2]) / g.h[2], b = (to - g.low[2]) / g.h[2];
        for (int k = std::max(0, static_cast<int>(a)); k < g.n[2] && k < b; ++k) {
            const double part = std::min(b, k + 1.0) - std::max(a, static_cast<double>(k));
            if (part > 0) full[g.index(i / kRays, j / kRays, k)] += static_cast<float>(part / (kRays * kRays));
        }
    };
    for (int j = 0; j < ry; ++j)
        for (int i = 0; i < rx; ++i) {
            auto& ray = hits[static_cast<std::size_t>(j) * static_cast<std::size_t>(rx) + static_cast<std::size_t>(i)];
            std::sort(ray.begin(), ray.end());
            // Bodies fused of several may overlap: inside is where more were entered than left.
            double depth = 0.0, from = 0.0;
            for (const auto& [z, way] : ray) {
                if (depth <= 0.0 && depth + way > 0.0) from = z;
                if (depth > 0.0 && depth + way <= 0.0) add(i, j, from, z);
                depth += way;
            }
        }
    g.cellAt.assign(full.size(), -1);
    std::vector<int> nodeAt(static_cast<std::size_t>(g.n[0] + 1) * static_cast<std::size_t>(g.n[1] + 1) * static_cast<std::size_t>(g.n[2] + 1), -1);
    for (int k = 0; k < g.n[2]; ++k) {
        const std::size_t from = g.nodes.size();
        for (int j = 0; j < g.n[1]; ++j)
            for (int i = 0; i < g.n[0]; ++i) {
                const float f = full[g.index(i, j, k)];
                if (f < 0.04f) continue;
                std::array<int, 8> of;
                for (int n = 0; n < 8; ++n) {
                    const int x = i + (n & 1), y = j + (n >> 1 & 1), z = k + (n >> 2 & 1);
                    int& node = nodeAt[(static_cast<std::size_t>(z) * static_cast<std::size_t>(g.n[1] + 1) + static_cast<std::size_t>(y)) * static_cast<std::size_t>(g.n[0] + 1) + static_cast<std::size_t>(x)];
                    if (node < 0) node = static_cast<int>(g.at.size()), g.at.push_back({g.low[0] + x * g.h[0], g.low[1] + y * g.h[1], g.low[2] + z * g.h[2]});
                    of[static_cast<std::size_t>(n)] = node;
                }
                g.cellAt[g.index(i, j, k)] = static_cast<int>(g.nodes.size());
                g.nodes.push_back(of), g.fill.push_back(std::min(f, 1.0f)), g.place.push_back({i, j, k});
            }
        if (g.nodes.size() > from) g.layers.push_back({from, g.nodes.size()});
    }
    return !g.nodes.empty();
}

int workers() { return static_cast<int>(std::clamp(std::thread::hardware_concurrency(), 1u, 16u)); }

// Bricks that share nodes never at once: the layers in blocks, first the even ones, then the odd ones.
template <typename Work>
void inBlocks(const Grid& g, const Work& work) {
    const int layers = static_cast<int>(g.layers.size()), threads = std::min(workers(), std::max(1, layers / 4));
    if (threads < 2 || g.nodes.size() < 3000) {
        work(std::size_t{0}, g.nodes.size());
        return;
    }
    const int blocks = 2 * threads;
    for (int parity = 0; parity < 2; ++parity) {
        std::vector<std::thread> all;
        for (int b = parity; b < blocks; b += 2) {
            const int from = layers * b / blocks, to = layers * (b + 1) / blocks;
            if (from < to) all.emplace_back([&work, a = g.layers[static_cast<std::size_t>(from)].first, z = g.layers[static_cast<std::size_t>(to - 1)].second] { work(a, z); });
        }
        for (auto& each : all) each.join();
    }
}

using Field = std::vector<double>;

struct System {
    const Grid& g;
    const Brick& brick;
    std::vector<char> held;   // each node
    Field mass;               // each node, kg
    Field inverse;            // of the diagonal
    // The body in lumps that move as rigid ones: what a plain solver is slowest at.
    std::vector<int> lump;    // of each node
    std::vector<V3> middle;
    std::vector<double> coarse;  // its factor, a triangle row by row
    int lumps = 0;

    System(const Grid& grid, const Brick& b, std::vector<char> hold) : g(grid), brick(b), held(std::move(hold)) {
        const std::size_t nodes = g.at.size();
        inverse.assign(3 * nodes, 0.0);
        for (std::size_t e = 0; e < g.nodes.size(); ++e)
            for (std::size_t n = 0; n < 8; ++n)
                for (std::size_t a = 0; a < 3; ++a) inverse[3 * static_cast<std::size_t>(g.nodes[e][n]) + a] += g.fill[e] * brick.K[3 * n + a][3 * n + a];
        for (std::size_t n = 0; n < nodes; ++n)
            for (std::size_t a = 0; a < 3; ++a) inverse[3 * n + a] = held[n] ? 0.0 : 1.0 / inverse[3 * n + a];
        makeLumps();
    }
    void times(const Field& u, Field& out) const {
        std::fill(out.begin(), out.end(), 0.0);
        inBlocks(g, [&](std::size_t from, std::size_t to) {
            for (std::size_t e = from; e < to; ++e) {
                double x[24], y[24];
                const auto& of = g.nodes[e];
                for (std::size_t n = 0; n < 8; ++n)
                    for (std::size_t a = 0; a < 3; ++a) x[3 * n + a] = u[3 * static_cast<std::size_t>(of[n]) + a];
                for (int r = 0; r < 24; ++r) {
                    double sum = 0.0;
                    for (int c = 0; c < 24; ++c) sum += brick.K[r][c] * x[c];
                    y[r] = sum;
                }
                const double f = g.fill[e];
                for (std::size_t n = 0; n < 8; ++n)
                    for (std::size_t a = 0; a < 3; ++a) out[3 * static_cast<std::size_t>(of[n]) + a] += f * y[3 * n + a];
            }
        });
        for (std::size_t n = 0; n < held.size(); ++n)
            if (held[n]) out[3 * n] = out[3 * n + 1] = out[3 * n + 2] = 0.0;
    }
    // A node moved by its lump: (three ways, three turns).
    void rigid(std::size_t node, double T[3][6]) const {
        const V3 r = g.at[node] - middle[static_cast<std::size_t>(lump[node])];
        const double s = 1.0 / (g.h[0] + g.h[1] + g.h[2]);
        const double t[3][6] = {{1, 0, 0, 0, r[2] * s, -r[1] * s}, {0, 1, 0, -r[2] * s, 0, r[0] * s}, {0, 0, 1, r[1] * s, -r[0] * s, 0}};
        for (int i = 0; i < 3; ++i) std::copy(t[i], t[i] + 6, T[i]);
    }
    void makeLumps() {
        const int most = static_cast<int>(std::clamp<std::size_t>(g.nodes.size() / 250, 350, 800));
        int side = 4;
        std::vector<int> name;
        for (;; ++side) {
            const int a = (g.n[0] + side) / side, b = (g.n[1] + side) / side, c = (g.n[2] + side) / side;
            name.assign(static_cast<std::size_t>(a) * static_cast<std::size_t>(b) * static_cast<std::size_t>(c), -1);
            lump.assign(g.at.size(), -1), lumps = 0;
            for (std::size_t n = 0; n < g.at.size(); ++n) {
                int p[3];
                for (std::size_t x = 0; x < 3; ++x) p[x] = static_cast<int>(std::lround((g.at[n][x] - g.low[x]) / g.h[x])) / side;
                int& of = name[(static_cast<std::size_t>(p[2]) * static_cast<std::size_t>(b) + static_cast<std::size_t>(p[1])) * static_cast<std::size_t>(a) + static_cast<std::size_t>(p[0])];
                if (of < 0) of = lumps++;
                lump[n] = of;
            }
            if (lumps <= most) break;
        }
        middle.assign(static_cast<std::size_t>(lumps), V3{});
        std::vector<int> count(static_cast<std::size_t>(lumps), 0);
        for (std::size_t n = 0; n < g.at.size(); ++n) {
            auto& m = middle[static_cast<std::size_t>(lump[n])];
            for (std::size_t a = 0; a < 3; ++a) m[a] += g.at[n][a];
            ++count[static_cast<std::size_t>(lump[n])];
        }
        for (std::size_t l = 0; l < middle.size(); ++l)
            for (double& a : middle[l]) a /= count[l];
        const std::size_t N = 6 * static_cast<std::size_t>(lumps);
        std::vector<double> A(N * N, 0.0);
        for (std::size_t e = 0; e < g.nodes.size(); ++e) {
            double T[8][3][6];
            for (std::size_t n = 0; n < 8; ++n) rigid(static_cast<std::size_t>(g.nodes[e][n]), T[n]);
            for (std::size_t p = 0; p < 8; ++p) {
                const auto P = static_cast<std::size_t>(g.nodes[e][p]);
                if (held[P]) continue;
                for (std::size_t q = 0; q < 8; ++q) {
                    const auto Q = static_cast<std::size_t>(g.nodes[e][q]);
                    if (held[Q]) continue;
                    double KT[3][6]{};
                    for (std::size_t i = 0; i < 3; ++i)
                        for (std::size_t j = 0; j < 3; ++j)
                            for (int c = 0; c < 6; ++c) KT[i][c] += g.fill[e] * brick.K[3 * p + i][3 * q + j] * T[q][j][c];
                    const std::size_t R = 6 * static_cast<std::size_t>(lump[P]), C = 6 * static_cast<std::size_t>(lump[Q]);
                    for (std::size_t r = 0; r < 6; ++r)
                        for (std::size_t c = 0; c < 6; ++c)
                            for (std::size_t i = 0; i < 3; ++i) A[(R + r) * N + C + c] += T[p][i][r] * KT[i][c];
                }
            }
        }
        // Cholesky; a freedom nothing holds is left out.
        double big = 0.0;
        for (std::size_t i = 0; i < N; ++i) big = std::max(big, A[i * N + i]);
        for (std::size_t j = 0; j < N; ++j) {
            double* const J = &A[j * N];
            double d = J[j];
            for (std::size_t k = 0; k < j; ++k) d -= J[k] * J[k];
            const bool dead = d < 1e-9 * big;
            J[j] = dead ? 0.0 : std::sqrt(d);
            for (std::size_t i = j + 1; i < N; ++i) {
                double* const I = &A[i * N];
                if (dead) {
                    I[j] = 0.0;
                    continue;
                }
                double s = I[j];
                for (std::size_t k = 0; k < j; ++k) s -= I[k] * J[k];
                I[j] = s / J[j];
            }
        }
        coarse = std::move(A);
    }
    void ease(const Field& r, Field& z) const {
        for (std::size_t i = 0; i < r.size(); ++i) z[i] = r[i] * inverse[i];
        const std::size_t N = 6 * static_cast<std::size_t>(lumps);
        std::vector<double> c(N, 0.0);
        double T[3][6];
        for (std::size_t n = 0; n < held.size(); ++n) {
            if (held[n]) continue;
            rigid(n, T);
            double* const at = &c[6 * static_cast<std::size_t>(lump[n])];
            for (std::size_t i = 0; i < 3; ++i)
                for (int k = 0; k < 6; ++k) at[k] += T[i][k] * r[3 * n + i];
        }
        for (std::size_t i = 0; i < N; ++i) {
            const double* const I = &coarse[i * N];
            double s = c[i];
            for (std::size_t k = 0; k < i; ++k) s -= I[k] * c[k];
            c[i] = I[i] > 0.0 ? s / I[i] : 0.0;
        }
        for (std::size_t i = N; i-- > 0;) {
            const double d = coarse[i * N + i];
            c[i] = d > 0.0 ? c[i] / d : 0.0;
            const double* const I = &coarse[i * N];
            for (std::size_t k = 0; k < i; ++k) c[k] -= I[k] * c[i];
        }
        for (std::size_t n = 0; n < held.size(); ++n) {
            if (held[n]) continue;
            rigid(n, T);
            const double* const at = &c[6 * static_cast<std::size_t>(lump[n])];
            for (std::size_t i = 0; i < 3; ++i)
                for (int k = 0; k < 6; ++k) z[3 * n + i] += T[i][k] * at[k];
        }
    }
    // K u = f by conjugate gradients, from the u given. How many steps, -1 stopped, -2 it does not close.
    int solve(const Field& f, Field& u, double tolerance, const std::function<bool(double)>& progress) const {
        const std::size_t n = f.size();
        Field r(n), z(n), p(n), q(n);
        times(u, q);
        double whole = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            const double b = held[i / 3] ? 0.0 : f[i];
            r[i] = b - q[i], whole += b * b;
        }
        if (whole <= 0.0) return 0;
        ease(r, z);
        p = z;
        double rz = std::inner_product(r.begin(), r.end(), z.begin(), 0.0);
        constexpr int kMost = 6000;
        for (int step = 1; step <= kMost; ++step) {
            times(p, q);
            const double pq = std::inner_product(p.begin(), p.end(), q.begin(), 0.0);
            if (!(pq > 0.0)) return std::sqrt(std::inner_product(r.begin(), r.end(), r.begin(), 0.0) / whole) < 1e-3 ? step : -2;
            const double a = rz / pq;
            double left = 0.0;
            for (std::size_t i = 0; i < n; ++i) u[i] += a * p[i], r[i] -= a * q[i], left += r[i] * r[i];
            const double part = std::sqrt(left / whole);
            if (part < tolerance) return step;
            if (progress && step % 10 == 0 && !progress(std::clamp(std::log(part) / std::log(tolerance), 0.0, 1.0))) return -1;
            ease(r, z);
            const double next = std::inner_product(r.begin(), r.end(), z.begin(), 0.0);
            const double b = next / rz;
            rz = next;
            for (std::size_t i = 0; i < n; ++i) p[i] = z[i] + b * p[i];
        }
        return -2;
    }
};

// Points over a face, no farther apart than 'step', each with its area and the way out.
template <typename Give>
void overFaces(const Mesh& mesh, const std::vector<std::uint32_t>& faces, double step, const Give& give) {
    for (std::size_t t = 0; 3 * t + 2 < mesh.indices.size(); ++t) {
        if (t >= mesh.triangleFace.size() || std::find(faces.begin(), faces.end(), mesh.triangleFace[t]) == faces.end()) continue;
        const V3 a = point(mesh, mesh.indices[3 * t]), b = point(mesh, mesh.indices[3 * t + 1]), c = point(mesh, mesh.indices[3 * t + 2]);
        const V3 n = cross(b - a, c - a);
        const double twice = norm(n);
        if (twice < 1e-12) continue;
        const int m = std::clamp(static_cast<int>(std::ceil(std::max({norm(b - a), norm(c - a), norm(c - b)}) / step)), 1, 400);
        const V3 way{n[0] / twice, n[1] / twice, n[2] / twice};
        for (int i = 0; i < m; ++i)
            for (int j = 0; j < m - i; ++j)
                for (int flip = 0; flip < (i + j < m - 1 ? 2 : 1); ++flip) {
                    const double u = (i + (flip ? 2.0 : 1.0) / 3.0) / m, v = (j + (flip ? 2.0 : 1.0) / 3.0) / m;
                    give(V3{a[0] + u * (b[0] - a[0]) + v * (c[0] - a[0]), a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1]), a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2])}, twice / 2.0 / (m * m), way);
                }
    }
}

double equivalent(const std::array<double, 6>& s) {
    return std::sqrt(std::max(0.0, 0.5 * ((s[0] - s[1]) * (s[0] - s[1]) + (s[1] - s[2]) * (s[1] - s[2]) + (s[2] - s[0]) * (s[2] - s[0])) + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])));
}

// The eigenvectors of a small symmetric matrix by Jacobi's turns, the values falling out on its diagonal.
void turnToDiagonal(std::vector<double>& A, std::vector<double>& V, std::size_t n) {
    V.assign(n * n, 0.0);
    for (std::size_t i = 0; i < n; ++i) V[i * n + i] = 1.0;
    for (int sweep = 0; sweep < 60; ++sweep) {
        double off = 0.0, all = 0.0;
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < n; ++j) (i == j ? all : off) += A[i * n + j] * A[i * n + j];
        if (off < 1e-24 * all) break;
        for (std::size_t p = 0; p < n; ++p)
            for (std::size_t q = p + 1; q < n; ++q) {
                if (std::fabs(A[p * n + q]) < 1e-300) continue;
                const double theta = (A[q * n + q] - A[p * n + p]) / (2.0 * A[p * n + q]);
                const double t = (theta >= 0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1.0)), c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
                for (std::size_t k = 0; k < n; ++k) {
                    const double a = A[k * n + p], b = A[k * n + q];
                    A[k * n + p] = c * a - s * b, A[k * n + q] = s * a + c * b;
                }
                for (std::size_t k = 0; k < n; ++k) {
                    const double a = A[p * n + k], b = A[q * n + k];
                    A[p * n + k] = c * a - s * b, A[q * n + k] = s * a + c * b;
                }
                for (std::size_t k = 0; k < n; ++k) {
                    const double a = V[k * n + p], b = V[k * n + q];
                    V[k * n + p] = c * a - s * b, V[k * n + q] = s * a + c * b;
                }
            }
    }
}

// The stresses in the bricks stiffen what is pulled and soften what is pressed: K u = -G u / factor.
struct Softened {
    const Grid& g;
    std::vector<std::array<float, 36>> of;  // each brick's, the lower triangle of 8 by 8

    Softened(const Grid& grid, const Brick& brick, const Field& u) : g(grid), of(grid.nodes.size()) {
        const double p = 1.0 / std::sqrt(3.0);
        double dN[8][8][3], N[8][8];
        for (int q = 0; q < 8; ++q) {
            const double x = q & 1 ? p : -p, y = q & 2 ? p : -p, z = q & 4 ? p : -p;
            Brick::shape(x, y, z, g.h, dN[q]);
            for (int n = 0; n < 8; ++n) N[q][n] = (1 + (n & 1 ? x : -x)) * (1 + (n & 2 ? y : -y)) * (1 + (n & 4 ? z : -z)) / 8.0;
        }
        for (std::size_t e = 0; e < of.size(); ++e) {
            double x[24], corner[8][6]{};
            for (std::size_t n = 0; n < 8; ++n)
                for (std::size_t a = 0; a < 3; ++a) x[3 * n + a] = u[3 * static_cast<std::size_t>(g.nodes[e][n]) + a];
            for (int n = 0; n < 8; ++n) {
                double strain[6]{};
                for (int i = 0; i < 6; ++i)
                    for (int c = 0; c < 24; ++c) strain[i] += brick.strain[n][i][c] * x[c];
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 6; ++j) corner[n][i] += brick.D[i][j] * strain[j];
            }
            double G[36]{};
            for (int q = 0; q < 8; ++q) {
                double s[6]{};
                for (int n = 0; n < 8; ++n)
                    for (int i = 0; i < 6; ++i) s[i] += N[q][n] * corner[n][i];
                for (int a = 0, at = 0; a < 8; ++a) {
                    const double* const d = dN[q][a];
                    const double t[3] = {s[0] * d[0] + s[3] * d[1] + s[5] * d[2], s[3] * d[0] + s[1] * d[1] + s[4] * d[2], s[5] * d[0] + s[4] * d[1] + s[2] * d[2]};
                    for (int b = 0; b <= a; ++b, ++at) G[at] += (t[0] * dN[q][b][0] + t[1] * dN[q][b][1] + t[2] * dN[q][b][2]) * brick.M;
                }
            }
            for (std::size_t i = 0; i < 36; ++i) of[e][i] = static_cast<float>(-G[i] * g.fill[e]);
        }
    }
    void times(const Field& u, const std::vector<char>& held, Field& out) const {
        std::fill(out.begin(), out.end(), 0.0);
        inBlocks(g, [&](std::size_t from, std::size_t to) {
            for (std::size_t e = from; e < to; ++e)
                for (std::size_t a = 0, at = 0; a < 8; ++a)
                    for (std::size_t b = 0; b <= a; ++b, ++at) {
                        const std::size_t A = 3 * static_cast<std::size_t>(g.nodes[e][a]), B = 3 * static_cast<std::size_t>(g.nodes[e][b]);
                        for (std::size_t i = 0; i < 3; ++i) {
                            out[A + i] += of[e][at] * u[B + i];
                            if (a != b) out[B + i] += of[e][at] * u[A + i];
                        }
                    }
        });
        for (std::size_t n = 0; n < held.size(); ++n)
            if (held[n]) out[3 * n] = out[3 * n + 1] = out[3 * n + 2] = 0.0;
    }
};

}  // namespace

const std::vector<StressSteel>& stressMaterials() {
    static const std::vector<StressSteel> all = {{"S235", {210000, 0.3, 7.85}, 235},          {"S355", {210000, 0.3, 7.85}, 355},          {"C45E+QT", {210000, 0.3, 7.85}, 430},
                                                 {"42CrMo4+QT", {210000, 0.3, 7.85}, 750},    {"1.4301", {200000, 0.3, 7.9}, 210},         {"EN AW-6060-T66", {70000, 0.33, 2.7}, 160},
                                                 {"EN AW-6082-T6", {70000, 0.33, 2.7}, 250},  {"EN AW-7075-T6", {71000, 0.33, 2.8}, 460},  {"EN-GJS-400-15", {169000, 0.275, 7.1}, 250},
                                                 {"EN-GJL-250", {110000, 0.26, 7.2}, 125},    {"POM", {2800, 0.35, 1.41}, 60},             {"PA6", {1700, 0.39, 1.14}, 45},
                                                 {"PLA", {3300, 0.36, 1.24}, 45},             {"ABS", {2200, 0.35, 1.04}, 35},             {"PETG", {2000, 0.38, 1.27}, 42}};
    return all;
}

std::uint32_t faceNear(const Mesh& mesh, const std::array<double, 3>& p) {
    double least = 1e300;
    std::uint32_t best = 0;
    for (std::size_t t = 0; 3 * t + 2 < mesh.indices.size() && t < mesh.triangleFace.size(); ++t) {
        const V3 a = point(mesh, mesh.indices[3 * t]), ab = point(mesh, mesh.indices[3 * t + 1]) - a, ac = point(mesh, mesh.indices[3 * t + 2]) - a, ap = p - a;
        const auto dot = [](const V3& x, const V3& y) { return x[0] * y[0] + x[1] * y[1] + x[2] * y[2]; };
        // Nearest point of the triangle: inside it, else on its nearest edge.
        const double d00 = dot(ab, ab), d01 = dot(ab, ac), d11 = dot(ac, ac), d20 = dot(ap, ab), d21 = dot(ap, ac), low = d00 * d11 - d01 * d01;
        double u = low > 0 ? (d11 * d20 - d01 * d21) / low : -1, v = low > 0 ? (d00 * d21 - d01 * d20) / low : -1;
        const auto far = [&](double x, double y) {
            const V3 q{ap[0] - x * ab[0] - y * ac[0], ap[1] - x * ab[1] - y * ac[1], ap[2] - x * ab[2] - y * ac[2]};
            return dot(q, q);
        };
        double d;
        if (u >= 0 && v >= 0 && u + v <= 1) {
            d = far(u, v);
        } else {
            const double e = std::clamp(d00 > 0 ? d20 / d00 : 0.0, 0.0, 1.0), f = std::clamp(d11 > 0 ? d21 / d11 : 0.0, 0.0, 1.0), l = d00 - 2 * d01 + d11, w = std::clamp(l > 0 ? (d00 - d01 - d20 + d21) / l : 0.0, 0.0, 1.0);
            d = std::min({far(e, 0), far(0, f), far(1 - w, w)});
        }
        if (d < least) least = d, best = mesh.triangleFace[t];
    }
    return best;
}

Mesh stressMesh(const Mesh& mesh, int cells) {
    double edge = 1.2 * std::cbrt(volumeOf(mesh) / std::max(cells, 500)), area = 0.0;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) area += norm(cross(point(mesh, mesh.indices[t + 1]) - point(mesh, mesh.indices[t]), point(mesh, mesh.indices[t + 2]) - point(mesh, mesh.indices[t]))) / 2.0;
    edge = std::max(edge, std::sqrt(area / 150000.0));
    if (!(edge > 0.0)) return mesh;
    Mesh out = mesh;
    for (int round = 0; round < 12; ++round) {
        // Every edge too long halved; both its triangles do that alike, so that no gap opens.
        std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> halves;
        const auto half = [&](std::uint32_t a, std::uint32_t b) -> std::int64_t {
            const V3 p = point(out, a), q = point(out, b);
            if (norm(q - p) <= edge) return -1;
            const auto [at, fresh] = halves.try_emplace({std::min(a, b), std::max(a, b)}, static_cast<std::uint32_t>(out.positions.size() / 3));
            if (fresh)
                for (std::size_t i = 0; i < 3; ++i) out.positions.push_back(static_cast<float>((p[i] + q[i]) / 2.0));
            return at->second;
        };
        std::vector<std::uint32_t> indices, faces;
        const auto add = [&](std::size_t t, std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            indices.insert(indices.end(), {a, b, c});
            faces.push_back(t < out.triangleFace.size() ? out.triangleFace[t] : 0u);
        };
        for (std::size_t t = 0; 3 * t + 2 < out.indices.size(); ++t) {
            std::uint32_t v[3] = {out.indices[3 * t], out.indices[3 * t + 1], out.indices[3 * t + 2]};
            std::int64_t m[3] = {half(v[0], v[1]), half(v[1], v[2]), half(v[2], v[0])};
            const int many = (m[0] >= 0) + (m[1] >= 0) + (m[2] >= 0);
            const auto M = [&](int i) { return static_cast<std::uint32_t>(m[i]); };
            if (many == 0) {
                add(t, v[0], v[1], v[2]);
            } else if (many == 3) {
                add(t, v[0], M(0), M(2)), add(t, M(0), v[1], M(1)), add(t, M(2), M(1), v[2]), add(t, M(0), M(1), M(2));
            } else {
                // Turned so that the first edge is halved, and with two of them the second as well.
                while (m[0] < 0 || (many == 2 && m[1] < 0)) std::rotate(v, v + 1, v + 3), std::rotate(m, m + 1, m + 3);
                if (many == 1) add(t, v[0], M(0), v[2]), add(t, M(0), v[1], v[2]);
                else add(t, M(0), v[1], M(1)), add(t, v[0], M(0), v[2]), add(t, M(0), M(1), v[2]);
            }
        }
        out.indices = std::move(indices), out.triangleFace = std::move(faces);
        if (halves.empty()) break;
    }
    return out;
}

StressResult partStress(const Mesh& mesh, const StressInput& in) {
    StressResult out;
    const auto fail = [&](const char* why) {
        out.error = why;
        return out;
    };
    if (mesh.empty()) return fail("there is no body");
    if (in.held.empty()) return fail("no face is held");
    const double volume = volumeOf(mesh);
    if (volume <= 0.0) return fail("the body is not closed");
    Grid g;
    V3 high{-1e300, -1e300, -1e300};
    g.low = {1e300, 1e300, 1e300};
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) g.low[i % 3] = std::min<double>(g.low[i % 3], mesh.positions[i]), high[i % 3] = std::max<double>(high[i % 3], mesh.positions[i]);
    double edge = std::cbrt(volume / std::clamp(in.cells, 500, 2000000));
    const auto sized = [&] {
        double all = 1.0;
        for (std::size_t a = 0; a < 3; ++a) g.n[a] = std::max(2, static_cast<int>(std::ceil((high[a] - g.low[a]) / edge - 1e-6))), g.h[a] = (high[a] - g.low[a]) / g.n[a], all *= g.n[a];
        return all;
    };
    while (sized() > 6e7) edge *= 1.1;
    if (!fillGrid(mesh, g)) return fail("the body is thinner than the grid is fine");
    out.cells = static_cast<int>(g.nodes.size()), out.cell = std::max({g.h[0], g.h[1], g.h[2]});
    out.mass = volume * in.material.density * 1e-6;
    const Brick brick(g.h, in.material);
    const double least = std::min({g.h[0], g.h[1], g.h[2]});

    std::vector<char> held(g.at.size(), 0);
    std::size_t holds = 0;
    overFaces(mesh, in.held, least / 3.0, [&](const V3& p, double, const V3& way) {
        const V3 inside{p[0] - way[0] * 0.05 * least, p[1] - way[1] * 0.05 * least, p[2] - way[2] * 0.05 * least};
        const int cell = g.cellOf(inside);
        if (cell < 0) return;
        const auto part = g.shares(cell, inside);
        const int node = g.nodes[static_cast<std::size_t>(cell)][static_cast<std::size_t>(std::max_element(part.begin(), part.end()) - part.begin())];
        if (!held[static_cast<std::size_t>(node)]) held[static_cast<std::size_t>(node)] = 1, ++holds;
    });
    if (holds < 3) return fail("the held faces are smaller than the grid is fine");
    const System system(g, brick, held);
    const std::size_t dofs = 3 * g.at.size();
    Field mass(g.at.size(), 0.0);
    for (std::size_t e = 0; e < g.nodes.size(); ++e)
        for (const int n : g.nodes[e]) mass[static_cast<std::size_t>(n)] += g.fill[e] * brick.M * in.material.density * 1e-6;

    // What a field of the nodes is at the mesh's points.
    const std::size_t points = mesh.positions.size() / 3;
    std::vector<V3> out3(points);
    {
        // Every point a little inwards, against its triangles.
        for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
            const V3 n = cross(point(mesh, mesh.indices[t + 1]) - point(mesh, mesh.indices[t]), point(mesh, mesh.indices[t + 2]) - point(mesh, mesh.indices[t]));
            for (std::size_t k = 0; k < 3; ++k)
                for (std::size_t a = 0; a < 3; ++a) out3[mesh.indices[t + k]][a] += n[a];
        }
    }
    std::vector<int> cellOf(points);
    std::vector<std::array<double, 8>> partOf(points);
    for (std::size_t i = 0; i < points; ++i) {
        const double l = std::max(norm(out3[i]), 1e-30);
        V3 p = point(mesh, static_cast<std::uint32_t>(i));
        for (std::size_t a = 0; a < 3; ++a) p[a] -= out3[i][a] / l * 0.02 * least;
        cellOf[i] = g.cellOf(p);
        if (cellOf[i] >= 0) partOf[i] = g.shares(cellOf[i], p);
    }
    const auto movedOf = [&](const Field& u) {
        std::vector<float> moved(3 * points, 0.0f);
        for (std::size_t i = 0; i < points; ++i) {
            if (cellOf[i] < 0) continue;
            for (std::size_t a = 0; a < 3; ++a) {
                double sum = 0.0;
                for (std::size_t n = 0; n < 8; ++n) sum += partOf[i][n] * u[3 * static_cast<std::size_t>(g.nodes[static_cast<std::size_t>(cellOf[i])][n]) + a];
                moved[3 * i + a] = static_cast<float>(sum);
            }
        }
        return moved;
    };

    if (in.modes > 0) {
        // Shapes bent over and over into those their own inertia bends them, kept apart from each other.
        const std::size_t want = static_cast<std::size_t>(std::min(in.modes, 20)), m = want + 4;
        std::vector<Field> X(m, Field(dofs, 0.0));
        unsigned seed = 12345;
        for (std::size_t j = 0; j < m; ++j)
            for (std::size_t n = 0; n < g.at.size(); ++n)
                for (std::size_t a = 0; a < 3; ++a) {
                    seed = seed * 1103515245u + 12345u;
                    const double t = 1.0 + (g.at[n][(a + 1 + j) % 3] - g.low[(a + 1 + j) % 3]) / (g.h[(a + 1 + j) % 3] * g.n[(a + 1 + j) % 3]) * static_cast<double>(j);
                    X[j][3 * n + a] = held[n] ? 0.0 : (j % 3 == a ? t : 0.1) + 0.3 * ((seed >> 16 & 1023) / 1023.0 - 0.5);
                }
        std::vector<double> before(want, 0.0);
        constexpr int kRounds = 14;
        for (int round = 0; round < kRounds; ++round) {
            std::vector<Field> Y(m, Field(dofs, 0.0));
            for (std::size_t j = 0; j < m; ++j) {
                Field f(dofs);
                for (std::size_t i = 0; i < dofs; ++i) f[i] = mass[i / 3] * X[j][i];
                if (round > 0) {
                    for (std::size_t i = 0; i < dofs; ++i) Y[j][i] = X[j][i] / std::max(j < want ? before[j] : before.back(), 1e-30);
                }
                const int steps = system.solve(f, Y[j], round < 2 ? 1e-3 : 1e-5, {});
                if (steps < 0) return fail("the equations could not be solved: is every piece of the body held?");
                out.steps += steps;
                if (in.progress && !in.progress((round + static_cast<double>(j) / static_cast<double>(m)) / kRounds)) return fail("stopped");
            }
            // Rayleigh and Ritz: K and M among the shapes, both to a diagonal.
            std::vector<double> A(m * m), B(m * m);
            Field KY(dofs);
            for (std::size_t i = 0; i < m; ++i) {
                system.times(Y[i], KY);
                for (std::size_t j = 0; j < m; ++j) {
                    A[i * m + j] = std::inner_product(KY.begin(), KY.end(), Y[j].begin(), 0.0);
                    double s = 0.0;
                    for (std::size_t d = 0; d < dofs; ++d) s += mass[d / 3] * Y[i][d] * Y[j][d];
                    B[i * m + j] = s;
                }
            }
            std::vector<double> Q, W;
            std::vector<double> scale(m);
            for (std::size_t i = 0; i < m; ++i) scale[i] = 1.0 / std::sqrt(std::max(B[i * m + i], 1e-300));
            for (std::size_t i = 0; i < m; ++i)
                for (std::size_t j = 0; j < m; ++j) A[i * m + j] *= scale[i] * scale[j], B[i * m + j] *= scale[i] * scale[j];
            turnToDiagonal(B, Q, m);
            // C = B^-1/2 A B^-1/2
            std::vector<double> S(m * m), C(m * m, 0.0);
            for (std::size_t i = 0; i < m; ++i)
                for (std::size_t j = 0; j < m; ++j) S[i * m + j] = Q[i * m + j] / std::sqrt(std::max(B[j * m + j], 1e-12));
            for (std::size_t i = 0; i < m; ++i)
                for (std::size_t j = 0; j < m; ++j)
                    for (std::size_t k = 0; k < m; ++k)
                        for (std::size_t l = 0; l < m; ++l) C[i * m + j] += S[k * m + i] * A[k * m + l] * S[l * m + j];
            turnToDiagonal(C, W, m);
            std::vector<std::size_t> order(m);
            std::iota(order.begin(), order.end(), std::size_t{0});
            std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return C[a * m + a] < C[b * m + b]; });
            for (std::size_t j = 0; j < m; ++j) {
                std::fill(X[j].begin(), X[j].end(), 0.0);
                for (std::size_t k = 0; k < m; ++k) {
                    double c = 0.0;
                    for (std::size_t l = 0; l < m; ++l) c += S[k * m + l] * W[l * m + order[j]];
                    c *= scale[k];
                    for (std::size_t d = 0; d < dofs; ++d) X[j][d] += c * Y[k][d];
                }
            }
            double change = 0.0;
            for (std::size_t j = 0; j < want; ++j) {
                const double value = C[order[j] * m + order[j]];
                change = std::max(change, std::fabs(value - before[j]) / std::max(value, 1e-300));
                before[j] = value;
            }
            if (change < 1e-4) break;
        }
        for (std::size_t j = 0; j < want; ++j) {
            out.frequencies.push_back(std::sqrt(std::max(before[j], 0.0) * 1000.0) / (2.0 * kPi));  // N/mm over kg is 1000/s²
            auto shape = movedOf(X[j]);
            float big = 1e-30f;
            for (std::size_t i = 0; i < points; ++i) big = std::max(big, std::hypot(shape[3 * i], shape[3 * i + 1], shape[3 * i + 2]));
            for (float& each : shape) each /= big;
            out.shapes.push_back(std::move(shape));
        }
        if (in.progress) in.progress(1.0);
        return out;
    }

    Field f(dofs, 0.0);
    const auto put = [&](const V3& p, const V3& force) {
        const int cell = g.cellOf(p);
        if (cell < 0) return;
        const auto part = g.shares(cell, p);
        for (std::size_t n = 0; n < 8; ++n)
            for (std::size_t a = 0; a < 3; ++a) f[3 * static_cast<std::size_t>(g.nodes[static_cast<std::size_t>(cell)][n]) + a] += part[n] * force[a];
        for (std::size_t a = 0; a < 3; ++a) out.applied[a] += force[a];
    };
    for (const StressLoad& load : in.loads) {
        double area = 0.0;
        overFaces(mesh, load.faces, 1e30, [&](const V3&, double each, const V3&) { area += each; });
        if (area <= 0.0) return fail("a load's face is not on this body");
        overFaces(mesh, load.faces, least / 2.0, [&](const V3& p, double each, const V3& way) {
            const V3 inside{p[0] - way[0] * 0.05 * least, p[1] - way[1] * 0.05 * least, p[2] - way[2] * 0.05 * least};
            put(inside, {load.force[0] * each / area - way[0] * load.pressure * each, load.force[1] * each / area - way[1] * load.pressure * each, load.force[2] * each / area - way[2] * load.pressure * each});
        });
    }
    if (norm(in.gravity) > 0.0) {
        for (std::size_t n = 0; n < mass.size(); ++n)
            for (std::size_t a = 0; a < 3; ++a) f[3 * n + a] += mass[n] * in.gravity[a], out.applied[a] += mass[n] * in.gravity[a];
    }
    if (std::all_of(f.begin(), f.end(), [](double each) { return each == 0.0; })) return fail("there is no load");
    Field u(dofs, 0.0);
    const double own = in.buckles > 0 ? 0.1 : 1.0;  // the stresses' part of the whole work
    out.steps = system.solve(f, u, 1e-7, in.progress ? [&](double part) { return in.progress(own * part); } : std::function<bool(double)>{});
    if (out.steps == -1) return fail("stopped");
    if (out.steps < 0) return fail("the equations could not be solved: is every piece of the body held?");

    // Stresses at the bricks' corners, a node's from the full bricks round it.
    std::vector<std::array<double, 6>> stress(g.at.size());
    Field weight(g.at.size(), 0.0);
    for (std::size_t e = 0; e < g.nodes.size(); ++e) {
        const double share = g.fill[e] > 0.4f ? g.fill[e] : 1e-6;
        double x[24];
        for (std::size_t n = 0; n < 8; ++n)
            for (std::size_t a = 0; a < 3; ++a) x[3 * n + a] = u[3 * static_cast<std::size_t>(g.nodes[e][n]) + a];
        for (std::size_t n = 0; n < 8; ++n) {
            double strain[6]{};
            for (int i = 0; i < 6; ++i)
                for (int c = 0; c < 24; ++c) strain[i] += brick.strain[n][i][c] * x[c];
            const auto node = static_cast<std::size_t>(g.nodes[e][n]);
            for (std::size_t i = 0; i < 6; ++i) {
                double s = 0.0;
                for (int j = 0; j < 6; ++j) s += brick.D[i][j] * strain[j];
                stress[node][i] += share * s;
            }
            weight[node] += share;
        }
    }
    for (std::size_t n = 0; n < stress.size(); ++n)
        for (double& s : stress[n]) s /= std::max(weight[n], 1e-30);
    out.moved = movedOf(u);
    out.stress.assign(points, 0.0f);
    // How near a point is to what is held: within a brick and a half.
    std::vector<char> beside(g.at.size(), 0);
    for (std::size_t e = 0; e < g.nodes.size(); ++e) {
        const bool any = std::any_of(g.nodes[e].begin(), g.nodes[e].end(), [&](int n) { return held[static_cast<std::size_t>(n)] != 0; });
        if (any) for (const int n : g.nodes[e]) beside[static_cast<std::size_t>(n)] = 1;
    }
    for (std::size_t i = 0; i < points; ++i) {
        if (cellOf[i] < 0) continue;
        std::array<double, 6> s{};
        bool near = false;
        for (std::size_t n = 0; n < 8; ++n) {
            const auto node = static_cast<std::size_t>(g.nodes[static_cast<std::size_t>(cellOf[i])][n]);
            near = near || beside[node] != 0;
            for (std::size_t k = 0; k < 6; ++k) s[k] += partOf[i][n] * stress[node][k];
        }
        const double value = equivalent(s), far = std::hypot(out.moved[3 * i], out.moved[3 * i + 1], out.moved[3 * i + 2]);
        out.stress[i] = static_cast<float>(value);
        const V3 p = point(mesh, static_cast<std::uint32_t>(i));
        if (value > out.worst) out.worst = value, out.worstAt = p;
        if (!near && value > out.worstAway) out.worstAway = value, out.worstAwayAt = p;
        if (far > out.largest) out.largest = far, out.largestAt = p;
    }
    if (in.buckles > 0) {
        // The shapes the stresses bend most, over and over. A body that is pulled here and pressed there
        // has some that buckle under the loads turned round as well: they come out below zero.
        const Softened soft(g, brick, u);
        const std::size_t want = static_cast<std::size_t>(std::min(in.buckles, 10)), m = want + 5;
        std::vector<Field> X(m, Field(dofs, 0.0));
        unsigned seed = 54321;
        for (std::size_t j = 0; j < m; ++j)
            for (std::size_t n = 0; n < g.at.size(); ++n)
                for (std::size_t a = 0; a < 3; ++a) {
                    seed = seed * 1103515245u + 12345u;
                    double wave = 1.0;
                    for (std::size_t b = 0; b < 3; ++b) wave *= std::cos(kPi * static_cast<double>((j + b) % 4) * (g.at[n][b] - g.low[b]) / (g.h[b] * g.n[b]));
                    X[j][3 * n + a] = held[n] ? 0.0 : (j % 3 == a ? wave : 0.1) + 0.2 * ((seed >> 16 & 1023) / 1023.0 - 0.5);
                }
        std::vector<double> part(m, 0.0), before(want, 0.0);  // 1 / factor
        std::vector<std::size_t> pressed;
        constexpr int kRounds = 24;
        constexpr double kFar = 1000.0;  // so many times the loads is no answer about buckling any more: it yields long before
        for (int round = 0; round < kRounds; ++round) {
            std::vector<Field> Y(m, Field(dofs, 0.0));
            Field rhs(dofs);
            for (std::size_t j = 0; j < m; ++j) {
                soft.times(X[j], held, rhs);
                if (round > 0) {
                    for (std::size_t i = 0; i < dofs; ++i) Y[j][i] = X[j][i] * part[j];
                }
                const int steps = system.solve(rhs, Y[j], round < 2 ? 1e-3 : 1e-5, {});
                if (steps < 0) return fail("the equations could not be solved: is every piece of the body held?");
                out.steps += steps;
                if (in.progress && !in.progress(own + (1.0 - own) * (round + static_cast<double>(j) / static_cast<double>(m)) / kRounds)) return fail("stopped");
            }
            std::vector<double> A(m * m), B(m * m);
            Field KY(dofs), GY(dofs);
            for (std::size_t i = 0; i < m; ++i) {
                system.times(Y[i], KY);
                soft.times(Y[i], held, GY);
                for (std::size_t j = 0; j < m; ++j) {
                    A[i * m + j] = std::inner_product(KY.begin(), KY.end(), Y[j].begin(), 0.0);
                    B[i * m + j] = std::inner_product(GY.begin(), GY.end(), Y[j].begin(), 0.0);
                }
            }
            std::vector<double> scale(m), Q, W, S(m * m), C(m * m, 0.0);
            for (std::size_t i = 0; i < m; ++i) scale[i] = A[i * m + i] > 0.0 ? 1.0 / std::sqrt(A[i * m + i]) : 0.0;
            for (std::size_t i = 0; i < m; ++i)
                for (std::size_t j = 0; j < m; ++j) A[i * m + j] *= scale[i] * scale[j], B[i * m + j] *= scale[i] * scale[j];
            turnToDiagonal(A, Q, m);
            for (std::size_t i = 0; i < m; ++i)
                for (std::size_t j = 0; j < m; ++j) S[i * m + j] = A[j * m + j] > 1e-12 ? Q[i * m + j] / std::sqrt(A[j * m + j]) : 0.0;
            for (std::size_t i = 0; i < m; ++i)
                for (std::size_t j = 0; j < m; ++j)
                    for (std::size_t k = 0; k < m; ++k)
                        for (std::size_t l = 0; l < m; ++l) C[i * m + j] += S[k * m + i] * B[k * m + l] * S[l * m + j];
            turnToDiagonal(C, W, m);
            // The largest first, whichever way: those are the ones that stay.
            std::vector<std::size_t> order(m);
            std::iota(order.begin(), order.end(), std::size_t{0});
            std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return std::fabs(C[a * m + a]) > std::fabs(C[b * m + b]); });
            for (std::size_t j = 0; j < m; ++j) {
                part[j] = C[order[j] * m + order[j]];
                std::fill(X[j].begin(), X[j].end(), 0.0);
                for (std::size_t k = 0; k < m; ++k) {
                    double c = 0.0;
                    for (std::size_t l = 0; l < m; ++l) c += S[k * m + l] * W[l * m + order[j]];
                    c *= scale[k];
                    for (std::size_t d = 0; d < dofs; ++d) X[j][d] += c * Y[k][d];
                }
            }
            pressed.clear();
            for (std::size_t j = 0; j < m && pressed.size() < want; ++j)
                if (part[j] > 1e-4 * std::fabs(part[0]) && part[j] > 0.0) pressed.push_back(j);
            double change = pressed.empty() ? 1.0 : 0.0;
            for (std::size_t j = 0; j < pressed.size(); ++j) {
                // The least factor counts; those after it may be a little rough.
                change = std::max(change, std::fabs(part[pressed[j]] - before[j]) / part[pressed[j]] / (j == 0 ? 1.0 : 10.0));
                before[j] = part[pressed[j]];
            }
            if ((round > 2 && change < 1e-3) || (round > 8 && pressed.empty()) || (round > 4 && std::fabs(part[0]) * kFar < 1.0)) break;
        }
        for (const std::size_t j : pressed) {
            if (part[j] * kFar < 1.0) continue;
            auto shape = movedOf(X[j]);
            float big = 1e-30f;
            for (std::size_t i = 0; i < points; ++i) big = std::max(big, std::hypot(shape[3 * i], shape[3 * i + 1], shape[3 * i + 2]));
            for (float& each : shape) each /= big;
            out.buckling.push_back(1.0 / part[j]);
            out.buckled.push_back(std::move(shape));
        }
    }
    if (in.progress) in.progress(1.0);
    return out;
}

std::array<std::uint8_t, 3> stressColour(double part) {
    static const double stops[][4] = {{0.0, 40, 60, 180}, {0.25, 30, 160, 220}, {0.5, 60, 190, 90}, {0.75, 245, 215, 50}, {1.0, 215, 45, 35}};
    const double p = std::clamp(part, 0.0, 1.0);
    for (std::size_t i = 1; i < 5; ++i) {
        if (p > stops[i][0]) continue;
        const double t = (p - stops[i - 1][0]) / (stops[i][0] - stops[i - 1][0]);
        std::array<std::uint8_t, 3> out;
        for (std::size_t c = 0; c < 3; ++c) out[c] = static_cast<std::uint8_t>(stops[i - 1][c + 1] + t * (stops[i][c + 1] - stops[i - 1][c + 1]));
        return out;
    }
    return {215, 45, 35};
}

std::vector<std::uint8_t> stressPicture(const Mesh& mesh, const std::vector<float>& values, double top, const std::vector<float>& moved, double scale, const StressView& view, int width, int height) {
    // Twice as fine as asked for, then brought together: smooth edges.
    const int W = 2 * width, H = 2 * height;
    std::vector<float> depth(static_cast<std::size_t>(W) * static_cast<std::size_t>(H), -std::numeric_limits<float>::max());
    std::vector<std::uint8_t> fine(3 * depth.size(), 255);
    const double y = view.yaw * kPi / 180.0, p = view.pitch * kPi / 180.0;
    const V3 right{std::cos(y), 0, -std::sin(y)}, eye{std::sin(y) * std::cos(p), std::sin(p), std::cos(y) * std::cos(p)}, up = cross(eye, right);
    const auto dot = [](const V3& a, const V3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const std::size_t points = mesh.positions.size() / 3;
    V3 low{1e300, 1e300, 1e300}, high{-1e300, -1e300, -1e300};
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) low[i % 3] = std::min<double>(low[i % 3], mesh.positions[i]), high[i % 3] = std::max<double>(high[i % 3], mesh.positions[i]);
    const V3 middle{(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, (low[2] + high[2]) / 2};
    double wide = 1e-9, tall = 1e-9;
    std::vector<V3> seen(points);
    for (std::size_t i = 0; i < points; ++i) {
        const V3 rest = point(mesh, static_cast<std::uint32_t>(i)) - middle;
        wide = std::max(wide, std::fabs(dot(rest, right))), tall = std::max(tall, std::fabs(dot(rest, up)));
        V3 at = rest;
        if (moved.size() == mesh.positions.size())
            for (std::size_t a = 0; a < 3; ++a) at[a] += scale * moved[3 * i + a];
        seen[i] = {dot(at, right), dot(at, up), dot(at, eye)};
    }
    const double k = 0.86 * std::min(W / (2.0 * wide), H / (2.0 * tall)) * view.zoom, cx = W / 2.0 + view.panX * H, cy = H / 2.0 + view.panY * H;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        const std::uint32_t id[3] = {mesh.indices[t], mesh.indices[t + 1], mesh.indices[t + 2]};
        const V3 &a = seen[id[0]], &b = seen[id[1]], &c = seen[id[2]];
        const V3 n = cross(b - a, c - a);
        const double l = norm(n);
        if (l < 1e-14 || n[2] <= 0.0) continue;
        const double light = 0.62 + 0.38 * std::max(0.0, (0.35 * n[0] + 0.5 * n[1] + 0.79 * n[2]) / l);
        const double x[3] = {cx + k * a[0], cx + k * b[0], cx + k * c[0]}, yy[3] = {cy - k * a[1], cy - k * b[1], cy - k * c[1]};
        const double area = (x[1] - x[0]) * (yy[2] - yy[0]) - (x[2] - x[0]) * (yy[1] - yy[0]);
        if (std::fabs(area) < 1e-12) continue;
        const int x0 = std::max(0, static_cast<int>(std::floor(std::min({x[0], x[1], x[2]})))), x1 = std::min(W - 1, static_cast<int>(std::ceil(std::max({x[0], x[1], x[2]}))));
        const int y0 = std::max(0, static_cast<int>(std::floor(std::min({yy[0], yy[1], yy[2]})))), y1 = std::min(H - 1, static_cast<int>(std::ceil(std::max({yy[0], yy[1], yy[2]}))));
        for (int j = y0; j <= y1; ++j)
            for (int i = x0; i <= x1; ++i) {
                const double px = i + 0.5, py = j + 0.5;
                const double u = ((x[1] - px) * (yy[2] - py) - (x[2] - px) * (yy[1] - py)) / area, v = ((x[2] - px) * (yy[0] - py) - (x[0] - px) * (yy[2] - py)) / area, w = 1.0 - u - v;
                if (u < -1e-6 || v < -1e-6 || w < -1e-6) continue;
                const auto z = static_cast<float>(u * a[2] + v * b[2] + w * c[2]);
                const std::size_t at = static_cast<std::size_t>(j) * static_cast<std::size_t>(W) + static_cast<std::size_t>(i);
                if (z <= depth[at]) continue;
                depth[at] = z;
                const double value = values.size() == points ? u * values[id[0]] + v * values[id[1]] + w * values[id[2]] : 0.0;
                const auto colour = stressColour(top > 0.0 ? value / top : 0.0);
                for (std::size_t q = 0; q < 3; ++q) fine[3 * at + q] = static_cast<std::uint8_t>(colour[q] * light);
            }
    }
    std::vector<std::uint8_t> out(3 * static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
    for (int j = 0; j < height; ++j)
        for (int i = 0; i < width; ++i)
            for (int q = 0; q < 3; ++q) {
                const auto of = [&](int a, int b) { return static_cast<int>(fine[3 * (static_cast<std::size_t>(2 * j + b) * static_cast<std::size_t>(W) + static_cast<std::size_t>(2 * i + a)) + static_cast<std::size_t>(q)]); };
                out[3 * (static_cast<std::size_t>(j) * static_cast<std::size_t>(width) + static_cast<std::size_t>(i)) + static_cast<std::size_t>(q)] = static_cast<std::uint8_t>((of(0, 0) + of(1, 0) + of(0, 1) + of(1, 1)) / 4);
            }
    return out;
}

}  // namespace ctrl3d::geom
