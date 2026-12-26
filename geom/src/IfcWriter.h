#pragma once

// The lines of an IFC file (ISO 10303-21), for all that is written as IFC.

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <ostream>
#include <string>
#include <unordered_map>
#include <vector>

#include "ctrl3d/core/Assembly.h"

namespace ctrl3d::geom::ifc {

using core::Transform;
using Vec = std::array<double, 3>;

// --- The file: ISO 10303-21 --------------------------------------------------------------------------

inline std::string number(double value) {
    if (!std::isfinite(value) || std::fabs(value) < 1e-9) value = 0.0;
    char text[40];
    std::snprintf(text, sizeof text, "%.6f", value);
    std::string out = text;
    while (out.back() == '0') out.pop_back();       // "12." is how a real ends
    return out == "-0." ? "0." : out;
}
// A text with everything beyond ASCII as \X2\....\X0\.
inline std::string ifcText(const std::string& utf8) {
    std::string out = "'";
    bool wide = false;
    const auto narrow = [&] { if (wide) out += "\\X0\\", wide = false; };
    for (std::size_t i = 0; i < utf8.size();) {
        const unsigned char c = static_cast<unsigned char>(utf8[i]);
        std::uint32_t code = c;
        std::size_t more = c < 0x80 ? 0 : c < 0xE0 ? 1 : c < 0xF0 ? 2 : 3;
        if (more > 0) code = c & (0x3F >> more);
        for (std::size_t k = 1; k <= more && i + k < utf8.size(); ++k) code = (code << 6) | (static_cast<unsigned char>(utf8[i + k]) & 0x3F);
        i += more + 1;
        if (code < 0x80) {
            narrow();
            if (code == '\'') out += "''";
            else if (code == '\\') out += "\\\\";
            else out += code < 0x20 ? ' ' : static_cast<char>(code);
            continue;
        }
        if (!wide) out += "\\X2\\", wide = true;
        char hex[12];
        if (code > 0xFFFF) {
            code -= 0x10000;
            std::snprintf(hex, sizeof hex, "%04X%04X", 0xD800 + (code >> 10), 0xDC00 + (code & 0x3FF));
        } else {
            std::snprintf(hex, sizeof hex, "%04X", code);
        }
        out += hex;
    }
    narrow();
    return out + "'";
}
// 128 bits of a text as IFC writes them: 22 of its 64 signs. The same thing keeps its number in the next file.
inline std::string globalId(const std::string& of) {
    std::uint64_t a = 14695981039346656037ull, b = 1099511628211ull * 31;
    for (const char c : of) {
        a = (a ^ static_cast<unsigned char>(c)) * 1099511628211ull;
        b = (b + static_cast<unsigned char>(c)) * 0x9E3779B97F4A7C15ull, b ^= b >> 29;
    }
    a ^= a >> 32, a *= 0xD6E8FEB86659FD93ull, a ^= a >> 32;
    static const char* const signs = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$";
    std::string out(22, '0');
    for (int i = 21; i >= 0; --i) {
        out[static_cast<std::size_t>(i)] = signs[b & 63];
        b = (b >> 6) | (a << 58), a >>= 6;
    }
    return out;
}

using Id = std::size_t;
inline std::string ref(Id id) { return id == 0 ? "$" : "#" + std::to_string(id); }
inline std::string refs(const std::vector<Id>& all) {
    std::string out = "(";
    for (const Id id : all) out += (out.size() > 1 ? "," : "") + ref(id);
    return out + ")";
}

class Writer {
public:
    explicit Writer(std::ostream& out) : m_out(out) {}
    Id add(const std::string& line) {
        m_out << '#' << ++m_last << '=' << line << ";\n";
        return m_last;
    }
    // One that may be there already.
    Id once(const std::string& line) {
        const auto [at, fresh] = m_known.try_emplace(line, 0);
        if (fresh) at->second = add(line);
        return at->second;
    }
    Id point(const Vec& p) { return once("IFCCARTESIANPOINT((" + number(p[0]) + "," + number(p[1]) + "," + number(p[2]) + "))"); }
    Id direction(const Vec& d) { return once("IFCDIRECTION((" + number(d[0]) + "," + number(d[1]) + "," + number(d[2]) + "))"); }
    Id axes(const Transform& t) {
        const auto& m = t.m;
        return once("IFCAXIS2PLACEMENT3D(" + ref(point({m[3], m[7], m[11]})) + "," + ref(direction({m[2], m[6], m[10]})) + "," + ref(direction({m[0], m[4], m[8]})) + ")");
    }

private:
    std::ostream& m_out;
    Id m_last = 0;
    std::unordered_map<std::string, Id> m_known;
};

// Now, as a header says it.
inline std::string stamp(const std::string& given) {
    if (!given.empty()) return given;
    const std::time_t now = std::time(nullptr);
    char text[32];
    std::strftime(text, sizeof text, "%Y-%m-%dT%H:%M:%S", std::gmtime(&now));
    return text;
}

}  // namespace ctrl3d::geom::ifc
