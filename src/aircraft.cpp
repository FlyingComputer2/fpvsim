#include <fpvsim/aircraft.hpp>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace fpvsim {
namespace {
bool finite(Body p) {
    return std::isfinite(p.forward) && std::isfinite(p.right) && std::isfinite(p.down);
}

bool physical(const RigidBody& b) {
    // The second moment S = trace(I)/2 * identity - I must be positive
    // semidefinite. Version 1 assumes finite thickness (strictly positive).
    const double scale = std::max({b.xx, b.yy, b.zz});
    if (!(scale > 0)) return false;
    const double half = (b.xx/scale + b.yy/scale + b.zz/scale) / 2;
    const double x = half - b.xx/scale, y = half - b.yy/scale, z = half - b.zz/scale;
    const double a = -b.xy/scale, c = -b.xz/scale, d = -b.yz/scale;
    const double det = x*y*z + 2*a*c*d - x*d*d - y*c*c - z*a*a;
    return x > 0 && x*y > a*a && det > 0 && std::isfinite(det);
}
} // namespace

void Aircraft::validate() const {
    if (name.empty() || !finite(cg_m) || !std::isfinite(body.mass_kg) || body.mass_kg <= 0)
        throw std::invalid_argument("Invalid aircraft name, cg_m or mass_kg");
    if (!physical(body)) throw std::invalid_argument("Invalid inertia_kg_m2 about CG");
    if (surfaces.empty()) throw std::invalid_argument("Missing lifting surfaces");
    std::set<std::string> ids;
    for (const auto& surface : surfaces) {
        if (surface.id.empty() || !ids.insert(surface.id).second || surface.stations.size() < 2)
            throw std::invalid_argument("Invalid surface ID or station count: " + surface.id);
        const Station* prev = nullptr;
        for (const auto& s : surface.stations) {
            if (!finite(s.leading_edge_m) || !finite(relative_to_cg(s.leading_edge_m)) ||
                !std::isfinite(s.chord_m) || s.chord_m <= 0 ||
                !std::isfinite(s.incidence_rad) || s.polar_id.empty())
                throw std::invalid_argument("Invalid station on " + surface.id);
            if (prev && prev->leading_edge_m.right == s.leading_edge_m.right &&
                        prev->leading_edge_m.down == s.leading_edge_m.down)
                throw std::invalid_argument("Zero span on " + surface.id);
            prev = &s;
        }
    }
}
} // namespace fpvsim
