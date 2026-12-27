#pragma once

#include <fpvsim/flight_dynamics.hpp>
#include <string>
#include <vector>

namespace fpvsim {

// Design datum, axes parallel to forward/right/down. Positions in metres.
struct Station {
    Body leading_edge_m;
    double chord_m;
    double incidence_rad;
    std::string polar_id;
};

struct LiftingSurface {
    std::string id;
    std::vector<Station> stations; // root to tip, one physical side
};

struct Aircraft {
    std::string name;
    RigidBody body; // resolved mass and inertia about CG
    Body cg_m;
    std::vector<LiftingSurface> surfaces;

    [[nodiscard]] Body relative_to_cg(Body point_m) const noexcept {
        return {point_m.forward - cg_m.forward, point_m.right - cg_m.right,
                point_m.down - cg_m.down};
    }

    // Throws std::invalid_argument for inconsistent definitions.
    void validate() const;
};

} // namespace fpvsim
