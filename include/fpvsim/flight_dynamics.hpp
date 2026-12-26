#pragma once

#include <cstdint>
#include <variant>

namespace fpvsim {

// Right-handed axes. Body origin is the center of gravity.
struct Ned { double north{}, east{}, down{}; };
struct Body { double forward{}, right{}, down{}; };
struct BodyToNed { double w{1}, x{}, y{}, z{}; }; // unit quaternion

struct RigidBody {
    double mass_kg{};
    // Entries of the symmetric body inertia matrix about the CG (kg m²).
    double xx{}, yy{}, zz{}, xy{}, xz{}, yz{};
};

struct Motion {
    Ned position_m{};
    Ned velocity_mps{}; // ground-relative
    BodyToNed attitude{};
    Body angular_rate_rad_s{};
};

struct State {
    std::uint64_t tick{};
    Motion motion{};
};

// Logical demands after transmitter calibration, before aircraft mixing.
struct Controls {
    double roll{}, pitch{}, yaw{}; // [-1, 1], positive right, nose up, nose right
    double throttle{};             // [0, 1]
};

struct Environment {
    Ned wind_mps{}; // air velocity relative to ground
    double density_kg_m3{1.225};
    double kinematic_viscosity_m2_s{1.46e-5};
    double gravity_mps2{9.80665}; // positive down, zero for isolated tests
};

struct Loads {
    Body force_N{};
    Body moment_Nm{}; // total about CG, including all moment arms
};

struct Input {
    std::uint64_t tick{};
    Controls controls{};
    Environment environment{};
    Loads external{}; // additive, body-fixed during this tick
};

struct Stage {
    double time_s{};
    Motion motion{};
    Controls controls{};
    Environment environment{};
};

enum class Error {
    invalid_configuration, invalid_state, wrong_tick, invalid_input,
    model_failure, numerical_failure
};

struct Evaluation {
    Loads loads{}; // excludes gravity and Input::external
    bool outside_polar_range{};
};

// Shared models must support concurrent read-only calls from independent runs.
// Called for each integration stage. Equal inputs must give equal outputs.
struct LoadModel {
    virtual ~LoadModel() = default;
    [[nodiscard]] virtual std::variant<Evaluation, Error>
    evaluate(const Stage&) const noexcept = 0;
};

struct Settings {
    RigidBody aircraft{};
    double step_s{1.0 / 240.0};
};

struct Step {
    State next{};
    bool outside_polar_range{}; // OR across all stage evaluations
};

using Result = std::variant<Step, Error>;

// advance must be reentrant across independent states. The host orders ticks.
// Caller owns all arguments. See docs/design.md for ordering and validation.
struct FlightDynamics {
    virtual ~FlightDynamics() = default;
    [[nodiscard]] virtual Result advance(const Settings&, const State&,
                                         const Input&, const LoadModel&) const noexcept = 0;
};

} // namespace fpvsim
