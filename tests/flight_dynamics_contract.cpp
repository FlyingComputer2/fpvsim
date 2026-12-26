// Host and model wiring test only. No numerical integration.
#include <fpvsim/flight_dynamics.hpp>

#include <cassert>
#include <latch>
#include <thread>
#include <type_traits>

using namespace fpvsim;

struct Probe final : LoadModel {
    std::variant<Evaluation, Error> evaluate(const Stage& s) const noexcept override {
        if (s.time_s != 0.5 || s.motion.velocity_mps.north != 12 ||
            s.controls.throttle != 0.75 || s.environment.wind_mps.east != 2)
            return Error::model_failure;
        return Evaluation{Loads{Body{3, 0, 0}, {}}, true};
    }
};

struct Stub final : FlightDynamics {
    Result advance(const Settings& cfg, const State& state, const Input& input,
                   const LoadModel& model) const noexcept override {
        if (input.tick != state.tick) return Error::wrong_tick;
        auto value = model.evaluate({static_cast<double>(state.tick) * cfg.step_s,
                                     state.motion, input.controls, input.environment});
        if (auto* error = std::get_if<Error>(&value)) return *error;
        auto evaluation = std::get<Evaluation>(value);
        if (evaluation.loads.force_N.forward != 3) return Error::model_failure;
        auto next = state;
        ++next.tick;
        return Step{next, evaluation.outside_polar_range};
    }
};

void exercise_host(const FlightDynamics& solver, const LoadModel& model) {
    const Settings cfg{RigidBody{1, 0.1, 0.2, 0.25}};
    State state{120};
    state.motion.velocity_mps.north = 12;
    Input input{state.tick};
    input.environment.wind_mps.east = 2;
    input.controls.throttle = 0.75;
    auto result = solver.advance(cfg, state, input, model);
    auto* step = std::get_if<Step>(&result);
    assert(step && step->next.tick == 121 && step->outside_polar_range);
    assert(state.tick == 120);
    state = step->next;
    result = solver.advance(cfg, state, input, model);
    assert(std::get<Error>(result) == Error::wrong_tick);
    input.tick = state.tick;
    result = solver.advance(cfg, state, input, model);
    assert(std::get<Error>(result) == Error::model_failure);
    assert(state.tick == 121);
}

// Use different tick ranges to expose cross-run state leakage.
struct ConstantLoad final : LoadModel {
    std::variant<Evaluation, Error> evaluate(const Stage& s) const noexcept override {
        return Evaluation{Loads{Body{3, 0, 0}, {}}, s.controls.pitch < 0};
    }
};

void exercise_workers() {
    const Stub solver;
    const ConstantLoad model;
    const Settings cfg{RigidBody{1, 0.1, 0.2, 0.25}};
    std::latch ready{2};
    auto run = [&](std::uint64_t first, double pitch) {
        State state{first};
        ready.arrive_and_wait();
        for (std::uint64_t i = 0; i < 1024; ++i) {
            Input input{first + i};
            input.controls.pitch = pitch;
            const auto result = solver.advance(cfg, state, input, model);
            const auto& step = std::get<Step>(result);
            assert(step.next.tick == first + i + 1);
            assert(step.outside_polar_range == (pitch < 0));
            state = step.next;
        }
    };
    std::thread a(run, 0u, 0.25);
    std::thread b(run, 4096u, -0.25);
    a.join();
    b.join();
}

int main() {
    static_assert(!std::is_convertible_v<Ned, Body>);
    exercise_host(Stub{}, Probe{});
    exercise_workers();
}
