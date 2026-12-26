# FPVSim design decisions

FPVSim is a fixed-wing RC flight simulator for first-person flying. The same C++ physics core must run in a browser through WebAssembly and in a native test executable.

**Status** — Initial design proposal. C++, native multithreading from the first build, and eventual browser support are project requirements. The solver, numerical settings and validation targets below are proposed choices. The C++ interfaces and a wiring test are available. The numerical solver and physical validation are pending.

## First milestone

Fly one electric trainer in a headless simulation. Start from a documented trim condition, apply recorded control inputs, and compare the resulting motion across native runs. Defer WebAssembly builds and cross-platform comparisons until the native solver is verified. Start airborne so that landing gear and terrain contact cannot mask flight dynamics errors.

The first runnable test should be simpler still. Drop a body with constant quadratic drag and check its velocity at every tick against the analytical solution below. This exercises the complete path from force evaluation to state recording before any airfoil data is needed.

## Architecture

| Decision | Reason and consequence |
| --- | --- |
| Build a custom six-degree-of-freedom solver and distributed aerodynamic model | We want local airflow, chord, control deflection and propeller wash to vary along each surface. Owning the integrator also makes it easy to test force application in isolation. We take responsibility for verifying the equations and integration. |
| Use JSBSim as an optional development reference | JSBSim supports multidimensional coefficient tables. Low Reynolds numbers alone do not rule it out. Revisit using its dynamics if the custom solver cannot meet the verification targets. Keep comparisons outside the browser build. |
| Build the C++20 core natively first. Target Emscripten later | Keep rendering, browser APIs, input devices, file access and wall-clock time outside the core. A failing flight should be reproducible without a display or transmitter. |
| Use `std::thread` in the native host from the start | Run independent flights and test cases concurrently. Keep thread scheduling outside the integrator so each trajectory remains reproducible. |
| Store aircraft definitions in versioned JSON | Keep mass, inertia, center of gravity, surface geometry, control limits, polar references and propulsion data independent of the visual mesh. Validate units, positive mass, physically consistent inertia and table ranges on load. |

### Simulation boundary

The host maps calibrated transmitter channels to commands and assigns each command a simulation tick. The core advances one fixed step from the current state, commands and environment. Return a state snapshot and diagnostics for replay, the FPV camera and telemetry. The renderer may interpolate snapshots but cannot change the simulation state.

- Use SI units and radians internally. Use a local north-east-down world frame and forward-right-down body axes. Store a unit quaternion rotating body vectors into world coordinates. Express angular rates and inertia in body axes about the center of gravity.
- Start with double precision, constant gravity and a flat, nonrotating Earth. Use classical RK4 at a provisional 240 Hz for smooth flight. Recompute state-dependent loads at every RK4 stage and hold pilot commands constant within a tick.
- Sample browser gamepads once per frame. Support axis assignment, reversal, center and endpoint calibration, and a separate unipolar throttle. Pause on transmitter loss or tab suspension and discard suspended wall time on resume.
- Record the aircraft and data versions, initial state, timestep, environment, random seed and tick-indexed commands. Replay the same inputs at different display rates. Compare states at equal ticks.

### Thread ownership

- The host owns worker lifetimes. For interactive flight, use a dedicated physics worker alongside the UI thread. For batch runs, distribute independent flights across workers. Reuse workers across ticks.
- Each trajectory has one writer. Deliver inputs by tick through a synchronized queue and publish completed snapshots by value. Readers never access a state being updated. Stop accepting work before joining workers and releasing shared data.
- Calls to `advance` on independent states may overlap. Shared solver and model implementations must be reentrant. Keep mutable scratch storage private to each call or worker. Share read-only aircraft data and polar tables.
- Keep successive ticks and dependent RK4 stages ordered. If section loads are parallelized later, combine them in a fixed order and compare against serial replay.
- Browser integration stays deferred. Plan for [Emscripten pthreads](https://emscripten.org/docs/porting/pthreads.html) with `-pthread` at compile and link time, cross-origin isolation (COOP/COEP) for shared memory, and no blocking waits or joins on the browser UI thread.

### C++ flight dynamics interface

[Public header](../include/fpvsim/flight_dynamics.hpp) · [Executable contract example](../tests/flight_dynamics_contract.cpp)

The native host and future browser host share one C++ call. A browser adapter translates device events to inputs and snapshots to rendering data. Keep C++ virtual objects and variants inside the compiled module. Their memory layout is not a JavaScript ABI.

```cpp
auto result = solver.advance(settings, state, input, model);
if (const auto* step = std::get_if<fpvsim::Step>(&result)) {
    state = step->next;
    // Record step->outside_polar_range alongside the new snapshot.
} else {
    // Keep the last good state and report std::get<fpvsim::Error>(result).
}
```

| Boundary | Contract |
| --- | --- |
| Host → `FlightDynamics::advance` | Supply immutable settings, current state, one input for the current tick and a load model. The host owns all arguments. The solver retains no references or hidden simulation state. Reset by restoring the initial state and replay configuration. |
| Solver → `LoadModel::evaluate` | Supply the trial motion, absolute simulation time in seconds, controls and uniform atmosphere at each integration stage. Return combined aerodynamic and propulsion loads in body axes about the CG. Aircraft-specific geometry, mixing and polar tables belong to the model. |
| Solver → host | Return either a complete next snapshot at tick n+1 with a polar coverage flag, or an error. Commit only successful steps. Multiple trial evaluations must never advance a clock, consume random numbers or mutate a model. |

**Step semantics**

1. Keep settings and model fixed for a run. Require finite values, positive mass and step size, a positive-definite symmetric inertia tensor and a unit attitude. The off-diagonal inertia fields are signed matrix entries. Reject a tick mismatch, tick overflow, invalid controls, negative density or gravity, and nonpositive viscosity. Reject invalid inputs before evaluating loads.
2. Interpret input tick n as the interval starting at n × step_s. For RK4, evaluate at offsets 0, ½, ½ and 1 step with the corresponding trial motion. The two midpoint states can differ. Use the same controls and environment for all four calls.
3. Add external body loads once per stage to model loads. Rotate the combined force to NED, divide by mass and add gravity once along down. Use the full body inertia for rotational dynamics. For prescribed-load benchmarks use a zero model and supply the loads through `Input::external`.
4. Propagate a model error immediately. Reject nonfinite stage results with `numerical_failure`. Normalize the final quaternion and combine coverage warnings across stages. A coverage warning preserves the trajectory but disqualifies that tick from aerodynamic accuracy claims.

The first interface covers one rigid body, instantaneous controls and a uniform environment. Before adding servo lag, motor inertia, battery discharge or dynamic stall, extend the snapshot and stage equations with their state so checkpoint replay remains reproducible. Flight-log actuator deflections will need a separate input path that bypasses mixing.

**Contract test**

The test uses a stub solver and a probe model to check host wiring, stale input rejection and error propagation. Two synchronized native workers also exercise the shared stub with separate tick ranges and opposite diagnostic flags. This checks the interface only. It performs no physics verification. Run from the repository root with GCC.

Use standard C++ threading and leave RTTI and exceptions at compiler defaults. Keep OS-specific services outside the core. Use fixed-width integers for ticks and explicit field conversion for future bindings. Never assume that pointers or long integers are 64 bits. Keep allocations and blocking I/O out of the step loop. The native test exercises a subset of these constraints. Actual WebAssembly compatibility remains unverified until the deferred build and replay tests run.

```sh
g++ -std=c++20 -Wall -Wextra -Wconversion -Werror -pedantic -pthread -Iinclude tests/flight_dynamics_contract.cpp -o /tmp/fpv-contract
/tmp/fpv-contract
```

## RC-scale aerodynamics

For a 0.20 m chord in air with kinematic viscosity of 1.46 × 10⁻⁵ m²/s, increasing airspeed from 5 to 20 m/s moves the Reynolds number from about 68,500 to 274,000. A single lift and drag curve can miss changes between approach and cruise. A tapered wing or a tail in propeller wash also sees different conditions within one tick.

Split the wing and tail into spanwise sections. At each section, express all velocities in body axes. Let `r` point from the center of gravity to the section reference point. Wind, slipstream and induced velocity describe motion of the air relative to the ground.

```text
v_section = v_CG + omega × r - (wind + slipstream + induced)
V         = magnitude of v_section projected into the local airfoil plane
Re        = V * chord / kinematic_viscosity
q         = 0.5 * density * V²
L, D      = q * area * (Cl, Cd)
M_pitch   = q * area * chord * Cm
```

Compute angle of attack in the local section frame including incidence and twist. Interpolate section coefficients using angle of attack, Reynolds number and control deflection where data exists. At zero section speed return zero aerodynamic load before normalizing velocity. Apply drag opposite projected motion and lift perpendicular to it. Sum forces and moments about the center of gravity, including both `r × force` and the pitching moment about the same section reference point.

**Model limits**

- Record the source, valid range and interpolation policy for each polar. Flag out-of-range samples in diagnostics. Use bounded edge values for initial numerical tests only. Exclude excursions beyond data coverage from accuracy claims.
- Start with isolated sections for force tests. Add finite-wing downwash before evaluating whole-aircraft glide performance. Avoid counting induced drag twice when rotating lift with the induced flow.
- Begin with measured thrust versus RPM and airspeed where available. Account for propeller reaction torque and local slipstream separately. Add motor, ESC, battery and servo dynamics incrementally.
- Static section data alone cannot establish spin or deep-stall accuracy. Treat post-stall flight as experimental until supported by independent data.

## Verification and validation

Verification asks whether the code solves the specified equations. Validation asks whether those equations reproduce measured aircraft behavior. Track results separately.

### Automated verification

| Test | Expected result |
| --- | --- |
| Free fall from rest with constant quadratic drag | With down positive, compare against `v(t) = vt * tanh(g*t/vt)`, where `vt = sqrt(2*m*g/(rho*Cd*A))`. Start with 1 kg, 1.225 kg/m³, Cd 0.47, 0.01 m² and g 9.80665 m/s². Target maximum absolute velocity error below 10⁻⁵ m/s over 10 s at 240 Hz. |
| Torque-free asymmetric body | Track world-frame angular momentum and rotational kinetic energy. Body rates may change. |
| Frame and force conventions | Check a known 90° rotation, zero moment for a force through the center of gravity, and the sign of an offset force. Compare orientations by angular distance so opposite quaternion signs agree. |
| Section loads | With fixed coefficients, doubling speed quadruples loads. Mirrored sections cancel roll and yaw in symmetric flow. Matching wind and translation produces zero load without rotation or induced flow. |
| Time convergence | Run smooth cases at 60, 120, 240, 480 and 960 Hz to a common end time. Expect roughly 16-fold error reduction per timestep halving for RK4 before roundoff dominates. Test contact and discontinuities separately. |
| Spanwise convergence | Double sections per half-wing from 4 through 64 at fixed timestep. Compare integrated lift, drag and moments for trim and asymmetric control inputs. Refine further if results still change materially. |
| Cross-platform replay (deferred) | Run identical fixtures natively and in browser WASM. Report peak and RMS errors by quantity, the first failing tick and the inputs needed to reproduce it. Use absolute tolerances near zero and relative tolerances elsewhere. |

As the solver comes online, run native analytical tests and replay on each pull request. Add cross-platform replay when browser work resumes. Keep longer convergence sweeps and reference comparisons reproducible offline. Record per-case tolerances and reference versions alongside fixtures. Select the production tick rate and section count after measuring convergence and browser frame time.

### Independent comparisons

1. Use compatible [NASA NESC check cases](https://nescacademy.nasa.gov/src/flightsim/Reports/NASA-TM-2015-218675-EOM_checkcase_summary.pdf) for rigid-body verification. Match gravity, Earth model, atmosphere, frames and initial conditions before comparing trajectories. Label modified cases explicitly.
2. Feed the same prescribed forces and moments to [JSBSim](https://github.com/JSBSim-Team/jsbsim) and the custom core. Match mass properties and external loads first. Then compare trim, control steps and oscillation periods under equivalent aerodynamic models.
3. Validate airfoil and propeller predictions against held-out [UIUC wind tunnel data](https://m-selig.ae.illinois.edu/pd.html) and [propeller measurements](https://m-selig.ae.illinois.edu/props/volume-1/propDB-volume-1.html). Reproducing table entries verifies lookup code only. Record measurement uncertainty and keep calibration cases separate.
4. Replay short, synchronized flight logs from the reference trainer using measured actuator outputs, initial attitude, rates, airspeed and estimated wind. Compare pitch and roll response, glide sink rate and damping on maneuvers withheld from tuning. Report the speed and control range covered by the logs.

## Decisions still open

- Which trainer has sufficiently documented geometry, mass properties, propeller data and flight logs?
- Which finite-wing and post-stall models meet the accuracy and browser performance targets?
- What error limits are acceptable for each maneuver given sensor uncertainty and the intended flying experience?

After the airborne trainer passes verification, add the FPV view, transmitter calibration UI and ground handling. Defer RF link degradation, video artifacts, large terrain datasets and multiplayer until the basic flight response has been evaluated.
