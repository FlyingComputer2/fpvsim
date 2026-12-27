# Aircraft definition

Author the assembly in the [aircraft editor](editor.md). The separate parametric exporter writes an OpenVSP project. A future offline converter can open the
.vsp3 project with [ReadVSPFile](https://openvsp.org/pyapi_docs/latest/groups/FileIO.html),
evaluates geometry and [mass properties](https://openvsp.org/help_docs/latest/MassTab.html),
and writes a versioned JSON snapshot. The converter is pending. The
[example wing](../examples/wing.json) is a hand-written test fixture with
illustrative values, not a measured aircraft.

## Two layers

1. [Aircraft](../include/fpvsim/aircraft.hpp) owns resolved mass properties and lifting surfaces. Construct it in C++ and call validate() before sharing it as const across workers. This layer requires only the standard library.
2. [load_aircraft](../include/fpvsim/aircraft_loader.hpp) uses JsonCpp to create and validate the same objects from a file or an in-memory stream. Invalid definitions throw std::invalid_argument during setup.

```cpp
#include <fpvsim/aircraft_loader.hpp>
#include <fstream>

int main() {
    std::ifstream file("examples/wing.json");
    const auto aircraft = fpvsim::load_aircraft(file);
    const fpvsim::Settings settings{aircraft.body};
    const auto& root = aircraft.surfaces.front().stations.front();
    const auto offset = aircraft.relative_to_cg(root.leading_edge_m);
    // Pass settings to the solver and use CG-relative offsets for moments.
    (void)settings;
    (void)offset;
}
```

## Version 1

- Set version to 1 and give the aircraft a name. Express all positions in metres from a common fixed datum, in forward, right, down order. Convert source units and axes before export. The example datum is the leading edge at the wing root.
- Supply mass_kg, cg_m and inertia_kg_m2 about the CG. Transform the full inertia matrix with the same axis rotation as the geometry. xy, xz and yz are signed matrix entries. Do not shift inertia about the CG a second time. Version 1 expects a three-dimensional mass distribution with positive thickness.
- Give each physical surface a unique id and at least two stations ordered from root to tip. Expand mirrored copies explicitly. Each station gives leading_edge_m, chord_m, incidence_rad and polar_id. Incidence is absolute at each station, positive nose up for horizontal wings. Leading-edge positions encode sweep and dihedral. The example has 1.2 m span and 30 mm of tip rise on each side.
- polar_id refers to an external aerodynamic dataset. An OpenVSP [attribute](https://openvsp.org/help_docs/latest/AttributeExplorer.html) can store the identifier. The loader checks that it is present. It does not generate or resolve coefficients. Control mixing, servo response, propulsion and polar loading remain future extensions.

Re-export after moving a battery or changing structural density. Verify the
export against the source mass, CG, inertia and known left/right landmarks
before using the model for flight tests.

## Native test

Install JsonCpp development files and pkg-config. Run from the repository root.

```sh
g++ -std=c++20 -Wall -Wextra -pthread -Iinclude src/aircraft.cpp src/aircraft_loader.cpp tests/aircraft.cpp $(pkg-config --cflags --libs jsoncpp) -o /tmp/fpv-aircraft
/tmp/fpv-aircraft
```

## Data needed for flight

Only the first two rows below are accepted as simulation data by version 1.
The remaining rows describe planned inputs. Do not add them to the fixture
expecting the current loader to use them.

| Purpose | Data and units |
| --- | --- |
| Rigid body | Name, mass in kg, CG in m, six inertia entries in kg m² |
| Lifting geometry | Surface ID, ordered stations with leading edge in m, chord in m, incidence in rad and polar ID |
| General surface orientation | For arbitrary fins and canted panels, specify a unit chord direction from leading to trailing edge and a positive lift normal per station. Check orthogonality and handedness, especially on mirrored panels. Replace redundant incidence when using explicit directions. |
| Airfoil response | For each polar ID, angle of attack in rad, Reynolds number, control deflection in rad, section lift, profile drag and pitching moment coefficients, moment reference as a chord fraction, valid ranges and data provenance |
| Control surfaces | ID, parent surface ID, span limits as root-to-tip fractions, hinge line endpoints in m, signed deflection limits and neutral in rad, control gains in rad per normalized command. Add rate in rad/s when modelling servo dynamics. |
| Fuselage drag | Application point in m, reference area in m² and drag coefficient versus angle of attack and sideslip. Document any lift or side force omitted. |
| Electric propulsion | Hub location in m, unit thrust direction, rotation sense, thrust in N and signed reaction torque in N m versus throttle and axial airspeed in m/s for a fixed battery condition. More detailed models can use RPM, propeller, motor and battery curves instead. |
| FPV camera | Position in m, rotation relative to body, horizontal field of view in rad and aspect ratio |
| Rendering | Indexed triangle positions in m, normals, texture coordinates, material assignments, texture references and movable part IDs linked to hinges |
| Ground interaction | Contact points or collision shapes in m, friction, normal stiffness in N/m and damping in N s/m for a compliant contact model |

If resolving mass offline, use component volume density in kg/m³, shell
density in kg/m² or specified component masses with their own CG and inertia.
Count each contribution once. Visual materials describe appearance. Airfoil
roughness or transition assumptions belong with the polar data. A triangle
mesh is optional for this flight model.

Store initial motion, wind, density, viscosity, gravity, timestep and
tick-indexed pilot commands separately from the aircraft definition.
