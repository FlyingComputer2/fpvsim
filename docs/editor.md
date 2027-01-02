# Aircraft editor

Open [aircraft.html](../editor/aircraft.html) locally. No server or external scripts are needed. The editor works in millimetres, with XYZ rotations in degrees about the part origin applied in that order before translation.

1. Choose STL units. Import one ASCII or binary STL per part. Use a shared origin to keep CAD placement. The first import replaces the demo.
2. Give each part a material and density in kg/m³ or override its mass in grams. STL volume uses signed tetrahedra and requires consistently paired triangle edges. This check cannot detect every invalid solid, overlap or self-intersection.
3. Assign a class to the entire part. Use Tag face to override individual STL triangles. Use Envelope for the outer skin, Control for a moving surface and Internal for structure. Internal volume must not fill the aerodynamic model.
4. Pick mate vertices on two parts. Choose the moving part and the point pair, then snap. This applies a translation once. No persistent constraint is created. Set rotation first. The first two points of a Control show its hinge axis.
5. Save JSON to preserve geometry, placements, labels and local mate points. Open JSON restores it. This assembly file is separate from the solver snapshot.

## WebAssembly build

Edit [ui.html](../editor/ui.html) and [geometry.cpp](../editor/geometry.cpp).
Rebuild the standalone HTML with Python 3, Clang with wasm32 support and the
matching wasm-ld on PATH. Set CXX if the compiler is versioned. The browser
test requires Playwright with Chromium. CHROMIUM can point to a local executable.

```sh
python3 editor/build.py
python3 tests/editor_browser.py
```

The C++20 module calculates closed triangle mesh volumes and local centroids.
It also rasterizes solid triangles into a depth buffer and returns face IDs for
picking. The JavaScript host owns files, assembly state, transforms, controls,
wireframe and the Parasolid preview. Each call borrows a scratch region above
the module heap base. The editor uses one synchronous instance, independent
of the threaded simulator. It needs no WebAssembly runtime download or server
headers. Use modest mesh sizes. The software renderer redraws during orbit.

The black and white target marks the assembly CG. Each part is treated as
uniform, even when overriding its mass. Volumes are recomputed on load.
An unavailable centroid or missing mass suppresses the assembly CG. The
display shows the known subtotal when mass is missing. No overlap subtraction
is performed. The demo is illustrative and its component masses are estimates.

## Parasolid text preview

Experimental support targets Onshape text transmit data with name and density attributes. The preview follows vertex and loop records and draws chords between endpoints. Curvature, holes, transformed assembly instances and analytic surfaces may be missing or wrong. Some bodies have no recoverable vertices. Use the preview for inspection only. Attach an STL with the same origin and correct units to replace each preview before selecting triangles or estimating volume. Binary Parasolid is unsupported.

## OpenVSP

The separate [parametric example](../examples/trainer.design.json) defines the external solid volumes, material densities and trailing-edge controls. Run the following from the repository root.

```sh
python3 tools/export_vsp.py examples/trainer.design.json examples/trainer.vsp3
python3 -m unittest discover -s tests -v
```

The exporter writes a minimal OpenVSP version 5 XML document. Its supported shapes are a pod and single-panel four-digit NACA wings. Dimensions are metres. Origin is the pod nose or wing root leading edge in forward/right/down coordinates. Span is per side before mirroring. Positive roll about the OpenVSP aft axis turns the right panel upward. Eta is the root-to-tip fraction and hinge_chord is measured from the leading edge. The examples assume uniform solids. Densities are illustrative and omit equipment.

The native import test requires the OpenVSP Python module. Treat the generated project as experimental until that test runs. Arbitrary STL assembly conversion into parametric wings and control surfaces is not implemented. Assembly JSON, parametric design JSON and runtime JSON serve different purposes.
