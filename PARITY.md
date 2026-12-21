# TrussMe workflow parity

Reference: `cmccomb/TrussMe` commit `52106383eb91cc8c29d6955bbeed440bdf6c2708`.
Rust starting point: `3d738a13a632b3a3ba221c870f4560238c83b288`.
This documents the trussx 0.3 series against the pinned TrussMe 0.1 reference.
References to Python behavior below describe that historical version.

| Workflow | Rust implementation | Relationship to Python |
|---|---|---|
| 3D linear axial analysis | framex spatial axial solver, finite-input validation | Shared numerical fixtures |
| Joint/support/load construction | Pinned, roller, slotted, planar helpers and typed axes | Analogous API |
| Materials | Seven source-attributed records, custom materials | Same nominal reference values |
| Sections | Pipe, Bar, Square, Box, Custom | Same geometry; both principal inertias exposed |
| Self-weight | Default standard gravity; adjustable vector | Same default half-weight nodalization |
| Reaction forces | `K u - f` at supported DOFs | Corrects Python's omission of support-applied loads/self-weight |
| Mass and displacement | Aggregate and member/joint queries | Numerical parity |
| Yielding safety | Per-member and aggregate | Numerical parity, infinity for no demand |
| Buckling safety | Two global transverse directions and separate effective lengths | More explicit than Python; legacy scalar convention available |
| Governing limit state | Yielding/buckling scalar query; physical governing buckling mode | Directional report/goal checks always use both modes |
| File exchange | JSON and TRS, native metadata and checked Python export | Original Python files imported; custom assumptions preserved natively |
| Custom shapes | Explicit area and two principal inertias | Analog of Python shape subclass; caller computes properties |
| Visualization | SVG projections, deformation overlay, force colors, buckling directions | Approximate alternative to matplotlib, no interactive 3D backend |
| Reports | Markdown tables, goals, reactions, forces, both buckling directions | Analogous engineering report; no pandas/matplotlib dependency |
| Optimization | Shape/sizing vectors, bounds, mass, constraints, reconstruction | Same purpose, typed API, no built-in solver |

## Verified behavior

`tests/fixtures/trussme.json` contains results from the actual reference library
for seven cases: an 11-joint truss; pipe, bar, rectangular, and hollow rectangular
triangles; mixed materials with loads at supports; and a 3D tripod. All include
self-weight. `tests/parity.rs` checks mass, displacements, member forces, yielding,
buckling in compatibility mode, and support reactions corrected to `K u - f`.
Numerical comparison tolerances are `1e-9` relative and `1e-8` absolute. The fixture
records NumPy/SciPy versions and the source commit.

The backend parity test also runs the seven fixtures on the published
trussx 0.3.0 and the framex-backed implementation with standard gravity,
an oblique gravity vector, and gravity disabled. It compares displacements,
reactions, signed member forces, stresses, both Euler critical loads,
and design constraint residuals.

Regenerate with an explicit reference checkout and its Python dependencies:

```sh
python scripts/generate_trussme_fixtures.py /path/to/TrussMe
```

Independent closed-form tests verify self-weight, full force balance, principal
inertias, Euler loads, orientation orthogonality, `K^-2` scaling, direction changes,
and feasibility changes. Other tests cover invalid inputs, stale results, native
file round trips, custom sections, constrained variable selection, and mass/
self-weight updates during resizing.

## Deliberate differences and boundaries

1. **Buckling:** Python's rectangle/box `moi()` selects the larger principal inertia.
   Rust's default checks the lower directional capacity. Compatibility mode is
   available for reproducing Python's scalar numbers; it cannot suppress the
   weaker direction in design goals or reports.
2. **Directions:** Principal axes describe transverse *deflection*, not the moment
   vector. Rotating the reference rotates the section in the transverse plane.
   A tied capacity has no unique preferred direction. K values are assumptions
   supplied by the designer, and bracing components require explicit modeling.
3. **Reactions:** Python stores `K u` at supports. Rust subtracts all applied/nodalized
   loads so support reactions satisfy equilibrium. Reference fixtures retain this
   correction explicitly rather than claiming equality to the uncorrected output.
4. **Geometry and optimization:** Positive finite dimensions and wall limits are
   enforced. A box wall cannot exceed half the smaller outside dimension. Invalid
   candidates return errors; there is no artificial 10,000 m displacement limit.
   Maximum mass is enforced, and componentwise load checks preserve loaded joints.
5. **Existing Rust callers:** Self-weight is a deliberate default change. Assign
   material/section properties or explicitly opt out. Results are unavailable
   until analysis succeeds; raw area/modulus edits clear design metadata.
6. **Interchange:** Python does not understand directional metadata or custom
   sections. Native formats preserve them; strict Python export rejects models
   whose assumptions cannot be represented. Raw area/modulus-only models need
   material/section data before export.
7. **Scope:** No topology optimizer, optimizer backend, live matplotlib UI,
   geometric-stiffness eigenmodes, local/torsional buckling, nonlinear/post-buckling
   solver, or physical brace generator is included. These are outside the current
   TrussMe-style workflow or require a separate mechanics implementation.

## Example design concern

`cargo run --example directional_buckling` compares a 2 m A36 steel member with
a 6 × 12 mm rectangular section under 300 N plus its own weight. It initially
fails the 1.2 buckling-safety target in global X. Assigning `K=0.4` to that mode
raises its capacity enough for global Z to govern and the target to pass. This
demonstrates an effective-length assumption; it does not claim a particular
brace design provides that support. The example writes before/after reports,
SVGs, native models, and a numerical comparison.
