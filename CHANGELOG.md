# Changelog

## 0.3.2 — 2026-12-22

- Match the engx family README layout and ship the expanded usage guide.
- Test the README quick start as crate documentation.
- Use the published framex 0.1.1 backend.

## 0.3.1 — 2026-12-21

- Use the `framex` spatial axial-bar solver for both planar and spatial
  trusses through the existing `Truss::evaluate` API.
- Retain trussx model validation, lumped self-weight, stress and yielding
  checks, directional Euler checks, and optimization constraints.
- Verify the backend against the published trussx 0.3.0 and the pinned
  TrussMe fixtures. The solver detects mechanisms using a scaled
  stiffness factorization.

## 0.3.0 — 2026-09-19

Trussx now supports a complete material/section-based truss design workflow,
including default self-weight and explicit directional buckling checks.

### Breaking behavior and migration

- Self-weight is enabled by default, using standard gravity along global -Y.
  Supply material/section data with `add_designed_member`, `add_default_member`,
  or `set_member_design`. Legacy area/modulus-only callers can retain their
  applied-load-only model with `set_gravity([0.0; 3])`. Missing density is an error.
- Displacement, force, stress, and safety getters return `None` until analysis
  succeeds and after any successful model edit, instead of returning zero/stale
  values. Rejected edits leave the previous valid model/results intact.
- New `AnalysisError` and `TrussEditError` variants require downstream exhaustive
  matches to be updated. Non-finite loads, positions, and properties are rejected.
  Yield strength must be finite and positive.
- Raw `set_member_properties` edits clear material/section metadata to avoid
  inconsistent stiffness, mass, and buckling properties.
- Rust 1.87 is now declared and tested as the minimum supported version, matching
  the minimum required by the existing nalgebra 0.34 dependency series.

### Added

- Seven nominal materials with source references and validated custom materials.
- Pipe, circular bar, solid/hollow rectangular, and custom-property sections.
- Pinned, roller, slotted, and planar support helpers and read-only model queries.
- Mass, maximum deflection, support reactions, and aggregate safety queries.
- Two transverse Euler modes per member with global directions, section
  orientation, separate effective length factors, critical loads, and governing
  mode selection. The lower directional capacity governs by default.
- JSON and TRS exchange with native metadata and checked TrussMe JSON export.
- Markdown design reports and SVG geometry/deformation/buckling projections.
- Solver-independent optimization helpers for joint coordinates and full/scaled
  section dimensions, mass objectives, and design constraints. Goals check both
  buckling directions, yielding, maximum deflection, and maximum mass.
- Numerical parity fixtures from seven actual TrussMe cases, including self-weight.

### Mechanics and interoperability

- Support reactions use `K u - f`, including applied loads and self-weight at
  supported degrees of freedom.
- `Truss::trussme_compatible()` and original TrussMe file imports retain TrussMe 0.1's
  legacy strong-axis scalar convention. Design goals and reports still check
  both directions. Native metadata preserves gravity/orientation/effective lengths;
  TrussMe 0.1 ignores those extensions, so use checked export for Python interchange.
- Zero demand has infinite safety, distinct from unavailable properties/results.
- Euler capacity checks do not model nonlinear/eigenvalue/local/torsional buckling
  or add physical braces. Effective lengths remain explicit design assumptions.

## 0.2.0 — 2025-10-17

Previous crates.io release: typed joint/member construction, applied-load linear
3D truss analysis, member property checks, and member yielding factors of safety.
