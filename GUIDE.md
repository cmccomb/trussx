# trussx usage guide

## Model setup and self-weight

`Truss::evaluate()` uses the framex spatial bar solver for linear axial
analysis with small displacements. Coordinate and section dimensions use SI
units. Each member contributes half its weight to each endpoint. The default
gravity vector is `[0.0, -9.80665, 0.0]` m/s². Use `set_gravity([0.0; 3])` for
applied-load-only analysis, or supply any finite acceleration vector.

For self-weight, assign material and section data through
`add_designed_member`, `add_default_member`, or `set_member_design`.
`set_member_properties(area, E)` clears the corresponding material and
section metadata. When gravity is enabled, a missing density produces
`AnalysisError::MissingDensity`. Use `add_designed_member` to validate member
endpoints during construction. After removals, reacquire identifiers
through `joints()` and `members()` because Petgraph can renumber them.

Analysis getters return `None` until a successful solve and after successful
model edits. A rejected edit preserves previous valid results. A safety
factor with zero demand is `Some(f64::INFINITY)`. A calculation that lacks
required properties returns `None`.

## Directional buckling

Set a transverse reference and effective length factors when section
orientation or end conditions matter.

```rust,ignore
truss.set_member_buckling(member, BucklingSettings {
    transverse_reference: Some([0.0, 0.0, 1.0]),
    effective_length_factors: [1.0, 0.4],
})?;
truss.evaluate()?;
let modes = truss.member_buckling_modes(member).unwrap();
let governing = truss.member_governing_buckling(member).unwrap();
let checks = Goals::default().evaluate(&truss)?;
```

The first direction is the transverse reference projected perpendicular
to the member. For a rectangle, it corresponds to the height used in
`w h³ / 12`. The second direction is the cross product of the member
direction and the first direction. With the reference omitted, trussx
uses the least-aligned global coordinate axis.

Each mode reports a global deflection direction, inertia, effective
length `K L`, Euler critical load `π² E I / (K L)²`, and factor of safety.
The lower critical load governs. When the capacities tie, the governing
query returns the first mode. The default effective length factor is
`K = 1` in each direction. Specify each K value as a modeling assumption
about bracing and end restraint. Include actual braces as model elements
to account for their stiffness and mass. Planar trusses still receive both
directional checks, including buckling out of plane.

Euler buckling is a member capacity calculation. The SVG arrows display
the governing capacity directions. The analysis model is linear elastic
and axial only, with Euler capacity checks for the two transverse directions.

## File exchange

Use `to_json` and `from_json` or `to_trs` and `from_trs` for strings.
Use `read_json`, `write_json`, `read_trs`, and `write_trs` with file paths.
Exports require complete material and section records and consistent
material names.

Native formats preserve custom sections, gravity, section orientation,
and effective length factors. In `.trs`, trussx stores the additional
metadata in a comment. Use `to_trussme_json()` to check that a model and its
assumptions can be represented in TrussMe 0.1. TrussMe 0.1 reads the legacy
section types and ignores additional metadata.

Legacy TrussMe imports select standard gravity and the strong-axis scalar
convention. `Truss::trussme_compatible()` also uses that convention. Use
`set_buckling_axis(BucklingAxis::Weak)` to select the governing critical load,
the default for new trusses. Reports and `Goals` evaluate both directions
under either convention.

## Optimization and reports

`OptimizationProblem::new(&truss, goals, optimize_joints, member_mode)`
defines variables for a caller-supplied optimizer. Use `initial_vector()`
and `bounds()` to initialize it. Use `generate(x)`, `objective(x)`, and
`evaluate(x)` for candidate models, mass, and constraint residuals.

Coordinate variables move unloaded free joints along eligible axes. Load
detection checks each component independently. Scaled section variables
preserve section proportions. Full section variables expose each dimension.
Custom sections use caller-defined sizing logic. Invalid geometry, wall
dimensions, and singular analyses give errors that the optimizer can handle.

Constraint residuals are dimensionless and feasible at `<= 0`. They check
buckling in two directions and yielding for each member, then global
limits for displacement and mass.

`report_markdown(&goals)` solves the model and reports member and joint
results with design checks. `to_svg(SvgOptions)` supports XY, XZ, and YZ
orthographic views with adjustable deformation amplification. Geometry
can be drawn before a solve. Deformation requires current analysis results.

For migration from 0.2 and numerical parity with TrussMe, see the
[changelog](CHANGELOG.md) and [parity notes](PARITY.md).
