# trussx

Rust tools for constructing, analyzing, and designing pin-jointed trusses in 3D.
Version 0.3 adds the main [TrussMe](https://github.com/cmccomb/TrussMe)
workflows with explicit directional buckling and self-weight.

Requires **Rust 1.87 or newer**. Install with `cargo add trussx@0.3`. The `0.3`
series deliberately changes the `0.2` behavior described below. See
[CHANGELOG.md](CHANGELOG.md) and [RELEASING.md](RELEASING.md).

```rust
use trussx::{force, point, Axis, Truss};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut truss = Truss::new(); // Includes standard gravity along -Y.
    let pin = truss.add_pinned_joint(point(0.0, 0.0, 0.0));
    let apex = truss.add_joint(point(2.5, 2.5, 0.0));
    let roller = truss.add_roller_joint(point(5.0, 0.0, 0.0), Axis::Y);
    for (a, b) in [(pin, apex), (pin, roller), (roller, apex)] {
        truss.add_default_member(a, b)?; // A36 steel, pipe r=0.02 m, t=0.002 m.
    }
    truss.add_out_of_plane_support(Axis::Z);
    truss.set_load(apex, force(0.0, -10_000.0, 0.0))?;
    truss.evaluate()?;
    println!("Mass: {:?} kg; safety: {:?}", truss.mass(), truss.factor_of_safety());
    Ok(())
}
```

## Design capabilities

- Seven named materials with provenance, or validated custom material records.
- Pipe, circular bar, solid rectangle (`Square`), hollow rectangle (`Box`), and
  custom area/principal-inertia sections. Dimensions use SI units.
- Pinned, roller, slotted, and out-of-plane supports; loads, joint movement,
  topology editing, self-weight, displacements, forces, stresses, and reactions.
- Total mass, maximum displacement, yielding safety, and two transverse Euler
  buckling modes for each member.
- Native JSON and `.trs` exchange, with checked export to TrussMe JSON.
- Markdown reports and SVG projections with force colors, deformed geometry,
  and governing buckling directions.
- Solver-independent joint/section design variables, bounds, candidate generation,
  mass objectives, and explicit directional buckling/design constraints.

See [PARITY.md](PARITY.md) for the mapping, numerical evidence, and differences.

## Buckling is a directional design check

Configure each member before analysis, then inspect both modes:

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

The first direction is the transverse reference projected perpendicular to the
member; the second is the member direction crossed with the first. For a rectangle,
the first deflection direction corresponds to its height, with inertia `w h³ / 12`.
If no reference is specified, the least-aligned global axis supplies one. Specify
the reference explicitly when a rectangle's physical orientation matters.

Each mode reports global deflection direction, inertia, effective length `K L`,
critical compressive load `π² E I / (K L)²`, and factor of safety. The lower
critical load governs. Equal critical loads mean the governing direction is not
unique; the first mode is returned deterministically. K defaults to 1 in both
directions. Different K values represent caller-supplied bracing/end-condition
assumptions; they do not insert braces, their mass, or stiffness into the model.
Planar nodal restraints do not automatically suppress out-of-plane member buckling.

Analysis uses the `framex` spatial bar solver for small displacements.
Trussx computes self-weight, stresses, and Euler member capacity checks. It
does not solve a geometric-stiffness eigenproblem or model local/torsional buckling,
imperfections, nonlinear response, or post-buckling deformation. SVG direction
marks indicate capacity directions, not eigenmode shapes.

## Self-weight and migration from 0.2

**Self-weight is now on by default**, as it already is in TrussMe. Every member's
mass contributes half its weight to each endpoint, using `[0, -9.80665, 0]` m/s².
`set_gravity([0.0; 3])` explicitly disables it; other finite vectors are supported.

Older code using only `add_member` and `set_member_properties(area, E)` must either
assign material/section data with `set_member_design` or explicitly disable gravity.
Missing density produces `AnalysisError::MissingDensity`; it is never silently
treated as zero. `set_member_properties` clears material/section metadata so it
cannot become inconsistent with the supplied area/modulus.

All analysis-result getters return `None` before successful analysis and after
edits. No-load safety is `Some(f64::INFINITY)`; incomplete properties give `None`.
Unknown/invalid edits return errors and leave previous valid results intact.
The legacy unchecked `add_member` requires valid endpoint indices; use
`add_designed_member` for checked construction. Petgraph removals can renumber
other identifiers; reacquire IDs through `joints()`/`members()` after removals.

## File exchange

`to_json`/`from_json` and `to_trs`/`from_trs` work on strings; `read_json`,
`write_json`, `read_trs`, and `write_trs` use explicit paths. Export requires
complete material/section data and unique, consistent material names.
Custom sections round-trip in native files, but cannot be read by TrussMe 0.1.

Native files preserve gravity, section orientation, and K values in `trussx`
metadata (a comment in `.trs`). **TrussMe 0.1 ignores this metadata.** Use
`to_trussme_json()` for a checked export that rejects unrepresentable assumptions.
Importing an original TrussMe file selects its standard gravity and legacy
strong-axis scalar convention. `set_buckling_axis(BucklingAxis::Weak)` selects
the lower directional critical load. `Truss::new()` uses this governing check;
`Truss::trussme_compatible()` explicitly chooses TrussMe 0.1's scalar convention.
`Goals` and reports always check both directions, even in compatibility mode.

## Optimization and reports

`OptimizationProblem::new(&truss, goals, optimize_joints, member_mode)` provides
`initial_vector()`, `bounds()`, `generate(x)`, `objective(x)`, and `evaluate(x)`.
Only unloaded free joints move, excluding a planar support direction. Scaled
member variables are radius/width values that preserve section proportions;
full variables expose each dimension. Custom sections require caller-defined
sizing logic. Invalid candidate geometry, walls, or singular structures return
errors for the optimizer to handle; no optimizer backend is imposed.

Constraint residuals are dimensionless and feasible at `<= 0`. They check two
buckling directions and yielding for each member, then maximum displacement and
mass. Unlike TrussMe 0.1's helpers, maximum mass is enforced and loaded joints are
recognized componentwise even when their force components sum to zero.

`report_markdown(&goals)` analyzes the model and reports design checks and member/
joint results. `to_svg(SvgOptions)` generates an orthographic projection; request
XY, XZ, or YZ and a displacement amplification. SVG needs current analysis for
deformation overlays. Basic geometry can be drawn before analysis.

```sh
cargo run --example design_workflow
cargo run --example directional_buckling -- target/design-demo
cargo test
cargo clippy --all-targets -- -D warnings
cargo fmt --check
```
