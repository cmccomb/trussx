[![crates.io](https://img.shields.io/crates/v/trussx.svg)](https://crates.io/crates/trussx)
[![docs.rs](https://docs.rs/trussx/badge.svg)](https://docs.rs/trussx)

# trussx

Build, analyze, and size pin-jointed trusses in 2D and 3D.

Rust **1.87+**.

## Quick start

```toml
[dependencies]
trussx = "0.3"
```

```rust
use trussx::{force, point, Axis, Truss};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut truss = Truss::new();
    let pin = truss.add_pinned_joint(point(0.0, 0.0, 0.0));
    let apex = truss.add_joint(point(2.5, 2.5, 0.0));
    let roller = truss.add_roller_joint(point(5.0, 0.0, 0.0), Axis::Y);
    for (a, b) in [(pin, apex), (pin, roller), (roller, apex)] {
        truss.add_default_member(a, b)?;
    }
    truss.add_out_of_plane_support(Axis::Z);
    truss.set_load(apex, force(0.0, -10_000.0, 0.0))?;
    truss.evaluate()?;

    println!("Mass (kg): {:?}", truss.mass());
    println!("Governing safety factor: {:?}", truss.factor_of_safety());
    Ok(())
}
```

Default members use A36 steel pipe. Standard gravity acts along global −Y.

## Capabilities

- Solve planar and spatial pin-jointed trusses with `framex` for
  displacements, reactions, signed member forces, and stresses.
- Size members using seven source-attributed materials and pipe, bar,
  rectangular, hollow rectangular, or custom sections.
- Check yielding, directional Euler buckling, mass, and displacement.
  Use solver-independent sizing and coordinate variables for optimization.
- Import and export JSON or `.trs`. Generate Markdown design reports or SVG
  projections with deformed geometry, force colors, and buckling directions.

## Cookbook

[Shortening of a compressed bar](COOKBOOK.md) with a runnable example and reference results.

## Examples

Run the design workflow or inspect the governing buckling direction from a
source checkout.

```sh
cargo run --example design_workflow
cargo run --example directional_buckling -- target/design-demo
```

The engx moving-trolley example applies beam support reactions to a truss.
[Example source](https://github.com/cmccomb/engx/blob/main/examples/linkage_loaded_deck.rs)

## Reference

- [API documentation](https://docs.rs/trussx)
- [Usage guide](https://github.com/cmccomb/trussx/blob/main/GUIDE.md)
- [TrussMe parity](https://github.com/cmccomb/trussx/blob/main/PARITY.md)
- [Changelog](https://github.com/cmccomb/trussx/blob/main/CHANGELOG.md)
- [Release guide](https://github.com/cmccomb/trussx/blob/main/RELEASING.md)
- [engx workspace](https://github.com/cmccomb/engx)

## License

[MIT](https://github.com/cmccomb/trussx/blob/main/LICENSE)
