# trussx cookbook

Run the recipe from a checkout of this crate. The Rust source shows the
inputs, calculation, and numerical checks.

## Shortening of a compressed bar

### Problem

Calculate how far the loaded end of an axial member moves.

### Run

```sh
cargo run --example simple
```

[Runnable Rust source](examples/simple.rs)

### Inputs and units

Use a 1 m steel bar with 0.01 m² cross-sectional area and Young's
modulus of 200 GPa. Restrain both ends transverse to the bar, fix the
first end in x, and apply −1,000 N in x at the free end. Gravity is zero.

### Expected results

The free end's displacement is −5.000e-7 m along x. The example
checks the signed result against the axial deformation formula.

### How it works

Define one member and evaluate the truss. Its axial stiffness is
`E A / L`, so the signed displacement is `F L / (E A)`.

### Combine with EngX

Apply forces at truss joints from a [framex](https://github.com/cmccomb/framex)
deck model in the [linkage-loaded deck](https://github.com/cmccomb/engx/blob/main/examples/linkage_loaded_deck.md).
