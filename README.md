# brep-kernel

A learning exercise in computational geometry: building a B-rep (boundary representation) kernel from scratch in Rust, working toward an understanding of how systems like Parasolid are structured.

## What it is

A half-edge B-rep kernel with an interactive 3D viewer. Currently supports planar faces, closed manifold solids, and topological validation. The long-term plan is to grow it through analytic geometry, Euler operators, and eventually boolean operations — see [PLAN.md](PLAN.md).

The guiding principle throughout: **topology defines intent; geometry approximates it within tolerance.**

## Running

```sh
cargo run --bin brep-viewer   # interactive viewer
cargo test
```

## Status

Stage 1 (planar B-rep scaffold) is complete. Everything else is planned but not yet implemented.
