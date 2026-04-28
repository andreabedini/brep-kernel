# Planar B-rep Kernel

This is a Rust scaffold for a topologically explicit boundary representation
kernel for planar-faced solids, plus a minimal `eframe`/`egui` viewer.

## What is here

- Stable handle types for vertices, edges, coedges, loops, faces, shells, and solids.
- A half-edge topology where every edge owns two oppositely oriented coedges.
- Planar face records with an outer loop and room for inner loops.
- A cuboid constructor that builds a closed manifold with outward-oriented faces.
- Validation for closed edges, twin consistency, loop links, face ownership,
  planarity, and Euler characteristic.
- A display mesh conversion and native egui viewer.

## Commands

```sh
cargo test
cargo run --bin brep-viewer
```

## Current Boundaries

This is intentionally a scaffold, not a finished modeling kernel. The next
useful layer is a small set of Euler operators such as `mev`, `mef`, `kemr`,
and `kfmrh`, followed by robust planar polygon handling for faces with holes.
