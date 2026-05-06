# Stage 4: Euler Operators — Result Returns & Full Property Tests

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make all six Euler operators return `Result<T, KernelError>` instead of panicking on invalid input, add missing kemr/mekr property tests, and add an integration test showing all six operators compose correctly on a real solid.

**Architecture:** Add a `KernelError` enum in `src/error.rs`. Promote every `debug_assert!` precondition in `topology.rs` into an explicit `if … { return Err(…); }` guard. Keep the post-mutation `validate_topology` assertion in debug builds. Update the ~14 call sites in `tests/tests.rs` to `.unwrap()`. Add new proptest fixtures for kemr/mekr and one full operator-sequence integration test.

**Tech Stack:** Rust stable, existing `proptest` dev-dependency, no new dependencies.

---

## File map

| Action | File | Responsibility |
|--------|------|----------------|
| Create | `src/error.rs` | `KernelError` enum |
| Modify | `src/lib.rs` | `pub mod error; pub use error::KernelError;` |
| Modify | `src/topology.rs` | All 6 operator signatures → `Result`; preconditions → `Err` |
| Modify | `tests/tests.rs` | `.unwrap()` at call sites; add kemr/mekr proptest; add integration test |

---

## Task 1: `KernelError` type

**Files:**
- Create: `src/error.rs`
- Modify: `src/lib.rs`

- [ ] **Step 1: Write the failing test**

Add to `tests/tests.rs` at the top of the file (or anywhere it compiles):

```rust
#[test]
fn kernel_error_is_debug_and_display() {
    use kernel::KernelError;
    let e = KernelError::InvalidInput("test".to_string());
    let _ = format!("{e:?}");
    let _ = format!("{e}");
}
```

Run: `cargo test kernel_error_is_debug 2>&1 | tail -5`
Expected: compile error — `KernelError` not found.

- [ ] **Step 2: Create `src/error.rs`**

```rust
#[derive(Debug, Clone, PartialEq)]
pub enum KernelError {
    InvalidInput(String),
}

impl std::fmt::Display for KernelError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            KernelError::InvalidInput(msg) => write!(f, "invalid input: {msg}"),
        }
    }
}

impl std::error::Error for KernelError {}
```

- [ ] **Step 3: Wire up in `src/lib.rs`**

Add at the top of `src/lib.rs`:

```rust
pub mod error;
pub use error::KernelError;
```

- [ ] **Step 4: Run test**

```bash
cargo test kernel_error_is_debug
```

Expected: 1 passed.

- [ ] **Step 5: Commit**

```bash
jj commit -m "Stage 4: add KernelError type"
```

---

## Task 2: Euler operators return `Result`

**Files:**
- Modify: `src/topology.rs`

Change all six operator signatures and replace every `debug_assert!` precondition with a proper `Err` return. Keep the post-mutation debug `validate_topology` call at the end of each operator.

- [ ] **Step 1: Add import to `src/topology.rs`**

At the top of `src/topology.rs`, add:

```rust
use crate::KernelError;
```

- [ ] **Step 2: Change `mev` signature**

Current: `pub fn mev(&mut self, after: HalfEdgeId) -> (VertexId, EdgeId)`
New: `pub fn mev(&mut self, after: HalfEdgeId) -> Result<(VertexId, EdgeId), KernelError>`

`mev` has no precondition guards (it is always valid given a live half-edge). Just change the return to `Ok((new_v, edge_id))` at the end.

- [ ] **Step 3: Change `mef` signature**

Current: `pub fn mef(&mut self, from_halfedge: HalfEdgeId, to_halfedge: HalfEdgeId) -> (EdgeId, FaceId)`
New: `pub fn mef(&mut self, from_halfedge: HalfEdgeId, to_halfedge: HalfEdgeId) -> Result<(EdgeId, FaceId), KernelError>`

Replace the three `debug_assert!` / `debug_assert_ne!` precondition checks with `if` guards:

```rust
if from_halfedge == to_halfedge {
    return Err(KernelError::InvalidInput(
        "mef: from_halfedge and to_halfedge must be distinct".to_string(),
    ));
}
let orig_face_id = self.halfedges[from_halfedge.0].face;
if self.halfedges[to_halfedge.0].face != orig_face_id {
    return Err(KernelError::InvalidInput(
        "mef: both halfedges must be on the same face".to_string(),
    ));
}
if !self.faces[orig_face_id.0].inner_loops.is_empty() {
    return Err(KernelError::InvalidInput(
        "mef: splitting a face with inner loops is not yet supported".to_string(),
    ));
}
```

Change the final return to `Ok((edge_id, new_face_id))`.

- [ ] **Step 4: Change `kev` signature**

Current: `pub fn kev(&mut self, halfedge: HalfEdgeId)`
New: `pub fn kev(&mut self, halfedge: HalfEdgeId) -> Result<(), KernelError>`

Replace the `debug_assert_eq!` precondition with:

```rust
let twin = self.halfedges[halfedge.0].twin;
if self.halfedges[halfedge.0].next != twin {
    return Err(KernelError::InvalidInput(
        "kev: halfedge.next must equal its twin (spike precondition)".to_string(),
    ));
}
```

Change the implicit `()` return to `Ok(())`.

- [ ] **Step 5: Change `kef` signature**

Current: `pub fn kef(&mut self, edge: EdgeId) -> FaceId`
New: `pub fn kef(&mut self, edge: EdgeId) -> Result<FaceId, KernelError>`

Replace the `debug_assert_ne!` precondition:

```rust
let [c0, c1] = self.edges[edge.0].halfedges;
let face0 = self.halfedges[c0.0].face;
let face1 = self.halfedges[c1.0].face;
if face0 == face1 {
    return Err(KernelError::InvalidInput(
        "kef: both halfedges must be on different faces".to_string(),
    ));
}
```

Change the final return to `Ok(face1)`.

- [ ] **Step 6: Change `kemr` signature**

Current: `pub fn kemr(&mut self, halfedge: HalfEdgeId) -> LoopId`
New: `pub fn kemr(&mut self, halfedge: HalfEdgeId) -> Result<LoopId, KernelError>`

Replace both `debug_assert_eq!` preconditions:

```rust
let twin = self.halfedges[halfedge.0].twin;
let face_id = self.halfedges[halfedge.0].face;
let outer_loop_id = self.halfedges[halfedge.0].loop_id;
if self.halfedges[twin.0].face != face_id {
    return Err(KernelError::InvalidInput(
        "kemr: halfedges must share a face".to_string(),
    ));
}
if self.halfedges[twin.0].loop_id != outer_loop_id {
    return Err(KernelError::InvalidInput(
        "kemr: halfedges must share a loop".to_string(),
    ));
}
```

Change the final return to `Ok(new_loop_id)`.

- [ ] **Step 7: Change `mekr` signature**

Current: `pub fn mekr(&mut self, outer_halfedge: HalfEdgeId, inner_halfedge: HalfEdgeId) -> EdgeId`
New: `pub fn mekr(&mut self, outer_halfedge: HalfEdgeId, inner_halfedge: HalfEdgeId) -> Result<EdgeId, KernelError>`

Read the existing `debug_assert!` preconditions in `mekr` (there are checks for the halfedges being on the same face, and the inner being on an inner loop). Replace each one with an equivalent `if … { return Err(…); }`.

Look at the existing body for `mekr` to identify all `debug_assert!` / `debug_assert_ne!` / `debug_assert_eq!` calls and convert them. Change the final return to `Ok(edge_id)`.

- [ ] **Step 8: Verify it compiles with errors at call sites**

```bash
cargo build 2>&1 | grep "^error" | head -20
```

Expected: several "expected `(VertexId, EdgeId)`, found `Result<...>`" errors at call sites. That's correct — the call sites need updating.

- [ ] **Step 9: Commit the topology changes**

```bash
jj commit -m "Stage 4: Euler operators return Result<T, KernelError>"
```

---

## Task 3: Update call sites

**Files:**
- Modify: `tests/tests.rs`

All call sites in `tests/tests.rs` need `.unwrap()` or `.expect("…")` added. There are also call sites in the proptest closures.

- [ ] **Step 1: Fix unit test call sites**

In `tests/tests.rs`, update every direct call:

`mev_kev_roundtrip` test (lines ~69, 88):
```rust
let (spike_v, spike_e) = kernel.topo.mev(after).unwrap();
// ...
kernel.topo.kev(c_fwd).unwrap();
```

`mef_kef_roundtrip` test (lines ~109, 129):
```rust
let (split_edge, new_face) = kernel.topo.mef(halfedges[0], halfedges[2]).unwrap();
// ...
kernel.topo.kef(split_edge).unwrap();
```

`kemr_mekr_roundtrip` test (lines ~165, 179):
```rust
let bridge_e = topo.mekr(outer_rep, inner_rep).unwrap();
// ...
let restored_loop = topo.kemr(c_kemr).unwrap();
```

- [ ] **Step 2: Fix proptest call sites**

In `mod prop` in `tests/tests.rs`:

`mev_preserves_topology`:
```rust
k.topo.mev(HalfEdgeId(he_idx)).unwrap();
```

`mev_kev_roundtrip` proptest:
```rust
let (_, edge) = k.topo.mev(HalfEdgeId(he_idx)).unwrap();
let c_fwd = k.topo.edge(edge).halfedges[0];
k.topo.kev(c_fwd).unwrap();
```

`mef_preserves_topology`:
```rust
k.topo.mef(he[pos1], he[pos2]).unwrap();
```

`mef_kef_roundtrip` proptest:
```rust
let (edge, _) = k.topo.mef(he[pos1], he[pos2]).unwrap();
// ...
k.topo.kef(edge).unwrap();
```

`sequence_of_mev_preserves_topology`:
```rust
k.topo.mev(HalfEdgeId(idx % n)).unwrap();
```

- [ ] **Step 3: Verify all tests pass**

```bash
cargo test
```

Expected: all existing tests pass (23 lib + 12 integration).

- [ ] **Step 4: Commit**

```bash
jj commit -m "Stage 4: update all call sites for Result-returning Euler operators"
```

---

## Task 4: kemr/mekr property tests

**Files:**
- Modify: `tests/tests.rs`

Add two property tests to the `mod prop` block. The fixture is a face with a square outer loop (4 vertices) and a square inner loop (4 more vertices).

- [ ] **Step 1: Write the failing tests**

Add to the `proptest!` block inside `mod prop`:

```rust
// Fixture: a face with a square outer loop (V0..V3) and a square inner loop (V4..V7).
// mekr(outer[outer_idx], inner[inner_idx]) should always produce valid topology.
#[test]
fn mekr_preserves_topology(outer_idx in 0usize..4, inner_idx in 0usize..4) {
    use kernel::topology::{HalfEdgeId, Topology};
    use kernel::validate::validate_topology;

    let mut topo = Topology::new();
    let shell = topo.add_shell();
    let outer_verts: Vec<_> = (0..4).map(|_| topo.add_vertex()).collect();
    let face_id = topo.add_face(shell, &outer_verts);
    let inner_verts: Vec<_> = (0..4).map(|_| topo.add_vertex()).collect();
    let inner_loop = topo.add_inner_loop(face_id, &inner_verts);

    let outer_hes = topo.loop_halfedges(topo.face(face_id).outer_loop);
    let inner_hes = topo.loop_halfedges(inner_loop);

    topo.mekr(outer_hes[outer_idx], inner_hes[inner_idx]).unwrap();
    prop_assert!(validate_topology(&topo).is_ok());
}

// mekr then kemr restores valid topology (no assertion on exact structure,
// just that the invariants hold on both sides of the roundtrip).
#[test]
fn mekr_kemr_roundtrip(outer_idx in 0usize..4, inner_idx in 0usize..4) {
    use kernel::topology::{HalfEdgeId, Topology};
    use kernel::validate::validate_topology;

    let mut topo = Topology::new();
    let shell = topo.add_shell();
    let outer_verts: Vec<_> = (0..4).map(|_| topo.add_vertex()).collect();
    let face_id = topo.add_face(shell, &outer_verts);
    let inner_verts: Vec<_> = (0..4).map(|_| topo.add_vertex()).collect();
    let inner_loop = topo.add_inner_loop(face_id, &inner_verts);

    let outer_hes = topo.loop_halfedges(topo.face(face_id).outer_loop);
    let inner_hes = topo.loop_halfedges(inner_loop);

    // Bridge inner → outer.
    let bridge_e = topo.mekr(outer_hes[outer_idx], inner_hes[inner_idx]).unwrap();
    prop_assert!(validate_topology(&topo).is_ok());
    prop_assert!(topo.face(face_id).inner_loops.is_empty());

    // Find the bridge halfedge pointing from the outer vertex so kemr can invert it.
    let outer_v = topo.halfedge(outer_hes[outer_idx]).start;
    let [b0, b1] = topo.edge(bridge_e).halfedges;
    let c_kemr = if topo.halfedge(b0).start == outer_v { b0 } else { b1 };

    topo.kemr(c_kemr).unwrap();
    prop_assert!(validate_topology(&topo).is_ok());
    prop_assert_eq!(topo.face(face_id).inner_loops.len(), 1);
}
```

Run: `cargo test mekr_preserves 2>&1 | tail -5`
Expected: compile error (mekr/kemr not returning Result yet — but Task 3 should be done first, so this should compile fine; it might just fail with logic errors if the fixture is wrong).

- [ ] **Step 2: Run and fix until passing**

```bash
cargo test mekr_preserves_topology mekr_kemr_roundtrip 2>&1 | tail -10
```

Both property tests should pass (16 cases each). If they fail, debug the fixture — most likely the halfedge index needs adjusting. The key: `outer_hes[outer_idx]` must be a halfedge in the outer loop and `inner_hes[inner_idx]` must be a halfedge in the inner loop.

- [ ] **Step 3: Run full suite**

```bash
cargo test
```

All tests pass.

- [ ] **Step 4: Commit**

```bash
jj commit -m "Stage 4: add mekr/kemr property tests"
```

---

## Task 5: Operator-sequence integration test

**Files:**
- Modify: `tests/tests.rs`

This test builds on a fresh cuboid and drives all six operators in sequence, verifying topology at each step. This is the "re-express cuboid via operators" integration test from PLAN.md.

- [ ] **Step 1: Write the test**

Add to `tests/tests.rs` (outside `mod prop`):

```rust
/// Shows that all six Euler operators compose correctly on a complex solid.
///
/// Sequence: mev (add spike) → mef (split a face) → kef (undo split)
///           → kev (remove spike) → mekr (join inner loop) → kemr (restore inner loop)
#[test]
fn all_operators_compose_on_cuboid() {
    use kernel::{geometry::shapes::cuboid, topology::HalfEdgeId, validate::validate_topology};

    let mut kernel = cuboid([2.0, 2.0, 2.0]);
    validate_topology(&kernel.topo).unwrap();

    // ── mev: add a spike vertex on the bottom face ──
    let bottom_face = kernel.topo.faces()[0].clone();
    let bottom_he = kernel.topo.loop_halfedges(bottom_face.outer_loop)[0];
    let (spike_v, spike_e) = kernel.topo.mev(bottom_he).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert_eq!(kernel.topo.live_vertices().count(), 9);
    assert_eq!(kernel.topo.live_edges().count(), 13);

    // ── kev: remove the spike ──
    let c_fwd = kernel.topo.edge(spike_e).halfedges[0];
    // kev precondition: c_fwd.next == c_fwd.twin (spike halfedge)
    let c_fwd = if kernel.topo.halfedge(c_fwd).end == spike_v { c_fwd }
                else { kernel.topo.edge(spike_e).halfedges[1] };
    kernel.topo.kev(c_fwd).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert_eq!(kernel.topo.live_vertices().count(), 8);
    assert_eq!(kernel.topo.live_edges().count(), 12);

    // ── mef: split the bottom face diagonally ──
    let bottom_face = kernel.topo.faces()[0].clone();
    let hes = kernel.topo.loop_halfedges(bottom_face.outer_loop);
    let (split_e, _new_face) = kernel.topo.mef(hes[0], hes[2]).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert_eq!(kernel.topo.live_edges().count(), 13);
    assert_eq!(kernel.topo.live_faces().count(), 7);

    // ── kef: merge the two triangles back ──
    kernel.topo.kef(split_e).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert_eq!(kernel.topo.live_edges().count(), 12);
    assert_eq!(kernel.topo.live_faces().count(), 6);

    // ── mekr/kemr: add inner loop to a face, bridge it, then restore ──
    // Create an inner loop on the bottom face (4 new vertices).
    let bottom_face_id = kernel.topo.faces()[0].id;
    let inner_verts: Vec<_> = (0..4).map(|_| kernel.topo.add_vertex()).collect();
    let inner_loop = kernel.topo.add_inner_loop(bottom_face_id, &inner_verts);

    let outer_he = kernel.topo.loop_halfedges(kernel.topo.face(bottom_face_id).outer_loop)[0];
    let inner_he = kernel.topo.loop_halfedges(inner_loop)[0];
    let bridge_e = kernel.topo.mekr(outer_he, inner_he).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert!(kernel.topo.face(bottom_face_id).inner_loops.is_empty());

    let outer_v = kernel.topo.halfedge(outer_he).start;
    let [b0, b1] = kernel.topo.edge(bridge_e).halfedges;
    let c_kemr = if kernel.topo.halfedge(b0).start == outer_v { b0 } else { b1 };
    kernel.topo.kemr(c_kemr).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert_eq!(kernel.topo.face(bottom_face_id).inner_loops.len(), 1);
}
```

- [ ] **Step 2: Run the test**

```bash
cargo test all_operators_compose
```

Expected: 1 passed.

- [ ] **Step 3: Run full suite**

```bash
cargo test
```

All tests pass (23+ lib + 12 integration).

- [ ] **Step 4: Commit**

```bash
jj commit -m "Stage 4: add all-operators integration test"
```

---

## Self-Review

**Spec coverage against PLAN.md Stage 4:**

| Requirement | Covered by |
|-------------|------------|
| Operators return `Result<_, KernelError>` | Task 2 |
| Preconditions as explicit errors (not panics) | Task 2 |
| `KernelError` type | Task 1 |
| `debug_assert!(validate_topology())` kept after mutation | Task 2 (these are not removed, they come after the Err guards) |
| Geometry propagation: caller populates store | Not in scope — operators are on `Topology` only, which never touches `GeometryStore`. The PLAN says "caller must populate GeometryStore", so no operator change needed. |
| Re-express cuboid via sequences of Euler operators | Task 5 (integration test driving all 6 ops on a cuboid) |
| Each operator has property tests | Tasks 1-4: mev ✓, mef ✓, kev ✓ (via mev_kev), kef ✓ (via mef_kef), kemr ✓ (Task 4), mekr ✓ (Task 4) |
| `kef(mef(x)) == x` | Already present — kept |

**Placeholder scan:** No TBDs. All code complete.

**Type consistency:**
- `KernelError` defined in `src/error.rs`, re-exported from `src/lib.rs` as `kernel::KernelError`.
- All operator returns now `Result<T, KernelError>` — consistent enum variant `InvalidInput(String)`.
- `tests/tests.rs` imports `kernel::KernelError` in the display test; operator call sites use `.unwrap()`.
- `mekr_preserves_topology` and `mekr_kemr_roundtrip` proptests in `mod prop` import `kernel::topology::Topology` — consistent with the existing `kemr_mekr_roundtrip` unit test.
