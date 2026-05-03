# Plan: Viewer UI Roadmap

This document is the UI counterpart to [PLAN.md](PLAN.md). Each section mirrors a kernel stage and describes what the viewer must do to expose and experiment with the new capability. The goal is that every kernel feature is immediately observable and interactively editable — not just exercised in unit tests.

---

## What the viewer is today (baseline)

Single `ViewerApp` struct owning one immutable `Solid` built at startup. Left panel shows entity counts, validation status, and camera sliders. Viewport supports click-to-pick (vertex > edge > face, highlighted yellow) and drag-to-orbit. Two wgpu pipelines (TriangleList for faces, LineList for edges) with an egui paint callback. Renderer is constructed once from a `DisplayMesh` — no update path exists.

**Structural gaps to close before anything else:**

1. **Dynamic mesh update.** `ViewportRenderer` needs an `update_mesh(&mut self, device, mesh)` method that re-uploads vertex buffers. Without this, no edit can be reflected on screen.

2. **Mutable solid.** `ViewerApp` must own the solid mutably. After any change: revalidate, rebuild `DisplayMesh`, call `update_mesh`.

3. **Per-entity colour map.** `face_vertices` / `edge_vertices` have hard-coded colours. Replace with a `HashMap<EntityId, [f32; 4]>` override parameter. This one mechanism will power tolerance health, face origins, classification overlays, and tessellation error — without special-casing each mode.

These three changes are prerequisites for everything below and can be done before any kernel stage lands.

---

## Foundational — topology debug overlays

The fastest way to fix B-rep bugs is to *see* the topology. These overlays should be implemented alongside the topology/geometry separation refactor — before or during Stage 2.

**Half-edge arrow overlay.** A render mode toggle that draws short directed arrows for each half-edge: starting at the midpoint of its edge, pointing toward the next vertex in the loop. Each arrow is coloured by loop membership. This makes loop structure immediately visible.

**Twin pair highlight.** When a half-edge is selected, draw its twin in a contrasting colour. Unpaired half-edges (a topology error) show as a distinct warning colour.

**Next/prev cycle display.** When a half-edge is selected, the inspector shows the full cycle: `he → he.next → he.next.next → …` until returning to `he`. Lists half-edge IDs and vertex IDs at each step.

**Face normal arrows.** A toggle that draws a short line from each face centroid along its outward normal (egui painter, not wgpu). Critical for diagnosing orientation bugs.

**Loop winding indicator.** For the selected face, colour its outer loop blue and any inner loops (holes) red. Combined with the half-edge arrows, winding errors become immediately visible.

**Debug dump buttons.** In the inspector, a "Debug" section with buttons:
- **Export .dot** — calls `kernel.dump_dot_topology()` and writes to a file; lets the user open it in Graphviz.
- **Export .obj** — calls `kernel.export_obj_debug()` for quick mesh inspection in Blender or MeshLab.
- **Export JSON** — full state dump for post-mortem analysis.

---

## Foundational — tolerance visualisation

When `edge_gaps` and face deviation fields are added to the geometry store:

**Inspector — selected entity panel.** Show observed gap or deviation alongside the entity ID. For edges: show `gap` and a small fraction bar displaying `gap / tol.edge_collapse` (green → amber → red as the ratio approaches 1.0).

**Viewport overlay — tolerance health.** A render mode toggle colours faces and edges by their gap/deviation ratio using the colour map mechanism:
- 0–50 %: neutral blue
- 50–90 %: amber
- 90–100 %: red
- > 100 %: bright red (invalid — gap exceeds tolerance)

**Validation panel.** Replace the single "valid / invalid" label with a table: max edge gap, max face deviation, Euler characteristic. Shows observed values alongside their tolerance bounds.

---

## Primitive creation & direct geometry editing

These can land alongside Stage 2 and are independent of Euler operators.

### Primitive creation

An "Add" section in the inspector with buttons for each example constructor: **Cuboid**, **Cylinder**, **Sphere**, **Cone**, **Torus** (as they are added to `src/examples/`). Each button calls the constructor, validates, builds a mesh, and loads it into the scene.

### Direct geometry editing

Select a vertex, edge, face, or solid, then manipulate it:

- **Click** to select (existing behaviour).
- **Click + drag on selected entity** to move it.
- A small on-screen gizmo (egui painter over the viewport, not wgpu) shows translate axes.

| Selection | Move | Rotate | Scale |
|-----------|------|--------|-------|
| Vertex | reposition directly | — | — |
| Edge | translate both endpoint vertices | rotate endpoints around midpoint | scale endpoints away from midpoint |
| Face | translate all boundary vertices along face normal (push/pull) | rotate boundary vertices around centroid | scale boundary vertices away from centroid |
| Solid | update per-solid transform matrix | update per-solid transform matrix | update per-solid transform matrix |

After any vertex/edge/face edit: recompute `edge_gap` for all incident edges, recompute face deviations, revalidate, rebuild mesh.

### Gizmo design

A minimal screen-space gizmo:
- Three coloured line segments from the selection centroid (red X, green Y, blue Z).
- Hovering over a segment highlights it.
- Dragging along a highlighted segment computes a world-space delta along that axis.
- A fourth handle (white circle) enables free movement on the view plane.

No wgpu changes required: painted entirely with `egui::Painter` after the wgpu pass.

---

## Stage 2 — Curved surfaces

The renderer handles UV-sampled meshes transparently (more triangles, same pipeline). The viewer adds surface-specific inspection.

**Face inspector.** When a curved face is selected, show its surface type and defining parameters: radius, axis direction, centre, etc. Display the surface ID from `GeometryStore` alongside the topology `FaceId` — reinforcing that they are distinct.

**Edge inspector.** When an edge is selected, show its curve type, curve ID, and parameter interval `[t_min, t_max]`.

**Face normals overlay.** Already described in the topology debug overlays section above — critical here for verifying curved surface orientation.

---

## Stage 3 — UV space panel

A second panel that appears when a face is selected: the **UV space view**.

A 2D `egui::Painter` area showing:
- The surface's natural parameter domain as a bounding rectangle.
- The outer loop's trim curves as 2D polylines in (u, v).
- Inner loops (holes) in a different colour.
- The selected half-edge highlighted.

This makes the abstract idea of a trimmed surface concrete: clicking a cylindrical face immediately shows its boundary in parameter space.

When a half-edge is selected, the inspector also shows `t_start`, `t_end`, `uv_start`, `uv_end`, and `endpoint_residual` from its `HalfEdgeGeom`.

---

## Stage 4 — Euler operators

The viewer becomes a topology workbench.

**Operations panel.** A collapsible section showing context-sensitive operator buttons:

| Selection | Available operations |
|-----------|----------------------|
| Two half-edges on same face | `mef` — split face |
| Half-edge on a face | `mev` — add edge + vertex |
| Edge | `kef` — merge faces, `kemr` — make inner loop |

Each button calls the operator, rebuilds the mesh, and revalidates. Errors from `KernelError` are shown in the validation panel.

**Undo / redo.** Euler operators are invertible by design. Maintain a `Vec<UndoEntry>` (inverse operator + arguments). Undo/redo buttons in the inspector; `Ctrl-Z` / `Ctrl-Shift-Z` as shortcuts. Direct geometry edits are also undoable: store old vertex positions.

**Live validation.** After every operation, all validation layers run and the panel updates. Invalid states are visible but do not block further editing.

---

## Stage 5 — Simple Boolean: two-solid scene

**Scene list.** Replace the single solid with a list:

```
Scene
├── Solid A  [●] [edit]
└── Solid B  [●] [edit]
```

Each entry has a visibility toggle and colour swatch. Clicking an entry makes it the active solid. The "Add" primitive buttons append to this list.

**Renderer.** Draw each solid with its own vertex buffers and colour from its swatch.

**Boolean panel.** Appears when exactly two solids are in the scene:
- Three buttons: **Union**, **Subtract (A − B)**, **Intersect**.
- A **Preview plan** button calls the staged algorithm up to the plan step and shows a summary (N split edges, M delete faces) without applying.
- Result replaces both entries and appears as "Result" in the scene list.
- Inspector shows `max_gap` and `max_face_deviation` from `BooleanResult`.

**Face origin colouring.** After a boolean, a "show face origins" toggle colours faces:
- Blue → from A
- Green → from B
- Orange → intersection seam

Uses the per-entity colour map mechanism.

---

## Stage 6 — General Boolean: debug views

**Intersection curve preview.** A "Preview intersection" button computes and renders the raw `IntersectionCurve` list as coloured line segments without modifying topology. Curve colour encodes uncertainty (green = tight, red = loose).

**Face classification overlay.** A "show classification" mode colours face fragments by their inside/outside result before final Boolean selection. Invaluable for diagnosing why fragments end up in the wrong output.

**Degeneracy log.** A scrollable text area below the validation panel listing detected degeneracies (coincident faces, tangential intersections, sliver fragments) with measured values vs tolerance bounds.

---

## Stage 7 — Assemblies

The per-solid transform becomes a first-class GPU uniform.

**Transform gizmo on solids.** Selecting a solid in the scene list enables the gizmo on the whole body. Move/rotate/scale update the `Transform` matrix without touching vertex data.

**Tolerance display.** Display the `Tolerance` struct fields at the top of the inspector. Warn if any solid has `max_gap > model_tolerance`.

---

## Stage 8 — Adaptive tessellation

**Tessellation controls.** A "Rendering" section in the inspector:
- Slider: chord-height target δ.
- Button: "Retessellate" — rebuilds `DisplayMesh` with the new target and calls `update_mesh`.
- Label: triangle count and time taken.

**Tessellation error overlay.** A render mode that colours triangles by actual chord-height deviation (green → red). Verifies the adaptive algorithm is hitting its target.

---

## Stage 9 — NURBS interrogation

**Curvature comb (curves).** When a NURBS edge is selected, draw a curvature comb: perpendicular spines along the curve with lengths proportional to curvature (egui painter).

**Gaussian curvature overlay.** For surfaces: colour faces by Gaussian curvature K = κ₁ × κ₂. Positive (elliptic), zero (cylindrical/flat), negative (saddle). Computed from `EvaluateSurface` second derivatives.

---

## Architectural decisions

1. **Dynamic renderer updates** (`update_mesh`) must land first. Everything else depends on it.

2. **Per-entity colour map** is the single rendering mechanism for all overlay modes. Avoids a proliferation of render pipelines or shader variants.

3. **Topology debug overlays** (half-edge arrows, twin pairs, loop winding) land alongside the topology/geometry separation refactor. They are part of the engineering infrastructure, not cosmetic additions.

4. **Scene list** must arrive before Stage 5. Adding multi-solid support after the fact into `ViewerApp` is painful — introduce the abstraction early even if it holds only one entry.

5. **Gizmo before Euler operators.** Direct position editing is useful immediately and does not require Euler operators. It also gives a concrete feel for what topology-preserving edits look like vs topology-changing ones.

6. **Inspector tabs.** Once the left panel grows past roughly four collapsible sections, switch to labelled tabs: **Scene**, **Selection**, **Operations**, **Rendering**. The scene tree and add-primitive buttons live in Scene; selected entity detail lives in Selection; Euler operator buttons live in Operations; colour modes and tessellation controls live in Rendering.

7. **Coordinate frame widget.** A small corner overlay (three coloured axis lines, 50 px) drawn with egui painter. Add it alongside the gizmo.

8. **The viewer is part of the engineering strategy, not cosmetic.** Every kernel invariant should be verifiable visually. If a bug can only be seen in unit test output and not in the viewer, add a debug overlay for it.
