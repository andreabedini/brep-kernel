use super::GeometryMetrics;
use super::ProjectedVertex;
use super::ViewParams;
use super::ViewportCallback;
use super::ViewportRenderer;
use super::distance_to_segment;
use super::make_mvp;
use super::point_in_triangle;
use super::project_to_screen;
use super::{GpuVertex, edge_vertices, face_vertices};

use eframe::egui::{Color32, Pos2, Rect, Sense, Shape, Stroke, Vec2};
use eframe::egui_wgpu;
use eframe::wgpu;

use glam::DVec3;

use cadvibes::Kernel;
use cadvibes::algorithms::boolean::{BoolOp, boolean};
use cadvibes::geometry::shapes::{cuboid, square_lamina};
use cadvibes::geometry::{face_normal, halfedge_direction, loop_winding};
use cadvibes::mesh::DisplayMesh;
use cadvibes::tolerance::Tolerance;
use cadvibes::topology::{EdgeId, FaceId, LoopId, VertexId};
use cadvibes::validate::{
    ValidationError, validate_geometry_attachment, validate_kernel, validate_topology,
};

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

/// Camera-distance (zoom) bounds and the per-click/scroll multiplicative step.
/// Smaller distance is closer to the model.
const ZOOM_MIN: f32 = 1.2;
const ZOOM_MAX: f32 = 12.0;
const ZOOM_STEP: f32 = 1.25;

/// How the wgpu faces/edges are coloured. The single mechanism behind every
/// colour overlay: each mode produces a per-entity colour-override map (for the
/// active body), which is baked into the vertex stream on upload. Selection
/// highlight is layered on top of whichever mode is active.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum RenderMode {
    /// Default shaded faces and neutral edges; no overrides except selection.
    Shaded,
    /// Faces and edges coloured by their gap/deviation ratio against tolerance.
    ToleranceHealth,
}

/// Which primitive the "add" control will build.
#[derive(Clone, Copy, PartialEq, Eq)]
enum PrimitiveKind {
    Cuboid,
    SquareLamina,
}

/// One body in the scene: a kernel plus the display/interaction state derived
/// from it. `offset` is a pure translation applied at display time and folded
/// into a clone for boolean operands (`evaluated`) — the stored `kernel` always
/// stays in its own canonical coordinates so its validators remain meaningful.
pub(crate) struct Body {
    name: String,
    kernel: Kernel,
    offset: DVec3,
    visible: bool,
    mesh: DisplayMesh,
    topo_check: Result<(), ValidationError>,
    attach_check: Result<(), ValidationError>,
    kernel_check: Result<(), ValidationError>,
    metrics: GeometryMetrics,
}

impl Body {
    fn new(name: impl Into<String>, kernel: Kernel, tol: &Tolerance) -> Self {
        let mesh = DisplayMesh::from_kernel(&kernel);
        let topo_check = validate_topology(&kernel.topo);
        let attach_check = validate_geometry_attachment(&kernel, tol);
        let kernel_check = validate_kernel(&kernel, tol);
        let metrics = GeometryMetrics::compute(&kernel, tol);
        Self {
            name: name.into(),
            kernel,
            offset: DVec3::ZERO,
            visible: true,
            mesh,
            topo_check,
            attach_check,
            kernel_check,
            metrics,
        }
    }

    /// Re-run tessellation, all three validators, and metrics after the kernel
    /// or the active tolerance changed.
    fn recompute(&mut self, tol: &Tolerance) {
        self.mesh = DisplayMesh::from_kernel(&self.kernel);
        self.topo_check = validate_topology(&self.kernel.topo);
        self.attach_check = validate_geometry_attachment(&self.kernel, tol);
        self.kernel_check = validate_kernel(&self.kernel, tol);
        self.metrics = GeometryMetrics::compute(&self.kernel, tol);
    }

    /// The kernel with this body's `offset` folded into vertex positions — the
    /// form used as a boolean operand so bodies interact in world space.
    fn evaluated(&self) -> Kernel {
        let mut kernel = self.kernel.clone();
        for position in kernel.geom.vertex_positions.iter_mut() {
            *position += self.offset;
        }
        kernel
    }
}

pub(crate) struct ViewerApp {
    scene: Vec<Body>,
    active: Option<usize>,
    tolerance: Tolerance,

    // "Add primitive" form state.
    new_kind: PrimitiveKind,
    new_size: [f64; 3],
    new_lamina: f64,

    // Boolean operand selection.
    bool_a: Option<usize>,
    bool_b: Option<usize>,
    bool_op: BoolOp,

    // Textual outputs.
    last_report: Option<String>,
    export_view: Option<(String, String)>,

    yaw: f32,
    pitch: f32,
    zoom: f32,
    show_faces: bool,
    show_edges: bool,
    show_normals: bool,
    show_winding: bool,
    show_halfedges: bool,
    render_mode: RenderMode,
    selection: Option<Selection>,
    renderer: Arc<Mutex<ViewportRenderer>>,
}

impl ViewerApp {
    pub(crate) fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let tolerance = Tolerance::default();
        let seed = Body::new("cuboid 1", cuboid([2.0, 1.4, 1.2]), &tolerance);
        let render_state = cc
            .wgpu_render_state
            .as_ref()
            .expect("viewer is configured to use the WGPU renderer");

        let renderer = Arc::new(Mutex::new(ViewportRenderer::new(
            &render_state.device,
            render_state.target_format,
            &seed.mesh,
        )));

        let mut app = Self {
            scene: vec![seed],
            active: Some(0),
            tolerance,
            new_kind: PrimitiveKind::Cuboid,
            new_size: [1.0, 1.0, 1.0],
            new_lamina: 2.0,
            bool_a: Some(0),
            bool_b: None,
            bool_op: BoolOp::Union,
            last_report: None,
            export_view: None,
            yaw: 0.65,
            pitch: 0.45,
            zoom: 3.2,
            show_faces: true,
            show_edges: true,
            show_normals: false,
            show_winding: false,
            show_halfedges: false,
            render_mode: RenderMode::Shaded,
            selection: None,
            renderer,
        };
        app.upload_scene(&render_state.device);
        app
    }

    fn active_body(&self) -> Option<&Body> {
        self.active.and_then(|index| self.scene.get(index))
    }

    // ── GPU upload ──────────────────────────────────────────────────────────

    /// Build the combined face/edge vertex streams for every visible body:
    /// per-body positions are offset by `body.offset`, and the active body's
    /// vertices carry the current colour overrides while the rest render shaded.
    fn combined_vertices(&self) -> (Vec<GpuVertex>, Vec<GpuVertex>) {
        let (active_faces, active_edges) = self.color_overrides();
        let empty_faces: HashMap<FaceId, [f32; 4]> = HashMap::new();
        let empty_edges: HashMap<EdgeId, [f32; 4]> = HashMap::new();

        let mut faces = Vec::new();
        let mut edges = Vec::new();
        for (index, body) in self.scene.iter().enumerate() {
            if !body.visible {
                continue;
            }
            let is_active = self.active == Some(index);
            let (face_colors, edge_colors) = if is_active {
                (&active_faces, &active_edges)
            } else {
                (&empty_faces, &empty_edges)
            };
            let mut body_faces = face_vertices(&body.mesh, face_colors);
            let mut body_edges = edge_vertices(&body.mesh, edge_colors);
            let offset = body.offset.as_vec3();
            for vertex in &mut body_faces {
                vertex.position += offset;
            }
            for vertex in &mut body_edges {
                vertex.position += offset;
            }
            faces.append(&mut body_faces);
            edges.append(&mut body_edges);
        }
        (faces, edges)
    }

    fn upload_scene(&mut self, device: &wgpu::Device) {
        let (faces, edges) = self.combined_vertices();
        self.renderer.lock().unwrap().upload(device, &faces, &edges);
    }

    /// Rebuild and re-upload the whole scene. Call after any change that affects
    /// geometry, colour, selection, visibility, or the active body.
    pub(crate) fn rebuild_gpu(&mut self, frame: &eframe::Frame) {
        if let Some(state) = frame.wgpu_render_state() {
            self.upload_scene(&state.device);
        }
    }

    /// Compute the per-entity colour-override maps for the active body under the
    /// active `RenderMode`, then layer the selection highlight on top so the
    /// selected entity is always visible regardless of mode.
    fn color_overrides(&self) -> (HashMap<FaceId, [f32; 4]>, HashMap<EdgeId, [f32; 4]>) {
        let mut face_colors: HashMap<FaceId, [f32; 4]> = HashMap::new();
        let mut edge_colors: HashMap<EdgeId, [f32; 4]> = HashMap::new();

        let Some(body) = self.active_body() else {
            return (face_colors, edge_colors);
        };

        if self.render_mode == RenderMode::ToleranceHealth {
            let tol = body.metrics.model_tolerance;
            let ratio = |value: f64| if tol > 0.0 { value / tol } else { 0.0 };
            for edge in body.kernel.topo.live_edges() {
                let gap = body.kernel.geom.edge_gaps[edge.id.0];
                edge_colors.insert(edge.id, health_color(ratio(gap)));
            }
            for face in body.kernel.topo.live_faces() {
                let plane = body.kernel.geom.face_plane(face.id);
                let deviation = body
                    .kernel
                    .topo
                    .loop_halfedges(face.outer_loop)
                    .into_iter()
                    .map(|he| body.kernel.topo.halfedge(he).start)
                    .map(|vid| plane.signed_distance(body.kernel.geom.vertex_position(vid)).abs())
                    .fold(0.0_f64, f64::max);
                face_colors.insert(face.id, health_color(ratio(deviation)));
            }
        }

        const HIGHLIGHT: [f32; 4] = [0.96, 0.72, 0.18, 0.70];
        match self.selection {
            Some(Selection::Face(id)) => {
                face_colors.insert(id, HIGHLIGHT);
            }
            Some(Selection::Edge(id)) => {
                edge_colors.insert(id, HIGHLIGHT);
            }
            _ => {}
        }
        (face_colors, edge_colors)
    }
}

impl eframe::App for ViewerApp {
    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        egui::Panel::left("inspector")
            .resizable(true)
            .default_size(300.0)
            .show_inside(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    self.scene_section(ui, frame);
                    ui.separator();
                    self.active_body_section(ui, frame);
                    ui.separator();
                    self.selection_section(ui);
                    ui.separator();
                    self.boolean_section(ui, frame);
                    ui.separator();
                    self.tolerance_section(ui, frame);
                    ui.separator();
                    self.view_section(ui, frame);
                    ui.separator();
                    self.export_section(ui);
                    if let Some(report) = &self.last_report {
                        ui.separator();
                        ui.label("Last report:");
                        ui.monospace(report);
                    }
                });
            });

        if self.export_view.is_some() {
            egui::Panel::bottom("export_panel")
                .resizable(true)
                .default_size(220.0)
                .show_inside(ui, |ui| {
                    let title = self
                        .export_view
                        .as_ref()
                        .map(|(t, _)| t.clone())
                        .unwrap_or_default();
                    ui.horizontal(|ui| {
                        ui.heading(title);
                        if ui.button("close").clicked() {
                            self.export_view = None;
                        }
                    });
                    if let Some((_, content)) = &mut self.export_view {
                        egui::ScrollArea::vertical().show(ui, |ui| {
                            ui.add(
                                egui::TextEdit::multiline(content)
                                    .code_editor()
                                    .desired_width(f32::INFINITY),
                            );
                        });
                    }
                });
        }

        egui::CentralPanel::default().show_inside(ui, |ui| {
            let (rect, response) =
                ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
            if response.dragged() {
                let delta = response.drag_delta();
                self.yaw += delta.x * 0.008;
                self.pitch = (self.pitch + delta.y * 0.008).clamp(-1.3, 1.3);
                ui.ctx().request_repaint();
            }
            // Scroll wheel zooms: wheel up (positive) moves the camera closer.
            if response.hovered() {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                if scroll != 0.0 {
                    self.zoom_by((1.0 - scroll * 0.0015).clamp(0.5, 1.5));
                    ui.ctx().request_repaint();
                }
            }
            if response.clicked() {
                self.selection = response
                    .interact_pointer_pos()
                    .and_then(|position| self.pick(rect, position));
                self.rebuild_gpu(frame);
            }

            ui.painter()
                .rect_filled(rect, 0.0, Color32::from_rgb(247, 248, 245));

            ui.painter().add(egui_wgpu::Callback::new_paint_callback(
                rect,
                ViewportCallback {
                    renderer: Arc::clone(&self.renderer),
                    params: ViewParams {
                        yaw: self.yaw,
                        pitch: self.pitch,
                        zoom: self.zoom,
                        viewport_size: [rect.width(), rect.height()],
                        show_faces: self.show_faces,
                        show_edges: self.show_edges,
                    },
                },
            ));
            self.paint_selection(ui.painter(), rect);
            self.paint_overlays(ui.painter(), rect);
        });
    }
}

// ── UI sections ─────────────────────────────────────────────────────────────

impl ViewerApp {
    /// Scene body list (visibility, selection, delete) plus the parametric
    /// "add primitive" controls.
    fn scene_section(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        ui.heading("Scene");

        let mut to_select: Option<usize> = None;
        let mut to_delete: Option<usize> = None;
        let mut dirty = false;

        for index in 0..self.scene.len() {
            ui.horizontal(|ui| {
                let mut visible = self.scene[index].visible;
                if ui.checkbox(&mut visible, "").changed() {
                    self.scene[index].visible = visible;
                    dirty = true;
                }
                let selected = self.active == Some(index);
                let valid = self.scene[index].kernel_check.is_ok();
                let dot = if valid {
                    Color32::from_rgb(50, 145, 80)
                } else {
                    Color32::from_rgb(190, 70, 55)
                };
                ui.colored_label(dot, "●");
                if ui
                    .selectable_label(selected, &self.scene[index].name)
                    .clicked()
                {
                    to_select = Some(index);
                }
                if ui.small_button("✕").clicked() {
                    to_delete = Some(index);
                }
            });
        }

        ui.add_space(4.0);
        ui.label("Add primitive");
        egui::ComboBox::from_id_salt("prim_kind")
            .selected_text(match self.new_kind {
                PrimitiveKind::Cuboid => "Cuboid",
                PrimitiveKind::SquareLamina => "Square lamina",
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut self.new_kind, PrimitiveKind::Cuboid, "Cuboid");
                ui.selectable_value(
                    &mut self.new_kind,
                    PrimitiveKind::SquareLamina,
                    "Square lamina",
                );
            });
        match self.new_kind {
            PrimitiveKind::Cuboid => {
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.new_size[0]).speed(0.1).prefix("x "));
                    ui.add(egui::DragValue::new(&mut self.new_size[1]).speed(0.1).prefix("y "));
                    ui.add(egui::DragValue::new(&mut self.new_size[2]).speed(0.1).prefix("z "));
                });
            }
            PrimitiveKind::SquareLamina => {
                ui.add(egui::DragValue::new(&mut self.new_lamina).speed(0.1).prefix("size "));
            }
        }
        if ui.button("Add").clicked() {
            let (kernel, base) = match self.new_kind {
                PrimitiveKind::Cuboid => (cuboid(self.new_size), "cuboid"),
                PrimitiveKind::SquareLamina => (square_lamina(self.new_lamina), "lamina"),
            };
            let name = format!("{base} {}", self.scene.len() + 1);
            let body = Body::new(name, kernel, &self.tolerance);
            self.scene.push(body);
            self.active = Some(self.scene.len() - 1);
            self.selection = None;
            dirty = true;
        }

        if let Some(index) = to_select {
            self.active = Some(index);
            self.selection = None;
            dirty = true;
        }
        if let Some(index) = to_delete {
            self.scene.remove(index);
            self.active = adjust_index(self.active, index);
            self.bool_a = adjust_index(self.bool_a, index);
            self.bool_b = adjust_index(self.bool_b, index);
            self.selection = None;
            dirty = true;
        }

        if dirty {
            self.rebuild_gpu(frame);
        }
    }

    /// Counts, Euler characteristic, offset editor, per-validator status,
    /// metrics, and the normalize action for the active body.
    fn active_body_section(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        ui.heading("Active body");
        let Some(active) = self.active else {
            ui.label("no active body");
            return;
        };

        {
            let body = &self.scene[active];
            let topo = &body.kernel.topo;
            ui.label(format!("name: {}", body.name));
            ui.label(format!("vertices: {}", topo.vertices().len()));
            ui.label(format!("edges: {}", topo.edges().len()));
            ui.label(format!("halfedges: {}", topo.halfedges().len()));
            ui.label(format!("loops: {}", topo.loops().len()));
            ui.label(format!("faces: {}", topo.faces().len()));
            ui.label(format!("shells: {}", topo.shells().len()));
            ui.label(format!("Euler V-E+F: {}", topo.euler_characteristic()));
        }

        // Offset only affects display/boolean-eval, never stored-kernel validity.
        let mut offset = self.scene[active].offset;
        let mut offset_changed = false;
        ui.horizontal(|ui| {
            ui.label("offset");
            offset_changed |= ui
                .add(egui::DragValue::new(&mut offset.x).speed(0.05).prefix("x "))
                .changed();
            offset_changed |= ui
                .add(egui::DragValue::new(&mut offset.y).speed(0.05).prefix("y "))
                .changed();
            offset_changed |= ui
                .add(egui::DragValue::new(&mut offset.z).speed(0.05).prefix("z "))
                .changed();
        });
        if offset_changed {
            self.scene[active].offset = offset;
            self.rebuild_gpu(frame);
        }

        ui.add_space(4.0);
        validator_row(ui, "topology", &self.scene[active].topo_check);
        validator_row(ui, "geometry attach", &self.scene[active].attach_check);
        validator_row(ui, "kernel (both)", &self.scene[active].kernel_check);

        self.metrics_grid(ui, active);

        if ui.button("Normalize").clicked() {
            let tol = self.tolerance;
            let report = self.scene[active].kernel.normalize(&tol);
            self.scene[active].recompute(&tol);
            self.last_report = Some(format!(
                "normalize: merged {} faces, dissolved {} vertices, collapsed {} edges; \
                 max_gap {:.2e}, max_face_dev {:.2e}",
                report.faces_merged,
                report.vertices_dissolved,
                report.edges_collapsed,
                report.max_gap,
                report.max_face_deviation,
            ));
            self.selection = None;
            self.rebuild_gpu(frame);
        }
    }

    fn metrics_grid(&self, ui: &mut egui::Ui, active: usize) {
        let metrics = &self.scene[active].metrics;
        let tol = metrics.model_tolerance;
        let gap = metrics.max_edge_gap;
        let dev = metrics.max_face_deviation;
        let gap_ratio = if tol > 0.0 { gap / tol } else { 0.0 };
        let dev_ratio = if tol > 0.0 { dev / tol } else { 0.0 };
        egui::Grid::new("validation_metrics")
            .num_columns(3)
            .striped(true)
            .spacing([12.0, 4.0])
            .show(ui, |ui| {
                ui.strong("metric");
                ui.strong("observed");
                ui.strong("bound");
                ui.end_row();

                ui.label("max edge gap");
                ui.colored_label(
                    ratio_text_color(gap_ratio),
                    format!("{gap:.2e} ({gap_ratio:.2}×)"),
                );
                ui.label(format!("{tol:.0e}"));
                ui.end_row();

                ui.label("max face dev");
                ui.colored_label(
                    ratio_text_color(dev_ratio),
                    format!("{dev:.2e} ({dev_ratio:.2}×)"),
                );
                ui.label(format!("{tol:.0e}"));
                ui.end_row();
            });
    }

    /// Detail readout for the selected entity of the active body, exercising the
    /// topology queries, geometry accessors, and orientation functions.
    fn selection_section(&mut self, ui: &mut egui::Ui) {
        ui.heading("Selection");
        let Some(body) = self.active_body() else {
            ui.label("no active body");
            return;
        };
        let topo = &body.kernel.topo;
        let geom = &body.kernel.geom;
        match self.selection {
            None => {
                ui.label("nothing selected — click a vertex, edge, or face");
            }
            Some(Selection::Vertex(id)) => {
                let pos = geom.vertex_position(id);
                ui.label(format!("Vertex {}", id.0));
                ui.label(format!("pos: ({:.3}, {:.3}, {:.3})", pos.x, pos.y, pos.z));
                ui.label(format!("valence: {}", topo.vertex_valence(id)));
                let neighbors: Vec<usize> =
                    topo.vertex_neighbors(id).iter().map(|v| v.0).collect();
                ui.label(format!("neighbors: {neighbors:?}"));
            }
            Some(Selection::Edge(id)) => {
                let edge = topo.edge(id);
                ui.label(format!("Edge {}", id.0));
                ui.label(format!(
                    "vertices: {} → {}",
                    edge.vertices[0].0, edge.vertices[1].0
                ));
                let gap = geom.edge_gaps.get(id.0).copied().unwrap_or(0.0);
                ui.label(format!("gap: {gap:.3e}"));
                let (curve, interval) = geom.edge_curve(id);
                ui.label(format!("curve: {curve:?}"));
                ui.label(format!("interval: [{:.3}, {:.3}]", interval.start, interval.end));
                let dir = halfedge_direction(&body.kernel, edge.halfedges[0]);
                ui.label(format!("he[0] dir: ({:.3}, {:.3}, {:.3})", dir.x, dir.y, dir.z));
            }
            Some(Selection::Face(id)) => {
                let face = topo.face(id);
                ui.label(format!("Face {}", id.0));
                ui.label(format!("surface: {:?}", geom.face_surface(id)));
                let normal = face_normal(&body.kernel, id);
                ui.label(format!(
                    "normal: ({:.3}, {:.3}, {:.3})",
                    normal.x, normal.y, normal.z
                ));
                ui.label(format!(
                    "outer winding: {:?}",
                    loop_winding(&body.kernel, face.outer_loop)
                ));
                let verts: Vec<usize> =
                    topo.loop_vertices(face.outer_loop).iter().map(|v| v.0).collect();
                ui.label(format!("outer loop verts: {verts:?}"));
                ui.label(format!("inner loops: {}", face.inner_loops.len()));
            }
        }
    }

    /// Pick two operand bodies and an operation, then run the boolean and push
    /// the result as a new body.
    fn boolean_section(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        ui.heading("Boolean");
        if self.scene.len() < 2 {
            ui.label("add at least two bodies to combine");
        }
        body_combo(ui, "bool_a", "A", &mut self.bool_a, &self.scene);
        body_combo(ui, "bool_b", "B", &mut self.bool_b, &self.scene);
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.bool_op, BoolOp::Union, "Union");
            ui.radio_value(&mut self.bool_op, BoolOp::Intersection, "Intersect");
            ui.radio_value(&mut self.bool_op, BoolOp::Subtract, "Subtract");
        });
        if ui.button("Run boolean").clicked() {
            self.run_boolean(frame);
        }
    }

    fn run_boolean(&mut self, frame: &eframe::Frame) {
        let (Some(ai), Some(bi)) = (self.bool_a, self.bool_b) else {
            self.last_report = Some("boolean: pick both operands A and B".to_owned());
            return;
        };
        if ai >= self.scene.len() || bi >= self.scene.len() {
            self.last_report = Some("boolean: operand no longer exists".to_owned());
            return;
        }
        let a = self.scene[ai].evaluated();
        let b = self.scene[bi].evaluated();
        let tol = self.tolerance;
        let op = self.bool_op;
        match boolean(&a, &b, op, &tol) {
            Ok(result) => {
                let name = format!(
                    "{} {} {}",
                    self.scene[ai].name,
                    op_symbol(op),
                    self.scene[bi].name
                );
                self.last_report = Some(format!(
                    "boolean {op:?}: {} result faces, max_gap {:.2e}, max_face_dev {:.2e}; \
                     normalize merged {}/dissolved {}/collapsed {}",
                    result.face_origins.len(),
                    result.max_gap,
                    result.max_face_deviation,
                    result.normalization.faces_merged,
                    result.normalization.vertices_dissolved,
                    result.normalization.edges_collapsed,
                ));
                let body = Body::new(name, result.kernel, &tol);
                self.scene.push(body);
                self.active = Some(self.scene.len() - 1);
                self.selection = None;
                self.rebuild_gpu(frame);
            }
            Err(error) => {
                self.last_report = Some(format!("boolean failed: {error}"));
            }
        }
    }

    /// Editable tolerance policy. Any change re-validates every body and rebuilds
    /// the scene so validators and the tolerance-health colouring stay live.
    fn tolerance_section(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        ui.heading("Tolerance");
        let mut changed = false;
        changed |= tol_drag(ui, "vertex_merge", &mut self.tolerance.vertex_merge);
        changed |= tol_drag(ui, "edge_collapse", &mut self.tolerance.edge_collapse);
        changed |= tol_drag(ui, "surface_distance", &mut self.tolerance.surface_distance);
        changed |= tol_drag(ui, "coplanar_normal", &mut self.tolerance.coplanar_normal);
        if changed {
            let tol = self.tolerance;
            for body in &mut self.scene {
                body.recompute(&tol);
            }
            self.rebuild_gpu(frame);
        }
    }

    /// Display toggles, colour mode, and camera controls.
    fn view_section(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        ui.heading("View");
        ui.checkbox(&mut self.show_faces, "faces");
        ui.checkbox(&mut self.show_edges, "edges");
        ui.checkbox(&mut self.show_normals, "face normals");
        ui.checkbox(&mut self.show_winding, "loop winding (selected face)");
        ui.checkbox(&mut self.show_halfedges, "half-edge arrows");

        ui.label("colour mode");
        let prev_mode = self.render_mode;
        ui.radio_value(&mut self.render_mode, RenderMode::Shaded, "shaded");
        ui.radio_value(
            &mut self.render_mode,
            RenderMode::ToleranceHealth,
            "tolerance health",
        );
        if self.render_mode != prev_mode {
            self.rebuild_gpu(frame);
        }

        ui.add(
            egui::Slider::new(&mut self.yaw, -std::f32::consts::PI..=std::f32::consts::PI)
                .text("yaw"),
        );
        ui.add(egui::Slider::new(&mut self.pitch, -1.3..=1.3).text("pitch"));
        ui.add(egui::Slider::new(&mut self.zoom, ZOOM_MIN..=ZOOM_MAX).text("zoom"));
        ui.horizontal(|ui| {
            ui.label("zoom");
            // Smaller `zoom` is closer to the model, so "in" shrinks it.
            if ui.button("－ out").clicked() {
                self.zoom_by(ZOOM_STEP);
            }
            if ui.button("＋ in").clicked() {
                self.zoom_by(1.0 / ZOOM_STEP);
            }
        });
        if ui.button("reset view").clicked() {
            self.yaw = 0.65;
            self.pitch = 0.45;
            self.zoom = 3.2;
        }
    }

    /// Multiply the camera distance by `factor`, clamped to the zoom range.
    /// `factor < 1` moves the camera closer (zoom in); `> 1` moves it away.
    fn zoom_by(&mut self, factor: f32) {
        self.zoom = (self.zoom * factor).clamp(ZOOM_MIN, ZOOM_MAX);
    }

    /// DOT / OBJ / JSON export of the active body into the bottom text panel.
    fn export_section(&mut self, ui: &mut egui::Ui) {
        ui.heading("Export (active body)");
        let Some(active) = self.active else {
            ui.label("no active body");
            return;
        };
        ui.horizontal(|ui| {
            if ui.button("DOT").clicked() {
                self.export_view =
                    Some(("DOT topology".to_owned(), self.scene[active].kernel.dump_dot_topology()));
            }
            if ui.button("OBJ").clicked() {
                self.export_view =
                    Some(("OBJ mesh".to_owned(), self.scene[active].kernel.export_obj_debug()));
            }
            if ui.button("JSON").clicked() {
                self.export_view =
                    Some(("JSON state".to_owned(), self.scene[active].kernel.export_json_debug()));
            }
        });
    }
}

// ── Overlays, picking, projection ─────────────────────────────────────────────

#[derive(Clone, Copy)]
pub(crate) enum Selection {
    Vertex(VertexId),
    Edge(EdgeId),
    Face(FaceId),
}

impl ViewerApp {
    pub(crate) fn pick(&self, rect: Rect, position: Pos2) -> Option<Selection> {
        let body = self.active_body()?;
        let projected = self.projected_vertices(rect);

        let vertex_hit = projected
            .iter()
            .enumerate()
            .filter(|(_, projected)| projected.visible)
            .map(|(index, projected)| {
                (
                    Selection::Vertex(VertexId(index)),
                    projected.pos.distance(position),
                    projected.depth,
                )
            })
            .filter(|(_, distance, _)| *distance <= 10.0)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((selection, _, _)) = vertex_hit {
            return Some(selection);
        }

        let edge_hit = body
            .mesh
            .segments
            .iter()
            .zip(body.mesh.segment_edges.iter().copied())
            .filter_map(|(segment, edge)| {
                let a = projected[segment[0]];
                let b = projected[segment[1]];
                (a.visible && b.visible).then(|| {
                    (
                        Selection::Edge(edge),
                        distance_to_segment(position, a.pos, b.pos),
                        a.depth.min(b.depth),
                    )
                })
            })
            .filter(|(_, distance, _)| *distance <= 8.0)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((selection, _, _)) = edge_hit {
            return Some(selection);
        }

        body.mesh
            .triangles
            .iter()
            .zip(body.mesh.triangle_faces.iter().copied())
            .filter_map(|(triangle, face)| {
                let a = projected[triangle[0]];
                let b = projected[triangle[1]];
                let c = projected[triangle[2]];
                (a.visible
                    && b.visible
                    && c.visible
                    && point_in_triangle(position, a.pos, b.pos, c.pos))
                .then(|| (Selection::Face(face), a.depth.min(b.depth).min(c.depth)))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(selection, _)| selection)
    }

    pub(crate) fn paint_selection(&self, painter: &egui::Painter, rect: Rect) {
        let Some(selection) = self.selection else {
            return;
        };
        let Some(body) = self.active_body() else {
            return;
        };
        let projected = self.projected_vertices(rect);
        let highlight = Color32::from_rgb(245, 185, 45);

        match selection {
            Selection::Vertex(id) => {
                let Some(vertex) = projected.get(id.0).copied() else {
                    return;
                };
                if vertex.visible {
                    painter.circle_filled(vertex.pos, 6.0, highlight);
                    painter.circle_stroke(vertex.pos, 8.0, Stroke::new(2.0_f32, Color32::BLACK));
                }
            }
            Selection::Edge(id) => {
                let edge = body.kernel.topo.edge(id);
                let a = projected[edge.vertices[0].0];
                let b = projected[edge.vertices[1].0];
                if a.visible && b.visible {
                    painter.line_segment([a.pos, b.pos], Stroke::new(5.0_f32, highlight));
                    painter.line_segment([a.pos, b.pos], Stroke::new(2.0_f32, Color32::BLACK));
                }
            }
            Selection::Face(id) => {
                for (triangle, face) in body.mesh.triangles.iter().zip(&body.mesh.triangle_faces) {
                    if *face != id {
                        continue;
                    }
                    let points = vec![
                        projected[triangle[0]].pos,
                        projected[triangle[1]].pos,
                        projected[triangle[2]].pos,
                    ];
                    if projected[triangle[0]].visible
                        && projected[triangle[1]].visible
                        && projected[triangle[2]].visible
                    {
                        painter.add(Shape::convex_polygon(
                            points,
                            Color32::from_rgba_unmultiplied(245, 185, 45, 60),
                            Stroke::new(2.0_f32, highlight),
                        ));
                    }
                }
            }
        }
    }

    /// Draw painter-based debug overlays (face normals, loop winding, half-edge
    /// arrows) for the active body on top of the wgpu viewport. Painted with
    /// `egui::Painter`, never wgpu — these are diagnostic and must not touch the
    /// render pipelines.
    pub(crate) fn paint_overlays(&self, painter: &egui::Painter, rect: Rect) {
        if !self.show_normals && !self.show_winding && !self.show_halfedges {
            return;
        }
        let Some(body) = self.active_body() else {
            return;
        };
        let aspect = if rect.height() > 0.0 {
            (rect.width() / rect.height()).max(0.1)
        } else {
            1.0
        };
        let mvp = make_mvp(self.yaw, self.pitch, self.zoom, aspect);
        let offset = body.offset;
        let project = |point: DVec3| project_to_screen(point + offset, mvp, rect);

        if self.show_normals {
            self.paint_face_normals(&body.kernel, painter, &project);
        }
        if self.show_winding {
            self.paint_loop_winding(&body.kernel, painter, &project);
        }
        if self.show_halfedges {
            self.paint_halfedge_arrows(&body.kernel, painter, &project);
        }
    }

    fn paint_halfedge_arrows(
        &self,
        kernel: &Kernel,
        painter: &egui::Painter,
        project: &impl Fn(DVec3) -> ProjectedVertex,
    ) {
        for face in kernel.topo.live_faces() {
            let loops = std::iter::once(face.outer_loop).chain(face.inner_loops.iter().copied());
            for loop_id in loops {
                let color = loop_color(loop_id);
                for halfedge_id in kernel.topo.loop_halfedges(loop_id) {
                    draw_halfedge(kernel, painter, project, halfedge_id, color, 1.5);
                }
            }
        }

        if let Some(Selection::Edge(edge_id)) = self.selection {
            let [first, second] = kernel.topo.edge(edge_id).halfedges;
            draw_halfedge(kernel, painter, project, first, Color32::from_rgb(0, 185, 200), 3.0);
            draw_halfedge(kernel, painter, project, second, Color32::from_rgb(240, 140, 30), 3.0);
        }
    }

    fn paint_face_normals(
        &self,
        kernel: &Kernel,
        painter: &egui::Painter,
        project: &impl Fn(DVec3) -> ProjectedVertex,
    ) {
        const NORMAL_LENGTH: f64 = 0.35;
        let color = Color32::from_rgb(225, 70, 160);
        for face in kernel.topo.faces() {
            let Some(centroid) = loop_centroid(kernel, face.outer_loop) else {
                continue;
            };
            let normal = kernel.geom.face_plane(face.id).normal;
            let tip = centroid + normal * NORMAL_LENGTH;
            let base = project(centroid);
            let head = project(tip);
            if base.visible && head.visible {
                draw_arrow(painter, base.pos, head.pos, color, 2.0);
            }
        }
    }

    fn paint_loop_winding(
        &self,
        kernel: &Kernel,
        painter: &egui::Painter,
        project: &impl Fn(DVec3) -> ProjectedVertex,
    ) {
        let Some(Selection::Face(face_id)) = self.selection else {
            return;
        };
        let face = kernel.topo.face(face_id);
        let outer = Color32::from_rgb(40, 110, 220);
        let inner = Color32::from_rgb(220, 60, 55);
        paint_loop_arrows(kernel, painter, project, face.outer_loop, outer);
        for &inner_loop in &face.inner_loops {
            paint_loop_arrows(kernel, painter, project, inner_loop, inner);
        }
    }

    pub(crate) fn projected_vertices(&self, rect: Rect) -> Vec<ProjectedVertex> {
        let Some(body) = self.active_body() else {
            return Vec::new();
        };
        let aspect = if rect.height() > 0.0 {
            (rect.width() / rect.height()).max(0.1)
        } else {
            1.0
        };
        let mvp = make_mvp(self.yaw, self.pitch, self.zoom, aspect);
        let offset = body.offset;
        body.mesh
            .vertices
            .iter()
            .map(|vertex| project_to_screen(*vertex + offset, mvp, rect))
            .collect()
    }
}

// ── Free helpers ──────────────────────────────────────────────────────────────

/// Adjust an index into `scene` after the body at `removed` was deleted:
/// the removed index becomes `None`, larger indices shift down by one.
fn adjust_index(index: Option<usize>, removed: usize) -> Option<usize> {
    match index {
        Some(i) if i == removed => None,
        Some(i) if i > removed => Some(i - 1),
        other => other,
    }
}

fn op_symbol(op: BoolOp) -> &'static str {
    match op {
        BoolOp::Union => "∪",
        BoolOp::Intersection => "∩",
        BoolOp::Subtract => "∖",
    }
}

/// A tolerance-field drag widget formatted in scientific notation. Returns
/// whether the value changed this frame.
fn tol_drag(ui: &mut egui::Ui, label: &str, value: &mut f64) -> bool {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.add(
            egui::DragValue::new(value)
                .speed(1e-7)
                .range(0.0..=1.0)
                .custom_formatter(|n, _| format!("{n:.1e}")),
        )
        .changed()
    })
    .inner
}

/// A combo box selecting one body of the scene into `selected`.
fn body_combo(
    ui: &mut egui::Ui,
    id: &str,
    label: &str,
    selected: &mut Option<usize>,
    scene: &[Body],
) {
    let text = match *selected {
        Some(i) if i < scene.len() => scene[i].name.clone(),
        _ => "—".to_owned(),
    };
    ui.horizontal(|ui| {
        ui.label(label);
        egui::ComboBox::from_id_salt(id)
            .selected_text(text)
            .show_ui(ui, |ui| {
                for (index, body) in scene.iter().enumerate() {
                    ui.selectable_value(selected, Some(index), &body.name);
                }
            });
    });
}

/// A coloured pass/fail row for one validator result.
fn validator_row(ui: &mut egui::Ui, label: &str, result: &Result<(), ValidationError>) {
    ui.horizontal(|ui| {
        ui.label(format!("{label}:"));
        match result {
            Ok(()) => {
                ui.colored_label(Color32::from_rgb(50, 145, 80), "ok");
            }
            Err(error) => {
                ui.colored_label(Color32::from_rgb(190, 70, 55), format!("{error:?}"));
            }
        }
    });
}

/// Draw a directed arrow in screen space: a straight shaft plus a two-segment
/// arrowhead fanning back from the tip at ±30°.
fn draw_arrow(painter: &egui::Painter, from: Pos2, to: Pos2, color: Color32, width: f32) {
    let stroke = Stroke::new(width, color);
    painter.line_segment([from, to], stroke);

    let dir = to - from;
    let len = dir.length();
    if len < 1.0 {
        return; // too short to carry a legible head
    }
    let dir = dir / len;
    let head_len = (len * 0.35).min(9.0);
    let back = -dir;
    const C: f32 = 0.866_025_4; // cos 30°
    const S: f32 = 0.5; // sin 30°
    let left = Vec2::new(back.x * C - back.y * S, back.x * S + back.y * C);
    let right = Vec2::new(back.x * C + back.y * S, -back.x * S + back.y * C);
    painter.line_segment([to, to + left * head_len], stroke);
    painter.line_segment([to, to + right * head_len], stroke);
}

/// One half-edge as a short directed stub centred on its edge midpoint, pointing
/// toward its end vertex and offset sideways toward its loop centroid, so twins
/// read as two short antiparallel arrows straddling the edge.
fn draw_halfedge(
    kernel: &Kernel,
    painter: &egui::Painter,
    project: &impl Fn(DVec3) -> ProjectedVertex,
    halfedge_id: cadvibes::topology::HalfEdgeId,
    color: Color32,
    width: f32,
) {
    const HALF_LEN: f64 = 0.18;
    const OFFSET: f64 = 0.02;
    let halfedge = kernel.topo.halfedge(halfedge_id);
    let Some(centroid) = loop_centroid(kernel, halfedge.loop_id) else {
        return;
    };
    let start = kernel.geom.vertex_position(halfedge.start);
    let end = kernel.geom.vertex_position(halfedge.end);
    let edge = end - start;
    let len = edge.length();
    let dir = edge.normalize_or_zero();
    if dir == DVec3::ZERO {
        return;
    }
    let midpoint = (start + end) * 0.5;
    let to_centroid = centroid - midpoint;
    let side = (to_centroid - dir * to_centroid.dot(dir)).normalize_or_zero();
    let base = midpoint + side * (len * OFFSET);
    let from = base - dir * (len * HALF_LEN);
    let to = base + dir * (len * HALF_LEN);
    let a = project(from);
    let b = project(to);
    if a.visible && b.visible {
        draw_arrow(painter, a.pos, b.pos, color, width);
    }
}

fn paint_loop_arrows(
    kernel: &Kernel,
    painter: &egui::Painter,
    project: &impl Fn(DVec3) -> ProjectedVertex,
    loop_id: LoopId,
    color: Color32,
) {
    const INSET: f64 = 0.12;
    let Some(centroid) = loop_centroid(kernel, loop_id) else {
        return;
    };
    for halfedge_id in kernel.topo.loop_halfedges(loop_id) {
        let halfedge = kernel.topo.halfedge(halfedge_id);
        let start = kernel.geom.vertex_position(halfedge.start);
        let end = kernel.geom.vertex_position(halfedge.end);
        let from = start + (centroid - start) * INSET;
        let to = end + (centroid - end) * INSET;
        let a = project(from);
        let b = project(to);
        if a.visible && b.visible {
            draw_arrow(painter, a.pos, b.pos, color, 2.0);
        }
    }
}

/// Average of the loop's vertex positions (using each half-edge's start vertex).
/// Returns `None` for an empty loop.
fn loop_centroid(kernel: &Kernel, loop_id: LoopId) -> Option<DVec3> {
    let halfedges = kernel.topo.loop_halfedges(loop_id);
    if halfedges.is_empty() {
        return None;
    }
    let sum: DVec3 = halfedges
        .iter()
        .map(|&he| kernel.geom.vertex_position(kernel.topo.halfedge(he).start))
        .sum();
    Some(sum / halfedges.len() as f64)
}

/// A stable, well-spread colour per loop id, using the golden-ratio hue step.
fn loop_color(loop_id: LoopId) -> Color32 {
    let hue = (loop_id.0 as f32 * 0.618_034) % 1.0;
    eframe::egui::ecolor::Hsva::new(hue, 0.65, 0.85, 1.0).into()
}

/// Map a gap/deviation-to-tolerance ratio to a health colour: neutral blue
/// (0–50 %), amber (50–90 %), red (90–100 %), bright red (> 100 %).
fn health_color(ratio: f64) -> [f32; 4] {
    if ratio > 1.0 {
        [1.0, 0.10, 0.10, 0.85]
    } else if ratio >= 0.9 {
        [0.85, 0.15, 0.15, 0.70]
    } else if ratio >= 0.5 {
        [0.95, 0.65, 0.15, 0.55]
    } else {
        [0.20, 0.45, 0.80, 0.45]
    }
}

/// Inspector text colour for a gap/deviation-to-tolerance ratio.
fn ratio_text_color(ratio: f64) -> Color32 {
    if ratio >= 0.9 {
        Color32::from_rgb(200, 45, 40)
    } else if ratio >= 0.5 {
        Color32::from_rgb(190, 130, 20)
    } else {
        Color32::from_rgb(45, 140, 75)
    }
}
