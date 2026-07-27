use super::GeometryMetrics;
use super::ProjectedVertex;
use super::ViewParams;
use super::ViewportCallback;
use super::ViewportRenderer;
use super::distance_to_segment;
use super::make_mvp;
use super::point_in_triangle;
use super::project_to_screen;

use eframe::egui::{Color32, Pos2, Rect, Sense, Shape, Stroke, Vec2};
use eframe::egui_wgpu;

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

/// How the wgpu faces/edges are coloured. The single mechanism behind every
/// colour overlay: each mode produces a per-entity colour-override map, which
/// `ViewportRenderer::set_vertex_colors` uploads. Selection highlight is layered
/// on top of whichever mode is active.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum RenderMode {
    /// Default shaded faces and neutral edges; no overrides except selection.
    Shaded,
    /// Faces and edges coloured by their gap/deviation ratio against tolerance.
    ToleranceHealth,
}

pub(crate) struct ViewerApp {
    pub(crate) kernel: Kernel,
    pub(crate) mesh: DisplayMesh,
    pub(crate) validation: Result<(), ValidationError>,
    pub(crate) metrics: GeometryMetrics,
    pub(crate) yaw: f32,
    pub(crate) pitch: f32,
    pub(crate) zoom: f32,
    pub(crate) show_faces: bool,
    pub(crate) show_edges: bool,
    pub(crate) show_normals: bool,
    pub(crate) show_winding: bool,
    pub(crate) show_halfedges: bool,
    pub(crate) render_mode: RenderMode,
    pub(crate) selection: Option<Selection>,
    pub(crate) renderer: Arc<Mutex<ViewportRenderer>>,
}

impl ViewerApp {
    pub(crate) fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let kernel = cuboid([2.0, 1.4, 1.2]);
        let validation = validate_kernel(&kernel, &Tolerance::default());
        let metrics = GeometryMetrics::compute(&kernel);
        let mesh = DisplayMesh::from_kernel(&kernel);
        let render_state = cc
            .wgpu_render_state
            .as_ref()
            .expect("viewer is configured to use the WGPU renderer");

        let renderer = Arc::new(Mutex::new(ViewportRenderer::new(
            &render_state.device,
            render_state.target_format,
            &mesh,
        )));

        Self {
            kernel,
            mesh,
            validation,
            metrics,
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
        }
    }
}

impl ViewerApp {
    pub(crate) fn reload(&mut self, frame: &eframe::Frame) {
        self.mesh = DisplayMesh::from_kernel(&self.kernel);
        self.validation = validate_kernel(&self.kernel, &Tolerance::default());
        self.metrics = GeometryMetrics::compute(&self.kernel);
        self.selection = None;
        self.apply_colors(frame);
    }

    /// Build the per-entity colour overrides for the current render mode and
    /// selection, then upload them (and the current mesh) to the renderer. The
    /// single place colours reach the GPU.
    pub(crate) fn apply_colors(&mut self, frame: &eframe::Frame) {
        let Some(wgpu_state) = frame.wgpu_render_state() else {
            return;
        };
        let (face_colors, edge_colors) = self.color_overrides();
        self.renderer.lock().unwrap().set_vertex_colors(
            &wgpu_state.device,
            &self.mesh,
            &face_colors,
            &edge_colors,
        );
    }

    /// Compute the per-entity colour-override maps for the active `RenderMode`,
    /// then layer the selection highlight on top so the selected entity is always
    /// visible regardless of mode.
    fn color_overrides(&self) -> (HashMap<FaceId, [f32; 4]>, HashMap<EdgeId, [f32; 4]>) {
        let mut face_colors: HashMap<FaceId, [f32; 4]> = HashMap::new();
        let mut edge_colors: HashMap<EdgeId, [f32; 4]> = HashMap::new();

        if self.render_mode == RenderMode::ToleranceHealth {
            let tol = self.metrics.model_tolerance;
            let ratio = |value: f64| if tol > 0.0 { value / tol } else { 0.0 };
            for edge in self.kernel.topo.live_edges() {
                let gap = self.kernel.geom.edge_gaps[edge.id.0];
                edge_colors.insert(edge.id, health_color(ratio(gap)));
            }
            for face in self.kernel.topo.live_faces() {
                let plane = self.kernel.geom.face_plane(face.id);
                let deviation = self
                    .kernel
                    .topo
                    .loop_halfedges(face.outer_loop)
                    .into_iter()
                    .map(|he| self.kernel.topo.halfedge(he).start)
                    .map(|vid| plane.signed_distance(self.kernel.geom.vertex_position(vid)).abs())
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
            .resizable(false)
            .default_size(240.0)
            .show_inside(ui, |ui| {
                ui.heading("Kernel");
                ui.separator();
                ui.label(format!("vertices: {}", self.kernel.topo.vertices().len()));
                ui.label(format!("edges: {}", self.kernel.topo.edges().len()));
                ui.label(format!("halfedges: {}", self.kernel.topo.halfedges().len()));
                ui.label(format!("faces: {}", self.kernel.topo.faces().len()));
                ui.label(format!("shells: {}", self.kernel.topo.shells().len()));
                ui.separator();
                match &self.validation {
                    Ok(()) => {
                        ui.colored_label(Color32::from_rgb(50, 145, 80), "valid closed manifold");
                    }
                    Err(error) => {
                        ui.colored_label(Color32::from_rgb(190, 70, 55), format!("{error:?}"));
                    }
                }
                let tol = self.metrics.model_tolerance;
                let gap = self.metrics.max_edge_gap;
                let dev = self.metrics.max_face_deviation;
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

                        ui.label("Euler V-E+F");
                        ui.label(format!("{}", self.kernel.topo.euler_characteristic()));
                        ui.label("—");
                        ui.end_row();
                    });
                ui.separator();
                ui.checkbox(&mut self.show_faces, "faces");
                ui.checkbox(&mut self.show_edges, "edges");
                ui.checkbox(&mut self.show_normals, "face normals");
                ui.checkbox(&mut self.show_winding, "loop winding (selected face)");
                ui.checkbox(&mut self.show_halfedges, "half-edge arrows (twin pair on selected edge)");
                ui.separator();
                ui.label("colour mode");
                let prev_mode = self.render_mode;
                ui.radio_value(&mut self.render_mode, RenderMode::Shaded, "shaded");
                ui.radio_value(
                    &mut self.render_mode,
                    RenderMode::ToleranceHealth,
                    "tolerance health",
                );
                if self.render_mode != prev_mode {
                    self.apply_colors(frame);
                }
                ui.add(
                    egui::Slider::new(&mut self.yaw, -std::f32::consts::PI..=std::f32::consts::PI)
                        .text("yaw"),
                );
                ui.add(egui::Slider::new(&mut self.pitch, -1.3..=1.3).text("pitch"));
                ui.add(egui::Slider::new(&mut self.zoom, 1.2..=6.0).text("zoom"));
                ui.separator();
                ui.label(selection_label(self.selection));

                if ui.button("reset view").clicked() {
                    self.yaw = 0.65;
                    self.pitch = 0.45;
                    self.zoom = 3.2;
                }
                ui.separator();
                ui.label("Primitives");
                if ui.button("Cuboid 2×1.4×1.2").clicked() {
                    self.kernel = cuboid([2.0, 1.4, 1.2]);
                    self.reload(frame);
                }
                if ui.button("Cuboid (cube 1×1×1)").clicked() {
                    self.kernel = cuboid([1.0, 1.0, 1.0]);
                    self.reload(frame);
                }
                if ui.button("Square lamina (2×2)").clicked() {
                    self.kernel = square_lamina(2.0);
                    self.reload(frame);
                }
            });

        egui::CentralPanel::default().show_inside(ui, |ui| {
            let (rect, response) =
                ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
            if response.dragged() {
                let delta = response.drag_delta();
                self.yaw += delta.x * 0.008;
                self.pitch = (self.pitch + delta.y * 0.008).clamp(-1.3, 1.3);
                ui.ctx().request_repaint();
            }
            if response.clicked() {
                self.selection = response
                    .interact_pointer_pos()
                    .and_then(|position| self.pick(rect, position));
                self.apply_colors(frame);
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
    // Fan two segments back from the tip: rotate the reversed direction by ±30°.
    let back = -dir;
    const C: f32 = 0.866_025_4; // cos 30°
    const S: f32 = 0.5; // sin 30°
    let left = Vec2::new(back.x * C - back.y * S, back.x * S + back.y * C);
    let right = Vec2::new(back.x * C + back.y * S, -back.x * S + back.y * C);
    painter.line_segment([to, to + left * head_len], stroke);
    painter.line_segment([to, to + right * head_len], stroke);
}

/// Map a gap/deviation-to-tolerance ratio to a health colour: neutral blue
/// (0–50 %), amber (50–90 %), red (90–100 %), bright red (> 100 %, i.e. the
/// observed value exceeds tolerance and the model is invalid).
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

/// Inspector text colour for a gap/deviation-to-tolerance ratio: green when
/// comfortably within tolerance, amber as it approaches, red at/over the bound.
fn ratio_text_color(ratio: f64) -> Color32 {
    if ratio >= 0.9 {
        Color32::from_rgb(200, 45, 40)
    } else if ratio >= 0.5 {
        Color32::from_rgb(190, 130, 20)
    } else {
        Color32::from_rgb(45, 140, 75)
    }
}

/// A stable, well-spread colour per loop id, using the golden-ratio hue step so
/// adjacent loop ids get visually distinct hues.
fn loop_color(loop_id: cadvibe::topology::LoopId) -> Color32 {
    let hue = (loop_id.0 as f32 * 0.618_034) % 1.0;
    eframe::egui::ecolor::Hsva::new(hue, 0.65, 0.85, 1.0).into()
}

#[derive(Clone, Copy)]
pub(crate) enum Selection {
    Vertex(VertexId),
    Edge(EdgeId),
    Face(FaceId),
}

pub(crate) fn selection_label(selection: Option<Selection>) -> String {
    match selection {
        Some(Selection::Vertex(id)) => format!("selected vertex: {}", id.0),
        Some(Selection::Edge(id)) => format!("selected edge: {}", id.0),
        Some(Selection::Face(id)) => format!("selected face: {}", id.0),
        None => "selected: none".to_owned(),
    }
}

impl ViewerApp {
    pub(crate) fn pick(&self, rect: Rect, position: Pos2) -> Option<Selection> {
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

        let edge_hit = self
            .mesh
            .segments
            .iter()
            .zip(self.mesh.segment_edges.iter().copied())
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

        self.mesh
            .triangles
            .iter()
            .zip(self.mesh.triangle_faces.iter().copied())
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
        let projected = self.projected_vertices(rect);
        let highlight = Color32::from_rgb(245, 185, 45);

        match selection {
            Selection::Vertex(id) => {
                let vertex = projected[id.0];
                if vertex.visible {
                    painter.circle_filled(vertex.pos, 6.0, highlight);
                    painter.circle_stroke(vertex.pos, 8.0, Stroke::new(2.0_f32, Color32::BLACK));
                }
            }
            Selection::Edge(id) => {
                let edge = self.kernel.topo.edge(id);
                let a = projected[edge.vertices[0].0];
                let b = projected[edge.vertices[1].0];
                if a.visible && b.visible {
                    painter.line_segment([a.pos, b.pos], Stroke::new(5.0_f32, highlight));
                    painter.line_segment([a.pos, b.pos], Stroke::new(2.0_f32, Color32::BLACK));
                }
            }
            Selection::Face(id) => {
                for (triangle, face) in self.mesh.triangles.iter().zip(&self.mesh.triangle_faces) {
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

    /// Draw painter-based debug overlays (face normals, loop winding) on top of
    /// the wgpu viewport. Painted with `egui::Painter`, never wgpu — these are
    /// diagnostic and must not touch the render pipelines.
    pub(crate) fn paint_overlays(&self, painter: &egui::Painter, rect: Rect) {
        if !self.show_normals && !self.show_winding && !self.show_halfedges {
            return;
        }
        let aspect = if rect.height() > 0.0 {
            (rect.width() / rect.height()).max(0.1)
        } else {
            1.0
        };
        let mvp = make_mvp(self.yaw, self.pitch, self.zoom, aspect);
        let project = |point: DVec3| project_to_screen(point, mvp, rect);

        if self.show_normals {
            self.paint_face_normals(painter, &project);
        }
        if self.show_winding {
            self.paint_loop_winding(painter, &project);
        }
        if self.show_halfedges {
            self.paint_halfedge_arrows(painter, &project);
        }
    }

    /// Every (live) half-edge drawn as a short directed arrow inset toward its
    /// loop centroid, coloured by loop membership — so the loop structure of the
    /// whole model is visible at once. When an edge is selected, its two
    /// half-edges (the twin pair) are redrawn thicker in contrasting colours,
    /// making the twin relationship and the opposing directions concrete.
    fn paint_halfedge_arrows(
        &self,
        painter: &egui::Painter,
        project: &impl Fn(DVec3) -> ProjectedVertex,
    ) {
        for face in self.kernel.topo.live_faces() {
            let loops = std::iter::once(face.outer_loop).chain(face.inner_loops.iter().copied());
            for loop_id in loops {
                let color = loop_color(loop_id);
                for halfedge_id in self.kernel.topo.loop_halfedges(loop_id) {
                    self.draw_halfedge(painter, project, halfedge_id, color, 1.5);
                }
            }
        }

        // Twin-pair emphasis: the selected edge owns exactly two half-edges
        // pointing in opposite directions. Draw them in contrasting colours.
        if let Some(Selection::Edge(edge_id)) = self.selection {
            let [first, second] = self.kernel.topo.edge(edge_id).halfedges;
            self.draw_halfedge(painter, project, first, Color32::from_rgb(0, 185, 200), 3.0);
            self.draw_halfedge(painter, project, second, Color32::from_rgb(240, 140, 30), 3.0);
        }
    }

    /// Draw one half-edge as a short directed stub centred on its edge midpoint,
    /// pointing toward its end vertex (the next vertex in the loop) and offset
    /// sideways toward its loop centroid. The sideways offset puts the two twins
    /// of an edge on opposite sides, so they read as two short antiparallel
    /// arrows straddling the edge — distinct from the full-length loop-winding
    /// arrows.
    fn draw_halfedge(
        &self,
        painter: &egui::Painter,
        project: &impl Fn(DVec3) -> ProjectedVertex,
        halfedge_id: cadvibe::topology::HalfEdgeId,
        color: Color32,
        width: f32,
    ) {
        // Fractions of edge length: stub half-length and sideways offset.
        const HALF_LEN: f64 = 0.18;
        const OFFSET: f64 = 0.02;
        let halfedge = self.kernel.topo.halfedge(halfedge_id);
        let Some(centroid) = self.loop_centroid(halfedge.loop_id) else {
            return;
        };
        let start = self.kernel.geom.vertex_position(halfedge.start);
        let end = self.kernel.geom.vertex_position(halfedge.end);
        let edge = end - start;
        let len = edge.length();
        let dir = edge.normalize_or_zero();
        if dir == DVec3::ZERO {
            return;
        }
        let midpoint = (start + end) * 0.5;
        // Component of (centroid - midpoint) perpendicular to the edge: the
        // sideways direction into this half-edge's loop.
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

    /// A short arrow from each face centroid along its outward normal. Critical
    /// for diagnosing orientation bugs: a normal pointing inward is immediately
    /// visible.
    fn paint_face_normals(
        &self,
        painter: &egui::Painter,
        project: &impl Fn(DVec3) -> ProjectedVertex,
    ) {
        const NORMAL_LENGTH: f64 = 0.35;
        let color = Color32::from_rgb(225, 70, 160);
        for face in self.kernel.topo.faces() {
            let Some(centroid) = self.loop_centroid(face.outer_loop) else {
                continue;
            };
            let normal = self.kernel.geom.face_plane(face.id).normal;
            let tip = centroid + normal * NORMAL_LENGTH;
            let base = project(centroid);
            let head = project(tip);
            if base.visible && head.visible {
                draw_arrow(painter, base.pos, head.pos, color, 2.0);
            }
        }
    }

    /// For the selected face, draw its outer loop as blue directed arrows and any
    /// inner loops (holes) as red ones. Arrow direction shows the loop winding;
    /// arrows are inset slightly toward the centroid so they sit just inside the
    /// edges rather than overlapping them.
    fn paint_loop_winding(
        &self,
        painter: &egui::Painter,
        project: &impl Fn(DVec3) -> ProjectedVertex,
    ) {
        let Some(Selection::Face(face_id)) = self.selection else {
            return;
        };
        let face = self.kernel.topo.face(face_id);
        let outer = Color32::from_rgb(40, 110, 220);
        let inner = Color32::from_rgb(220, 60, 55);
        self.paint_loop_arrows(painter, project, face.outer_loop, outer);
        for &inner_loop in &face.inner_loops {
            self.paint_loop_arrows(painter, project, inner_loop, inner);
        }
    }

    fn paint_loop_arrows(
        &self,
        painter: &egui::Painter,
        project: &impl Fn(DVec3) -> ProjectedVertex,
        loop_id: cadvibe::topology::LoopId,
        color: Color32,
    ) {
        const INSET: f64 = 0.12;
        let Some(centroid) = self.loop_centroid(loop_id) else {
            return;
        };
        for halfedge_id in self.kernel.topo.loop_halfedges(loop_id) {
            let halfedge = self.kernel.topo.halfedge(halfedge_id);
            let start = self.kernel.geom.vertex_position(halfedge.start);
            let end = self.kernel.geom.vertex_position(halfedge.end);
            let from = start + (centroid - start) * INSET;
            let to = end + (centroid - end) * INSET;
            let a = project(from);
            let b = project(to);
            if a.visible && b.visible {
                draw_arrow(painter, a.pos, b.pos, color, 2.0);
            }
        }
    }

    /// Average of the loop's vertex positions (using each half-edge's start
    /// vertex). Returns `None` for an empty loop.
    fn loop_centroid(&self, loop_id: cadvibe::topology::LoopId) -> Option<DVec3> {
        let halfedges = self.kernel.topo.loop_halfedges(loop_id);
        if halfedges.is_empty() {
            return None;
        }
        let sum: DVec3 = halfedges
            .iter()
            .map(|&he| self.kernel.geom.vertex_position(self.kernel.topo.halfedge(he).start))
            .sum();
        Some(sum / halfedges.len() as f64)
    }

    pub(crate) fn projected_vertices(&self, rect: Rect) -> Vec<ProjectedVertex> {
        let aspect = if rect.height() > 0.0 {
            (rect.width() / rect.height()).max(0.1)
        } else {
            1.0
        };
        let mvp = make_mvp(self.yaw, self.pitch, self.zoom, aspect);
        self.mesh
            .vertices
            .iter()
            .map(|vertex| project_to_screen(*vertex, mvp, rect))
            .collect()
    }
}
