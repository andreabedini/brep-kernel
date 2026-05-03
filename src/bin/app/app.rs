use super::GeometryMetrics;
use super::ProjectedVertex;
use super::ViewParams;
use super::ViewportCallback;
use super::ViewportRenderer;
use super::distance_to_segment;
use super::make_mvp;
use super::point_in_triangle;
use super::project_to_screen;

use eframe::egui::{Color32, Pos2, Rect, Sense, Shape, Stroke};
use eframe::egui_wgpu;

use kernel::Kernel;
use kernel::geometry::shapes::{cuboid, square_lamina};
use kernel::mesh::DisplayMesh;
use kernel::tolerance::Tolerance;
use kernel::topology::{EdgeId, FaceId, VertexId};
use kernel::validate::{ValidationError, validate_kernel};

use std::sync::{Arc, Mutex};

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
        if let Some(wgpu_state) = frame.wgpu_render_state() {
            self.renderer
                .lock()
                .unwrap()
                .update_mesh(&wgpu_state.device, &self.mesh);
        }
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
                ui.label(format!(
                    "Euler V-E+F: {}",
                    self.kernel.topo.euler_characteristic()
                ));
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
                ui.label(format!("max edge gap:  {gap:.2e}  ({gap_ratio:.1}× tol)"));
                ui.label(format!("max face dev:  {dev:.2e}  ({dev_ratio:.1}× tol)"));
                ui.separator();
                ui.checkbox(&mut self.show_faces, "faces");
                ui.checkbox(&mut self.show_edges, "edges");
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
                if let Some(wgpu_state) = frame.wgpu_render_state() {
                    self.renderer.lock().unwrap().update_selection(
                        &wgpu_state.device,
                        &self.mesh,
                        self.selection,
                    );
                }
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
        });
    }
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
