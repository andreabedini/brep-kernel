use std::{
    collections::HashMap,
    sync::{Arc, Mutex},
};

use brep_kernel::{
    Vec3,
    examples::{cuboid, square_lamina},
    mesh::DisplayMesh,
    topology::{EdgeId, FaceId, Solid, VertexId},
    validate::{ValidationError, validate_solid},
};
use eframe::{
    egui::{self, Color32, Pos2, Rect, Sense, Shape, Stroke},
    egui_wgpu::{self, CallbackResources, CallbackTrait, ScreenDescriptor},
    wgpu::{self, util::DeviceExt},
};

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1100.0, 760.0]),
        depth_buffer: 24,
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };

    eframe::run_native(
        "B-rep Kernel Viewer",
        options,
        Box::new(|cc| Ok(Box::new(ViewerApp::new(cc)))),
    )
}

/// Observed worst-case geometric deviations for the current solid.
struct GeometryMetrics {
    /// Largest `edge.gap` value across all edges (0 for watertight models).
    max_edge_gap: f64,
    /// Largest distance from any boundary vertex to its face plane.
    max_face_deviation: f64,
    /// Model-level tolerance used as the comparison baseline.
    model_tolerance: f64,
}

impl GeometryMetrics {
    fn compute(solid: &Solid) -> Self {
        let max_edge_gap = solid
            .edges()
            .iter()
            .map(|e| e.gap)
            .fold(0.0_f64, f64::max);

        let max_face_deviation = solid
            .faces()
            .iter()
            .flat_map(|face| {
                solid
                    .loop_coedges(face.outer_loop)
                    .into_iter()
                    .map(move |coedge_id| {
                        solid
                            .coedge(coedge_id)
                            .start
                    })
                    .map(move |vid| {
                        face.plane
                            .signed_distance(solid.vertex(vid).position)
                            .abs()
                    })
            })
            .fold(0.0_f64, f64::max);

        Self {
            max_edge_gap,
            max_face_deviation,
            model_tolerance: solid.model_tolerance,
        }
    }
}

struct ViewerApp {
    solid: Solid,
    mesh: DisplayMesh,
    validation: Result<(), ValidationError>,
    metrics: GeometryMetrics,
    yaw: f32,
    pitch: f32,
    zoom: f32,
    show_faces: bool,
    show_edges: bool,
    selection: Option<Selection>,
    renderer: Arc<Mutex<ViewportRenderer>>,
}

impl ViewerApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let solid = cuboid(Vec3::new(2.0, 1.4, 1.2));
        let validation = validate_solid(&solid);
        let metrics = GeometryMetrics::compute(&solid);
        let mesh = DisplayMesh::from_solid(&solid);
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
            solid,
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
    /// Rebuild the display mesh and GPU buffers after the solid has changed.
    fn reload(&mut self, frame: &eframe::Frame) {
        self.mesh = DisplayMesh::from_solid(&self.solid);
        self.validation = validate_solid(&self.solid);
        self.metrics = GeometryMetrics::compute(&self.solid);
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
                ui.label(format!("vertices: {}", self.solid.vertices().len()));
                ui.label(format!("edges: {}", self.solid.edges().len()));
                ui.label(format!("coedges: {}", self.solid.coedges().len()));
                ui.label(format!("faces: {}", self.solid.faces().len()));
                ui.label(format!("shells: {}", self.solid.shells().len()));
                ui.label(format!(
                    "Euler V-E+F: {}",
                    self.solid.euler_characteristic()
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
                ui.add(egui::Slider::new(&mut self.yaw, -3.14..=3.14).text("yaw"));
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
                    self.solid = cuboid(Vec3::new(2.0, 1.4, 1.2));
                    self.reload(frame);
                }
                if ui.button("Cuboid (cube 1×1×1)").clicked() {
                    self.solid = cuboid(Vec3::new(1.0, 1.0, 1.0));
                    self.reload(frame);
                }
                if ui.button("Square lamina (2×2)").clicked() {
                    self.solid = square_lamina(2.0);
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
                    self.renderer
                        .lock()
                        .unwrap()
                        .update_selection(&wgpu_state.device, &self.mesh, self.selection);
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
enum Selection {
    Vertex(VertexId),
    Edge(EdgeId),
    Face(FaceId),
}

fn selection_label(selection: Option<Selection>) -> String {
    match selection {
        Some(Selection::Vertex(id)) => format!("selected vertex: {}", id.0),
        Some(Selection::Edge(id)) => format!("selected edge: {}", id.0),
        Some(Selection::Face(id)) => format!("selected face: {}", id.0),
        None => "selected: none".to_owned(),
    }
}

impl ViewerApp {
    fn pick(&self, rect: Rect, position: Pos2) -> Option<Selection> {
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

    fn paint_selection(&self, painter: &egui::Painter, rect: Rect) {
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
                    painter.circle_stroke(vertex.pos, 8.0, Stroke::new(2.0, Color32::BLACK));
                }
            }
            Selection::Edge(id) => {
                let edge = self.solid.edge(id);
                let a = projected[edge.vertices[0].0];
                let b = projected[edge.vertices[1].0];
                if a.visible && b.visible {
                    painter.line_segment([a.pos, b.pos], Stroke::new(5.0, highlight));
                    painter.line_segment([a.pos, b.pos], Stroke::new(2.0, Color32::BLACK));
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
                            Stroke::new(2.0, highlight),
                        ));
                    }
                }
            }
        }
    }

    fn projected_vertices(&self, rect: Rect) -> Vec<ProjectedVertex> {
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

#[derive(Clone, Copy)]
struct ViewParams {
    yaw: f32,
    pitch: f32,
    zoom: f32,
    viewport_size: [f32; 2],
    show_faces: bool,
    show_edges: bool,
}

struct ViewportCallback {
    renderer: Arc<Mutex<ViewportRenderer>>,
    params: ViewParams,
}

impl CallbackTrait for ViewportCallback {
    fn prepare(
        &self,
        _device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &ScreenDescriptor,
        _egui_encoder: &mut wgpu::CommandEncoder,
        _callback_resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let aspect = if self.params.viewport_size[1] > 0.0 {
            (self.params.viewport_size[0] / self.params.viewport_size[1]).max(0.1)
        } else {
            1.0
        };
        let uniform = Uniforms {
            mvp: make_mvp(self.params.yaw, self.params.pitch, self.params.zoom, aspect),
        };
        queue.write_buffer(
            &self.renderer.lock().unwrap().uniform_buffer,
            0,
            bytemuck::bytes_of(&uniform),
        );
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        _callback_resources: &CallbackResources,
    ) {
        self.renderer.lock().unwrap().paint(render_pass, self.params);
    }
}

struct ViewportRenderer {
    face_pipeline: wgpu::RenderPipeline,
    edge_pipeline: wgpu::RenderPipeline,
    bind_group: wgpu::BindGroup,
    uniform_buffer: wgpu::Buffer,
    face_vertex_buffer: wgpu::Buffer,
    face_vertex_count: u32,
    edge_vertex_buffer: wgpu::Buffer,
    edge_vertex_count: u32,
}

impl ViewportRenderer {
    fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat, mesh: &DisplayMesh) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("brep viewport shader"),
            source: wgpu::ShaderSource::Wgsl(VIEWPORT_SHADER.into()),
        });
        let uniform_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("brep viewport uniforms"),
            contents: bytemuck::bytes_of(&Uniforms::identity()),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("brep viewport bind group layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("brep viewport bind group"),
            layout: &bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buffer.as_entire_binding(),
            }],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("brep viewport pipeline layout"),
            bind_group_layouts: &[Some(&bind_group_layout)],
            immediate_size: 0,
        });

        let face_pipeline = create_pipeline(
            device,
            &pipeline_layout,
            &shader,
            target_format,
            wgpu::PrimitiveTopology::TriangleList,
            None,
            false,
        );
        let edge_pipeline = create_pipeline(
            device,
            &pipeline_layout,
            &shader,
            target_format,
            wgpu::PrimitiveTopology::LineList,
            None,
            true,
        );

        let face_vertices = face_vertices(mesh, &HashMap::new());
        let edge_vertices = edge_vertices(mesh, &HashMap::new());
        let face_vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("brep viewport face vertices"),
            contents: bytemuck::cast_slice(&face_vertices),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let edge_vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("brep viewport edge vertices"),
            contents: bytemuck::cast_slice(&edge_vertices),
            usage: wgpu::BufferUsages::VERTEX,
        });

        Self {
            face_pipeline,
            edge_pipeline,
            bind_group,
            uniform_buffer,
            face_vertex_buffer,
            face_vertex_count: face_vertices.len() as u32,
            edge_vertex_buffer,
            edge_vertex_count: edge_vertices.len() as u32,
        }
    }

    fn update_mesh(&mut self, device: &wgpu::Device, mesh: &DisplayMesh) {
        let fv = face_vertices(mesh, &HashMap::new());
        let ev = edge_vertices(mesh, &HashMap::new());
        self.face_vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("brep viewport face vertices"),
            contents: bytemuck::cast_slice(&fv),
            usage: wgpu::BufferUsages::VERTEX,
        });
        self.face_vertex_count = fv.len() as u32;
        self.edge_vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("brep viewport edge vertices"),
            contents: bytemuck::cast_slice(&ev),
            usage: wgpu::BufferUsages::VERTEX,
        });
        self.edge_vertex_count = ev.len() as u32;
    }

    fn update_selection(&mut self, device: &wgpu::Device, mesh: &DisplayMesh, selection: Option<Selection>) {
        let mut face_colors: HashMap<FaceId, [f32; 4]> = HashMap::new();
        let mut edge_colors: HashMap<EdgeId, [f32; 4]> = HashMap::new();
        const HIGHLIGHT: [f32; 4] = [0.96, 0.72, 0.18, 0.70];
        match selection {
            Some(Selection::Face(id)) => { face_colors.insert(id, HIGHLIGHT); }
            Some(Selection::Edge(id)) => { edge_colors.insert(id, HIGHLIGHT); }
            _ => {}
        }
        let fv = face_vertices(mesh, &face_colors);
        let ev = edge_vertices(mesh, &edge_colors);
        self.face_vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("brep viewport face vertices"),
            contents: bytemuck::cast_slice(&fv),
            usage: wgpu::BufferUsages::VERTEX,
        });
        self.face_vertex_count = fv.len() as u32;
        self.edge_vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("brep viewport edge vertices"),
            contents: bytemuck::cast_slice(&ev),
            usage: wgpu::BufferUsages::VERTEX,
        });
        self.edge_vertex_count = ev.len() as u32;
    }

    fn paint(&self, render_pass: &mut wgpu::RenderPass<'static>, params: ViewParams) {
        render_pass.set_bind_group(0, &self.bind_group, &[]);

        if params.show_faces && self.face_vertex_count > 0 {
            render_pass.set_pipeline(&self.face_pipeline);
            render_pass.set_vertex_buffer(0, self.face_vertex_buffer.slice(..));
            render_pass.draw(0..self.face_vertex_count, 0..1);
        }

        if params.show_edges && self.edge_vertex_count > 0 {
            render_pass.set_pipeline(&self.edge_pipeline);
            render_pass.set_vertex_buffer(0, self.edge_vertex_buffer.slice(..));
            render_pass.draw(0..self.edge_vertex_count, 0..1);
        }
    }
}

fn create_pipeline(
    device: &wgpu::Device,
    layout: &wgpu::PipelineLayout,
    shader: &wgpu::ShaderModule,
    target_format: wgpu::TextureFormat,
    topology: wgpu::PrimitiveTopology,
    cull_mode: Option<wgpu::Face>,
    depth_write_enabled: bool,
) -> wgpu::RenderPipeline {
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("brep viewport pipeline"),
        layout: Some(layout),
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some("vs_main"),
            buffers: &[GpuVertex::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some("fs_main"),
            targets: &[Some(wgpu::ColorTargetState {
                format: target_format,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology,
            strip_index_format: None,
            front_face: wgpu::FrontFace::Ccw,
            cull_mode,
            polygon_mode: wgpu::PolygonMode::Fill,
            unclipped_depth: false,
            conservative: false,
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: egui_wgpu::depth_format_from_bits(24, 0)
                .expect("24-bit depth buffer should produce a WGPU depth format"),
            depth_write_enabled: Some(depth_write_enabled),
            depth_compare: Some(wgpu::CompareFunction::LessEqual),
            stencil: Default::default(),
            bias: Default::default(),
        }),
        multisample: wgpu::MultisampleState::default(),
        multiview_mask: None,
        cache: None,
    })
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct GpuVertex {
    position: [f32; 3],
    color: [f32; 4],
}

impl GpuVertex {
    fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<GpuVertex>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 0,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: std::mem::size_of::<[f32; 3]>() as wgpu::BufferAddress,
                    shader_location: 1,
                    format: wgpu::VertexFormat::Float32x4,
                },
            ],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Uniforms {
    mvp: [[f32; 4]; 4],
}

impl Uniforms {
    fn identity() -> Self {
        Self {
            mvp: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }
}

fn face_vertices(mesh: &DisplayMesh, color_overrides: &HashMap<FaceId, [f32; 4]>) -> Vec<GpuVertex> {
    let mut vertices = Vec::with_capacity(mesh.triangles.len() * 3);
    for (triangle, &face_id) in mesh.triangles.iter().zip(mesh.triangle_faces.iter()) {
        let color = if let Some(&override_color) = color_overrides.get(&face_id) {
            override_color
        } else {
            let normal = triangle_normal(
                mesh.vertices[triangle[0]],
                mesh.vertices[triangle[1]],
                mesh.vertices[triangle[2]],
            );
            let shade = ((0.55 + normal.dot(Vec3::new(0.25, 0.35, 0.9)).max(0.0) * 0.35).min(0.95)) as f32;
            [0.20 * shade, 0.48 * shade, 0.70 * shade, 0.32_f32]
        };
        for index in triangle {
            vertices.push(GpuVertex {
                position: vec_to_array(mesh.vertices[*index]),
                color,
            });
        }
    }
    vertices
}

fn edge_vertices(mesh: &DisplayMesh, color_overrides: &HashMap<EdgeId, [f32; 4]>) -> Vec<GpuVertex> {
    let mut vertices = Vec::with_capacity(mesh.segments.len() * 2);
    for (segment, &edge_id) in mesh.segments.iter().zip(mesh.segment_edges.iter()) {
        let color = color_overrides
            .get(&edge_id)
            .copied()
            .unwrap_or([0.07, 0.09, 0.10, 1.0]);
        for index in segment {
            vertices.push(GpuVertex {
                position: vec_to_array(mesh.vertices[*index]),
                color,
            });
        }
    }
    vertices
}

fn triangle_normal(a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    (b - a).cross(c - a).normalized().unwrap_or(Vec3::ZERO)
}

fn vec_to_array(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

#[derive(Clone, Copy)]
struct ProjectedVertex {
    pos: Pos2,
    depth: f32,
    visible: bool,
}

fn project_to_screen(point: Vec3, mvp: [[f32; 4]; 4], rect: Rect) -> ProjectedVertex {
    let clip = mat4_transform(mvp, [point.x as f32, point.y as f32, point.z as f32, 1.0]);
    if clip[3].abs() <= f32::EPSILON {
        return ProjectedVertex {
            pos: rect.center(),
            depth: f32::INFINITY,
            visible: false,
        };
    }

    let ndc = [clip[0] / clip[3], clip[1] / clip[3], clip[2] / clip[3]];
    let visible = (-1.0..=1.0).contains(&ndc[0])
        && (-1.0..=1.0).contains(&ndc[1])
        && (0.0..=1.0).contains(&ndc[2]);

    ProjectedVertex {
        pos: Pos2::new(
            rect.left() + (ndc[0] + 1.0) * 0.5 * rect.width(),
            rect.top() + (1.0 - ndc[1]) * 0.5 * rect.height(),
        ),
        depth: ndc[2],
        visible,
    }
}

fn distance_to_segment(point: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    let ap = point - a;
    let len_sq = ab.dot(ab);
    if len_sq <= f32::EPSILON {
        return point.distance(a);
    }
    let t = (ap.dot(ab) / len_sq).clamp(0.0, 1.0);
    point.distance(a + ab * t)
}

fn point_in_triangle(point: Pos2, a: Pos2, b: Pos2, c: Pos2) -> bool {
    let v0 = c - a;
    let v1 = b - a;
    let v2 = point - a;

    let dot00 = v0.dot(v0);
    let dot01 = v0.dot(v1);
    let dot02 = v0.dot(v2);
    let dot11 = v1.dot(v1);
    let dot12 = v1.dot(v2);
    let denom = dot00 * dot11 - dot01 * dot01;
    if denom.abs() <= f32::EPSILON {
        return false;
    }

    let inv = 1.0 / denom;
    let u = (dot11 * dot02 - dot01 * dot12) * inv;
    let v = (dot00 * dot12 - dot01 * dot02) * inv;
    u >= 0.0 && v >= 0.0 && u + v <= 1.0
}

fn make_mvp(yaw: f32, pitch: f32, zoom: f32, aspect: f32) -> [[f32; 4]; 4] {
    let model = mat4_mul(rotation_x(pitch), rotation_y(yaw));
    let view = translation(0.0, 0.0, -zoom);
    let projection = perspective(45.0_f32.to_radians(), aspect, 0.1, 100.0);
    mat4_mul(projection, mat4_mul(view, model))
}

fn rotation_x(angle: f32) -> [[f32; 4]; 4] {
    let (s, c) = angle.sin_cos();
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, c, s, 0.0],
        [0.0, -s, c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn rotation_y(angle: f32) -> [[f32; 4]; 4] {
    let (s, c) = angle.sin_cos();
    [
        [c, 0.0, -s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [s, 0.0, c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn translation(x: f32, y: f32, z: f32) -> [[f32; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [x, y, z, 1.0],
    ]
}

fn perspective(fovy: f32, aspect: f32, near: f32, far: f32) -> [[f32; 4]; 4] {
    let f = 1.0 / (fovy * 0.5).tan();
    [
        [f / aspect, 0.0, 0.0, 0.0],
        [0.0, f, 0.0, 0.0],
        [0.0, 0.0, far / (near - far), -1.0],
        [0.0, 0.0, (near * far) / (near - far), 0.0],
    ]
}

fn mat4_mul(a: [[f32; 4]; 4], b: [[f32; 4]; 4]) -> [[f32; 4]; 4] {
    let mut out = [[0.0; 4]; 4];
    for col in 0..4 {
        for row in 0..4 {
            out[col][row] = a[0][row] * b[col][0]
                + a[1][row] * b[col][1]
                + a[2][row] * b[col][2]
                + a[3][row] * b[col][3];
        }
    }
    out
}

fn mat4_transform(matrix: [[f32; 4]; 4], vector: [f32; 4]) -> [f32; 4] {
    [
        matrix[0][0] * vector[0]
            + matrix[1][0] * vector[1]
            + matrix[2][0] * vector[2]
            + matrix[3][0] * vector[3],
        matrix[0][1] * vector[0]
            + matrix[1][1] * vector[1]
            + matrix[2][1] * vector[2]
            + matrix[3][1] * vector[3],
        matrix[0][2] * vector[0]
            + matrix[1][2] * vector[1]
            + matrix[2][2] * vector[2]
            + matrix[3][2] * vector[3],
        matrix[0][3] * vector[0]
            + matrix[1][3] * vector[1]
            + matrix[2][3] * vector[2]
            + matrix[3][3] * vector[3],
    ]
}

const VIEWPORT_SHADER: &str = r#"
struct Uniforms {
    mvp: mat4x4<f32>,
};

@group(0) @binding(0)
var<uniform> uniforms: Uniforms;

struct VertexInput {
    @location(0) position: vec3<f32>,
    @location(1) color: vec4<f32>,
};

struct VertexOutput {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) color: vec4<f32>,
};

@vertex
fn vs_main(input: VertexInput) -> VertexOutput {
    var output: VertexOutput;
    output.clip_position = uniforms.mvp * vec4<f32>(input.position, 1.0);
    output.color = input.color;
    return output;
}

@fragment
fn fs_main(input: VertexOutput) -> @location(0) vec4<f32> {
    return input.color;
}
"#;
