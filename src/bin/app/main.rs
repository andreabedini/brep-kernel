mod app;

use std::{
    collections::HashMap,
    sync::{Arc, Mutex},
};

use eframe::{
    egui::{self, Pos2, Rect},
    egui_wgpu::{self, CallbackResources, CallbackTrait, ScreenDescriptor},
    wgpu::{self, util::DeviceExt},
};
use kernel::Kernel;
use kernel::geometry::Vec3;
use kernel::mesh::DisplayMesh;
use kernel::topology::{EdgeId, FaceId};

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
        Box::new(|cc| Ok(Box::new(app::ViewerApp::new(cc)))),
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
    fn compute(kernel: &Kernel) -> Self {
        let max_edge_gap = kernel
            .geom
            .edge_gaps
            .iter()
            .copied()
            .fold(0.0_f64, f64::max);

        let max_face_deviation = kernel
            .topo
            .faces()
            .iter()
            .flat_map(|face| {
                let plane = kernel.geom.face_plane(face.id);
                kernel
                    .topo
                    .loop_halfedges(face.outer_loop)
                    .into_iter()
                    .map(move |halfedge_id| kernel.topo.halfedge(halfedge_id).start)
                    .map(move |vid| {
                        plane
                            .signed_distance(kernel.geom.vertex_position(vid))
                            .abs()
                    })
            })
            .fold(0.0_f64, f64::max);

        Self {
            max_edge_gap,
            max_face_deviation,
            model_tolerance: 1e-6,
        }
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
        self.renderer
            .lock()
            .unwrap()
            .paint(render_pass, self.params);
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

    fn update_selection(
        &mut self,
        device: &wgpu::Device,
        mesh: &DisplayMesh,
        selection: Option<app::Selection>,
    ) {
        let mut face_colors: HashMap<FaceId, [f32; 4]> = HashMap::new();
        let mut edge_colors: HashMap<EdgeId, [f32; 4]> = HashMap::new();
        const HIGHLIGHT: [f32; 4] = [0.96, 0.72, 0.18, 0.70];
        match selection {
            Some(app::Selection::Face(id)) => {
                face_colors.insert(id, HIGHLIGHT);
            }
            Some(app::Selection::Edge(id)) => {
                edge_colors.insert(id, HIGHLIGHT);
            }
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

fn face_vertices(
    mesh: &DisplayMesh,
    color_overrides: &HashMap<FaceId, [f32; 4]>,
) -> Vec<GpuVertex> {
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
            let shade =
                ((0.55 + normal.dot(Vec3::new(0.25, 0.35, 0.9)).max(0.0) * 0.35).min(0.95)) as f32;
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

fn edge_vertices(
    mesh: &DisplayMesh,
    color_overrides: &HashMap<EdgeId, [f32; 4]>,
) -> Vec<GpuVertex> {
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
    (b - a).cross(c - a).try_normalize().unwrap_or(Vec3::zero())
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
