use std::sync::Arc;

use brep_kernel::{
    Vec3,
    examples::cuboid,
    mesh::DisplayMesh,
    topology::Solid,
    validate::{ValidationError, validate_solid},
};
use eframe::{
    egui::{self, Color32, Sense},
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

struct ViewerApp {
    solid: Solid,
    validation: Result<(), ValidationError>,
    yaw: f32,
    pitch: f32,
    zoom: f32,
    show_faces: bool,
    show_edges: bool,
    renderer: Arc<ViewportRenderer>,
}

impl ViewerApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let solid = cuboid(Vec3::new(2.0, 1.4, 1.2));
        let validation = validate_solid(&solid);
        let mesh = DisplayMesh::from_solid(&solid);
        let render_state = cc
            .wgpu_render_state
            .as_ref()
            .expect("viewer is configured to use the WGPU renderer");

        Self {
            solid,
            validation,
            yaw: 0.65,
            pitch: 0.45,
            zoom: 3.2,
            show_faces: true,
            show_edges: true,
            renderer: Arc::new(ViewportRenderer::new(
                &render_state.device,
                render_state.target_format,
                &mesh,
            )),
        }
    }
}

impl eframe::App for ViewerApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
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
                ui.separator();
                ui.checkbox(&mut self.show_faces, "faces");
                ui.checkbox(&mut self.show_edges, "edges");
                ui.add(egui::Slider::new(&mut self.yaw, -3.14..=3.14).text("yaw"));
                ui.add(egui::Slider::new(&mut self.pitch, -1.3..=1.3).text("pitch"));
                ui.add(egui::Slider::new(&mut self.zoom, 1.2..=6.0).text("zoom"));

                if ui.button("reset view").clicked() {
                    self.yaw = 0.65;
                    self.pitch = 0.45;
                    self.zoom = 3.2;
                }
            });

        egui::CentralPanel::default().show_inside(ui, |ui| {
            let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::drag());
            if response.dragged() {
                let delta = response.drag_delta();
                self.yaw += delta.x * 0.008;
                self.pitch = (self.pitch + delta.y * 0.008).clamp(-1.3, 1.3);
                ui.ctx().request_repaint();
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
        });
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
    renderer: Arc<ViewportRenderer>,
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
            &self.renderer.uniform_buffer,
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
        self.renderer.paint(render_pass, self.params);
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

        let face_vertices = face_vertices(mesh);
        let edge_vertices = edge_vertices(mesh);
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

fn face_vertices(mesh: &DisplayMesh) -> Vec<GpuVertex> {
    let mut vertices = Vec::with_capacity(mesh.triangles.len() * 3);
    for triangle in &mesh.triangles {
        let normal = triangle_normal(
            mesh.vertices[triangle[0]],
            mesh.vertices[triangle[1]],
            mesh.vertices[triangle[2]],
        );
        let shade = (0.55 + normal.dot(Vec3::new(0.25, 0.35, 0.9)).max(0.0) * 0.35).min(0.95);
        let color = [0.20 * shade, 0.48 * shade, 0.70 * shade, 0.32];
        for index in triangle {
            vertices.push(GpuVertex {
                position: vec_to_array(mesh.vertices[*index]),
                color,
            });
        }
    }
    vertices
}

fn edge_vertices(mesh: &DisplayMesh) -> Vec<GpuVertex> {
    let mut vertices = Vec::with_capacity(mesh.segments.len() * 2);
    for segment in &mesh.segments {
        for index in segment {
            vertices.push(GpuVertex {
                position: vec_to_array(mesh.vertices[*index]),
                color: [0.07, 0.09, 0.10, 1.0],
            });
        }
    }
    vertices
}

fn triangle_normal(a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    (b - a).cross(c - a).normalized().unwrap_or(Vec3::ZERO)
}

fn vec_to_array(v: Vec3) -> [f32; 3] {
    [v.x, v.y, v.z]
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
