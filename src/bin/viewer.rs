use brep_kernel::{
    Vec3,
    examples::cuboid,
    mesh::DisplayMesh,
    topology::Solid,
    validate::{ValidationError, validate_solid},
};
use eframe::egui::{self, Color32, Pos2, Rect, Sense, Stroke, Vec2};

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1100.0, 760.0]),
        ..Default::default()
    };

    eframe::run_native(
        "B-rep Kernel Viewer",
        options,
        Box::new(|_cc| Ok(Box::new(ViewerApp::default()))),
    )
}

struct ViewerApp {
    solid: Solid,
    mesh: DisplayMesh,
    validation: Result<(), ValidationError>,
    yaw: f32,
    pitch: f32,
    zoom: f32,
    show_faces: bool,
    show_edges: bool,
}

impl Default for ViewerApp {
    fn default() -> Self {
        let solid = cuboid(Vec3::new(2.0, 1.4, 1.2));
        let validation = validate_solid(&solid);
        let mesh = DisplayMesh::from_solid(&solid);
        Self {
            solid,
            mesh,
            validation,
            yaw: 0.65,
            pitch: 0.45,
            zoom: 145.0,
            show_faces: true,
            show_edges: true,
        }
    }
}

impl eframe::App for ViewerApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        egui::SidePanel::left("inspector")
            .resizable(false)
            .default_width(240.0)
            .show(ctx, |ui| {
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
                ui.add(egui::Slider::new(&mut self.zoom, 60.0..=260.0).text("zoom"));

                if ui.button("reset view").clicked() {
                    self.yaw = 0.65;
                    self.pitch = 0.45;
                    self.zoom = 145.0;
                }
            });

        egui::CentralPanel::default().show(ctx, |ui| {
            let (response, painter) = ui.allocate_painter(ui.available_size(), Sense::drag());
            if response.dragged() {
                let delta = response.drag_delta();
                self.yaw += delta.x * 0.008;
                self.pitch = (self.pitch + delta.y * 0.008).clamp(-1.3, 1.3);
                ctx.request_repaint();
            }
            draw_mesh(
                &painter,
                response.rect,
                &self.mesh,
                self.yaw,
                self.pitch,
                self.zoom,
                self.show_faces,
                self.show_edges,
            );
        });
    }
}

fn draw_mesh(
    painter: &egui::Painter,
    rect: Rect,
    mesh: &DisplayMesh,
    yaw: f32,
    pitch: f32,
    zoom: f32,
    show_faces: bool,
    show_edges: bool,
) {
    painter.rect_filled(rect, 0.0, Color32::from_rgb(247, 248, 245));

    let projected: Vec<ProjectedVertex> = mesh
        .vertices
        .iter()
        .map(|vertex| project(*vertex, rect, yaw, pitch, zoom))
        .collect();

    if show_faces {
        let mut triangles = mesh.triangles.clone();
        triangles.sort_by(|a, b| {
            let za = projected[a[0]].z + projected[a[1]].z + projected[a[2]].z;
            let zb = projected[b[0]].z + projected[b[1]].z + projected[b[2]].z;
            za.total_cmp(&zb)
        });

        for triangle in triangles {
            let points = vec![
                projected[triangle[0]].pos,
                projected[triangle[1]].pos,
                projected[triangle[2]].pos,
            ];
            painter.add(egui::Shape::convex_polygon(
                points,
                Color32::from_rgba_unmultiplied(88, 148, 185, 90),
                Stroke::new(1.0, Color32::from_rgb(80, 120, 150)),
            ));
        }
    }

    if show_edges {
        for segment in &mesh.segments {
            painter.line_segment(
                [projected[segment[0]].pos, projected[segment[1]].pos],
                Stroke::new(2.0, Color32::from_rgb(30, 39, 44)),
            );
        }
    }
}

#[derive(Clone, Copy)]
struct ProjectedVertex {
    pos: Pos2,
    z: f32,
}

fn project(point: Vec3, rect: Rect, yaw: f32, pitch: f32, zoom: f32) -> ProjectedVertex {
    let (sy, cy) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();

    let x = point.x * cy + point.z * sy;
    let z = -point.x * sy + point.z * cy;
    let y = point.y * cp - z * sp;
    let z = point.y * sp + z * cp;

    let center = rect.center();
    ProjectedVertex {
        pos: center + Vec2::new(x * zoom, -y * zoom),
        z,
    }
}
