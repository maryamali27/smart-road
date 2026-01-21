use ggez::graphics::{self, DrawParam, Color, MeshBuilder, Rect};
use ggez::Context;

pub struct Renderer {
    pub show_grid: bool,
    pub show_hitboxes: bool,
    pub show_intersection_overlay: bool,
    pub intersection_bounds: (f32, f32, f32, f32),
}

impl Renderer {
    pub fn new() -> Self {
        Renderer {
            show_grid: false,
            show_hitboxes: false,
            show_intersection_overlay: false,
            intersection_bounds: (350.0, 350.0, 100.0, 100.0),
        }
    }

    pub fn render_background(&self, ctx: &mut Context, canvas: &mut graphics::Canvas, background_texture: Option<&graphics::Image>) -> Result<(), ggez::GameError> {
        if let Some(tex) = background_texture {
            // Scale the texture to fit the 800x800 window
            let scale_x = 800.0 / tex.width() as f32;
            let scale_y = 800.0 / tex.height() as f32;
            canvas.draw(tex, DrawParam::default().scale([scale_x, scale_y]));
        } else {
            // Draw road surfaces
            let mut builder = MeshBuilder::new();
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(0.0, 350.0, 800.0, 100.0), Color::from_rgb(100, 100, 100))?;
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(350.0, 0.0, 100.0, 800.0), Color::from_rgb(100, 100, 100))?;
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(350.0, 350.0, 100.0, 100.0), Color::from_rgb(80, 80, 80))?;
            let road_mesh_data = builder.build();
            let road_mesh = graphics::Mesh::from_data(ctx, road_mesh_data);
            canvas.draw(&road_mesh, DrawParam::default());

            // Draw lane markings
            let mut builder = MeshBuilder::new();
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(0.0, 395.0, 350.0, 5.0), Color::WHITE)?;
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(450.0, 395.0, 350.0, 5.0), Color::WHITE)?;
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(395.0, 0.0, 5.0, 350.0), Color::WHITE)?;
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(395.0, 450.0, 5.0, 350.0), Color::WHITE)?;
            builder.rectangle(graphics::DrawMode::stroke(1.0), Rect::new(350.0, 350.0, 100.0, 100.0), Color::from_rgb(200, 200, 200))?;
            let marking_mesh_data = builder.build();
            let marking_mesh = graphics::Mesh::from_data(ctx, marking_mesh_data);
            canvas.draw(&marking_mesh, DrawParam::default());

            // Draw direction indicators (simplified)
            let mut builder = MeshBuilder::new();
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(395.0 - 2.5, 50.0, 5.0, 300.0), Color::from_rgb(150, 150, 150))?;
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(395.0 - 2.5, 450.0, 5.0, 300.0), Color::from_rgb(150, 150, 150))?;
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(50.0, 395.0 - 2.5, 300.0, 5.0), Color::from_rgb(150, 150, 150))?;
            builder.rectangle(graphics::DrawMode::fill(), Rect::new(450.0, 395.0 - 2.5, 300.0, 5.0), Color::from_rgb(150, 150, 150))?;
            let indicator_mesh_data = builder.build();
            let indicator_mesh = graphics::Mesh::from_data(ctx, indicator_mesh_data);
            canvas.draw(&indicator_mesh, DrawParam::default());

            // Draw intersection overlay if enabled
            if self.show_intersection_overlay {
                let mut builder = MeshBuilder::new();
                builder.rectangle(graphics::DrawMode::stroke(2.0), Rect::new(self.intersection_bounds.0, self.intersection_bounds.1, self.intersection_bounds.2, self.intersection_bounds.3), Color::RED)?;
                let overlay_mesh_data = builder.build();
                let overlay_mesh = graphics::Mesh::from_data(ctx, overlay_mesh_data);
                canvas.draw(&overlay_mesh, DrawParam::default());
            }
        }

        Ok(())
    }

    pub fn render_grid(&self, ctx: &mut Context, canvas: &mut graphics::Canvas) -> Result<(), ggez::GameError> {
        if !self.show_grid {
            return Ok(());
        }

        let mut mesh_builder = MeshBuilder::new();
        // Grid with no offset - standard 50px spacing
        for x in (0..=800).step_by(50) {
            mesh_builder.line(&[[x as f32, 0.0], [x as f32, 800.0]], 1.0, Color::from_rgba(100, 100, 100, 100))?;
        }
        for y in (0..=800).step_by(50) {
            mesh_builder.line(&[[0.0, y as f32], [800.0, y as f32]], 1.0, Color::from_rgba(100, 100, 100, 100))?;
        }
        let grid_mesh_data = mesh_builder.build();
        let grid_mesh = graphics::Mesh::from_data(ctx, grid_mesh_data);
        canvas.draw(&grid_mesh, DrawParam::default());

        Ok(())
    }

    pub fn render_hitboxes(&self, ctx: &mut Context, canvas: &mut graphics::Canvas, vehicles: &[super::types::Vehicle]) -> Result<(), ggez::GameError> {
        if !self.show_hitboxes {
            return Ok(());
        }

        let mut mesh_builder = MeshBuilder::new();
        for vehicle in vehicles {
            let hitbox = Rect::new(
                vehicle.position.x - (vehicle.safety_distance as f32 / 2.0),
                vehicle.position.y - (vehicle.safety_distance as f32 / 2.0),
                vehicle.safety_distance as f32,
                vehicle.safety_distance as f32,
            );
            mesh_builder.rectangle(graphics::DrawMode::stroke(2.0), hitbox, Color::from_rgba(255, 0, 0, 100))?;
        }
        let hitbox_mesh_data = mesh_builder.build();
        let hitbox_mesh = graphics::Mesh::from_data(ctx, hitbox_mesh_data);
        canvas.draw(&hitbox_mesh, DrawParam::default());

        Ok(())
    }

    #[allow(dead_code)]
    pub fn render_paths(&self, ctx: &mut Context, canvas: &mut graphics::Canvas, vehicles: &[super::types::Vehicle]) -> Result<(), ggez::GameError> {
        let mut mesh_builder = MeshBuilder::new();
        for vehicle in vehicles {
            let waypoints = &vehicle.path.waypoints;
            if waypoints.len() > 1 {
                for i in 0..waypoints.len() - 1 {
                    let start = [waypoints[i].x, waypoints[i].y];
                    let end = [waypoints[i + 1].x, waypoints[i + 1].y];
                    mesh_builder.line(&[start, end], 2.0, Color::from_rgba(0, 255, 0, 150))?;
                }
            }
        }
        let path_mesh_data = mesh_builder.build();
        let path_mesh = graphics::Mesh::from_data(ctx, path_mesh_data);
        canvas.draw(&path_mesh, DrawParam::default());

        Ok(())
    }

    pub fn render_debug_info(&self, _ctx: &mut Context, canvas: &mut graphics::Canvas, vehicles: &[super::types::Vehicle]) -> Result<(), ggez::GameError> {
        for vehicle in vehicles {
            let speed_text = format!("{:.1}", vehicle.speed_controller.get_speed());
            let text = graphics::Text::new(&speed_text);
            let text_pos = ggez::glam::Vec2::new(vehicle.position.x + 10.0, vehicle.position.y - 10.0);
            canvas.draw(&text, DrawParam::default().dest(text_pos).color(Color::BLACK));
        }
        Ok(())
    }
}
