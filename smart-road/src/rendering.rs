use sdl2::render::Canvas;
use sdl2::video::Window;
use sdl2::pixels::Color;

pub struct Renderer {
    pub show_grid: bool,
    pub show_hitboxes: bool,
    pub show_intersection_overlay: bool,
    pub intersection_bounds: (i32, i32, u32, u32),
}

impl Renderer {
    pub fn new() -> Self {
        Renderer {
            show_grid: false,
            show_hitboxes: false,
            show_intersection_overlay: false,
            intersection_bounds: (300, 200, 200, 200),
        }
    }

    pub fn render_background(&self, canvas: &mut Canvas<Window>, background_texture: Option<&sdl2::render::Texture>) -> Result<(), String> {
        if let Some(tex) = background_texture {
            canvas.copy(tex, None, None)?;
        } else {
            canvas.set_draw_color(Color::RGB(240, 240, 240)); // Light gray background
            canvas.clear();
            
            // Draw road surfaces
            canvas.set_draw_color(Color::RGB(100, 100, 100)); // Dark gray road
            // Horizontal road
            canvas.fill_rect(sdl2::rect::Rect::new(0, 350, 800, 100))?;
            // Vertical road  
            canvas.fill_rect(sdl2::rect::Rect::new(350, 0, 100, 800))?;
            
            // Draw intersection
            canvas.set_draw_color(Color::RGB(80, 80, 80)); // Slightly darker intersection
            canvas.fill_rect(sdl2::rect::Rect::new(350, 350, 100, 100))?;
            
            // Draw lane markings
            canvas.set_draw_color(Color::RGB(255, 255, 255)); // White lane markings
            // Horizontal lane markings
            canvas.fill_rect(sdl2::rect::Rect::new(0, 395, 350, 5))?; // Left side
            canvas.fill_rect(sdl2::rect::Rect::new(450, 395, 350, 5))?; // Right side
            // Vertical lane markings
            canvas.fill_rect(sdl2::rect::Rect::new(395, 0, 5, 350))?; // Top
            canvas.fill_rect(sdl2::rect::Rect::new(395, 450, 5, 350))?; // Bottom
            
            // Draw intersection details
            canvas.set_draw_color(Color::RGB(200, 200, 200)); // Lighter markings in intersection
            canvas.draw_rect(sdl2::rect::Rect::new(350, 350, 100, 100))?; // Intersection border
            
            // Draw direction indicators
            canvas.set_draw_color(Color::RGB(150, 150, 150));
            // North-South arrows
            canvas.draw_line(sdl2::rect::Point::new(395, 50), sdl2::rect::Point::new(395, 350))?;
            canvas.draw_line(sdl2::rect::Point::new(395, 450), sdl2::rect::Point::new(395, 750))?;
            // East-West arrows
            canvas.draw_line(sdl2::rect::Point::new(50, 395), sdl2::rect::Point::new(350, 395))?;
            canvas.draw_line(sdl2::rect::Point::new(450, 395), sdl2::rect::Point::new(750, 395))?;

            // Draw intersection overlay if enabled
            if self.show_intersection_overlay {
                canvas.set_draw_color(Color::RGB(255, 0, 0));
                canvas.draw_rect(sdl2::rect::Rect::new(self.intersection_bounds.0, self.intersection_bounds.1, self.intersection_bounds.2, self.intersection_bounds.3))?;
            }
        }

        Ok(())
    }

    pub fn render_grid(&self, canvas: &mut Canvas<Window>) -> Result<(), String> {
        if !self.show_grid {
            return Ok(());
        }

        canvas.set_draw_color(Color::RGBA(100, 100, 100, 100)); // Semi-transparent grid
        for x in (0..=800).step_by(50) {
            canvas.draw_line(sdl2::rect::Point::new(x, 0), sdl2::rect::Point::new(x, 800))?;
        }
        for y in (0..=800).step_by(50) {
            canvas.draw_line(sdl2::rect::Point::new(0, y), sdl2::rect::Point::new(800, y))?;
        }
        
        Ok(())
    }

    pub fn render_hitboxes(&self, canvas: &mut Canvas<Window>, vehicles: &[super::types::Vehicle]) -> Result<(), String> {
        if !self.show_hitboxes {
            return Ok(());
        }

        canvas.set_draw_color(Color::RGBA(255, 0, 0, 100)); // Semi-transparent red hitboxes
        
        for vehicle in vehicles {
            let hitbox = sdl2::rect::Rect::new(
                vehicle.position.x - (vehicle.safety_distance as i32 / 2),
                vehicle.position.y - (vehicle.safety_distance as i32 / 2),
                vehicle.safety_distance as u32,
                vehicle.safety_distance as u32,
            );
            canvas.draw_rect(hitbox)?;
        }
        
        Ok(())
    }


}