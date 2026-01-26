use ggez::*;
use ggez::input::keyboard::KeyCode;
use std::time::SystemTime;

mod car;
mod physics;
mod rendering;
mod statistics;
mod collision;
mod types;
mod path;
mod intersection;
mod car_controller;

use car::CarManager;
use rendering::Renderer;
use statistics::StatisticsManager;
use types::{Direction, Vehicle};
use intersection::IntersectionManager;
use car_controller::CarController;

struct Game {
    car_manager: CarManager,
    renderer: Renderer,
    stats_manager: StatisticsManager,
    intersection_manager: IntersectionManager,
    car_controller: CarController,
    vehicle_texture: graphics::Image,
    road_texture: graphics::Image,
    start_time: f64,
}

impl Game {
    fn get_time(&self) -> f64 {
        SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .expect("Time went backwards")
            .as_secs_f64() - self.start_time
    }

    fn new(ctx: &mut Context) -> GameResult<Self> {
        // Load textures
        let vehicle_texture = graphics::Image::from_path(ctx, "/vehicle/redCar.png")?;
        let road_texture = graphics::Image::from_path(ctx, "/roud.png")?;

        // Initialize managers
        let car_manager = CarManager::new();
        let renderer = Renderer::new();
        let stats_manager = StatisticsManager::new();
        let intersection_manager = IntersectionManager::new();
        let car_controller = CarController::new();
        
        let start_time = SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .expect("Time went backwards")
            .as_secs_f64();

        println!("Smart Intersection Simulation Started!");
        println!("Controls:");
        println!("  Arrow Up: Spawn vehicle from South (going North)");
        println!("  Arrow Down: Spawn vehicle from North (going South)");
        println!("  Arrow Right: Spawn vehicle from West (going East)");
        println!("  Arrow Left: Spawn vehicle from East (going West)");
        println!("  R: Spawn random vehicle");
        println!("  G: Toggle grid display");
        println!("  H: Toggle hitbox display");
        println!("  ESC: Exit and show statistics");

        Ok(Game {
            car_manager,
            renderer,
            stats_manager,
            intersection_manager,
            car_controller,
            vehicle_texture,
            road_texture,
            start_time,
        })
    }
}

impl ggez::event::EventHandler for Game {
    fn update(&mut self, ctx: &mut Context) -> GameResult {
        let current_time = self.get_time();
        let dt = ctx.time.delta().as_secs_f32();

        // PHASE 1: Velocity control - adjust speed based on nearby vehicles FIRST
        // This sets safety-critical speeds before any movement occurs
        for i in 0..self.car_manager.vehicles.len() {
            let (before, rest) = self.car_manager.vehicles.split_at_mut(i);
            let (current, after) = rest.split_at_mut(1);
            if let Some(vehicle) = current.first_mut() {
                let nearby: Vec<&Vehicle> = before.iter()
                    .chain(after.iter())
                    .collect();
                self.car_controller.update_velocity(vehicle, &nearby);
            }
        }

        // PHASE 2: Pre-movement collision prediction
        // Check if any vehicle would collide after moving - if so, stop it before moving
        self.car_manager.prevent_imminent_collisions(dt);

        // PHASE 3: Update vehicles with physics (movement happens here)
        self.car_manager.update_vehicles(current_time, dt, &mut self.stats_manager);

        // PHASE 4: Post-movement collision detection (for logging/statistics only)
        let collisions = self.car_manager.detect_collisions();
        let close_calls = self.car_manager.detect_close_calls();

        // Process collisions
        for collision in &collisions {
            self.stats_manager.add_collision(collision);
            println!("CRITICAL ERROR: COLLISION DETECTED between vehicles {:?} at time {:.2}",
                      collision.vehicle_ids, collision.time);
        }

        // Process close calls
        for close_call in &close_calls {
            self.stats_manager.add_close_call(close_call);
        }

        // Update statistics
        self.stats_manager.update_stats(
            &self.car_manager.vehicles,
            current_time,
            self.car_manager.get_active_vehicles()
        );
        self.stats_manager.update_completed_stats(current_time);

        Ok(())
    }

    fn draw(&mut self, ctx: &mut Context) -> GameResult {
        let mut canvas = graphics::Canvas::from_frame(ctx, graphics::Color::WHITE);

        // Render everything
        self.renderer.render_background(ctx, &mut canvas, Some(&self.road_texture))?;
        self.car_manager.render_vehicles(ctx, &mut canvas, Some(&self.vehicle_texture))?;
        self.renderer.render_debug_info(ctx, &mut canvas, &self.car_manager.vehicles)?;
        self.renderer.render_grid(ctx, &mut canvas)?;
        self.renderer.render_hitboxes(ctx, &mut canvas, &self.car_manager.vehicles)?;

        canvas.finish(ctx)?;
        Ok(())
    }

    fn key_down_event(&mut self, ctx: &mut Context, input: ggez::input::keyboard::KeyInput, _repeat: bool) -> GameResult {
        let current_time = self.get_time();

        match input.keycode {
            Some(KeyCode::Escape) => {
                // Display final statistics
                println!("\n{}", self.stats_manager.generate_final_report());

                // Handle edge cases for display
                let min_velocity = if self.stats_manager.stats.min_velocity == f32::MAX {
                    0.0
                } else {
                    self.stats_manager.stats.min_velocity
                };

                let min_time = if self.stats_manager.stats.total_vehicles_processed == 0 {
                    0.0
                } else {
                    self.stats_manager.stats.min_time
                };

                // Show final statistics window (simulated with console output)
                println!("\n=== FINAL STATISTICS WINDOW ===");
                println!("Total vehicles passed: {}", self.stats_manager.stats.total_vehicles_processed);
                println!("Max velocity: {:.2}", self.stats_manager.stats.max_velocity);
                println!("Min velocity: {:.2}", min_velocity);
                println!("Max time to pass (slowest): {:.2}s", self.stats_manager.stats.max_time);
                println!("Min time to pass (fastest): {:.2}s", min_time);
                println!("Close calls: {}", self.stats_manager.stats.close_calls);
                println!("Collisions: {}", self.stats_manager.stats.collision_count);
                println!("===============================");

                ctx.request_quit();
            },
            Some(KeyCode::Up) => {
                self.car_manager.spawn_vehicle(Direction::South, current_time, &mut self.stats_manager, &mut self.intersection_manager);
            },
            Some(KeyCode::Down) => {
                self.car_manager.spawn_vehicle(Direction::North, current_time, &mut self.stats_manager, &mut self.intersection_manager);
            },
            Some(KeyCode::Right) => {
                self.car_manager.spawn_vehicle(Direction::West, current_time, &mut self.stats_manager, &mut self.intersection_manager);
            },
            Some(KeyCode::Left) => {
                self.car_manager.spawn_vehicle(Direction::East, current_time, &mut self.stats_manager, &mut self.intersection_manager);
            },
            Some(KeyCode::R) => {
                // Spawn a random vehicle from a random direction
                let directions = [Direction::North, Direction::South, Direction::East, Direction::West];
                let dir = directions[rand::random::<usize>() % directions.len()];
                self.car_manager.spawn_vehicle(dir, current_time, &mut self.stats_manager, &mut self.intersection_manager);
            },
            Some(KeyCode::G) => {
                self.renderer.show_grid = !self.renderer.show_grid;
            },
            Some(KeyCode::H) => {
                self.renderer.show_hitboxes = !self.renderer.show_hitboxes;
            },
            _ => {}
        }
        Ok(())
    }
}

fn main() -> GameResult {
    let cb = ggez::ContextBuilder::new("smart-road", "author")
        .add_resource_path(std::env::current_dir().unwrap().join("assets"))
        .window_setup(conf::WindowSetup::default().title("Smart Road Intersection - Final Implementation"))
        .window_mode(conf::WindowMode::default().dimensions(800.0, 800.0));

    let (mut ctx, event_loop) = cb.build()?;
    let game = Game::new(&mut ctx)?;
    event::run(ctx, event_loop, game);
}
