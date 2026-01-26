use ggez::*;
use ggez::graphics::{self, Color, DrawParam, Rect, Text, TextFragment, PxScale};
use ggez::input::keyboard::KeyCode;
use std::time::SystemTime;

mod car;
mod physics;
mod rendering;
mod statistics;
mod collision;
mod types;
mod path;
mod car_controller;

use car::CarManager;
use rendering::Renderer;
use statistics::StatisticsManager;
use types::{Direction, Vehicle};
use car_controller::CarController;

struct Game {
    car_manager: CarManager,
    renderer: Renderer,
    stats_manager: StatisticsManager,
    car_controller: CarController,
    vehicle_texture: graphics::Image,
    road_texture: graphics::Image,
    start_time: f64,
    show_stats_overlay: bool,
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
        println!("  ESC: Show statistics / Exit");

        Ok(Game {
            car_manager,
            renderer,
            stats_manager,
            car_controller,
            vehicle_texture,
            road_texture,
            start_time,
            show_stats_overlay: false,
        })
    }

    fn render_stats_overlay(&self, ctx: &mut Context, canvas: &mut graphics::Canvas) -> GameResult {
        // Draw semi-transparent dark overlay (blur effect simulation)
        let overlay = graphics::Mesh::new_rectangle(
            ctx,
            graphics::DrawMode::fill(),
            Rect::new(0.0, 0.0, 800.0, 800.0),
            Color::from_rgba(0, 0, 0, 200),
        )?;
        canvas.draw(&overlay, DrawParam::default());

        // Calculate statistics values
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

        // Create title
        let title = Text::new(TextFragment {
            text: "FINAL STATISTICS".to_string(),
            color: Some(Color::WHITE),
            scale: Some(PxScale::from(32.0)),
            ..Default::default()
        });
        canvas.draw(&title, DrawParam::default().dest([280.0, 150.0]));

        // Create stats text
        let stats_lines = vec![
            format!("Vehicles Passed: {}", self.stats_manager.stats.total_vehicles_processed),
            format!(""),
            format!("Max Velocity: {:.2}", self.stats_manager.stats.max_velocity),
            format!("Min Velocity: {:.2}", min_velocity),
            format!(""),
            format!("Max Time: {:.2}s", self.stats_manager.stats.max_time),
            format!("Min Time: {:.2}s", min_time),
            format!(""),
            format!("Close Calls: {}", self.stats_manager.stats.close_calls),
            format!("Collisions: {}", self.stats_manager.stats.collision_count),
        ];

        let mut y_offset = 220.0;
        for line in stats_lines {
            let text = Text::new(TextFragment {
                text: line,
                color: Some(Color::WHITE),
                scale: Some(PxScale::from(24.0)),
                ..Default::default()
            });
            canvas.draw(&text, DrawParam::default().dest([280.0, y_offset]));
            y_offset += 35.0;
        }

        // Draw instruction at bottom
        let instruction = Text::new(TextFragment {
            text: "Press ESC again to exit".to_string(),
            color: Some(Color::from_rgb(150, 150, 150)),
            scale: Some(PxScale::from(18.0)),
            ..Default::default()
        });
        canvas.draw(&instruction, DrawParam::default().dest([300.0, 650.0]));

        Ok(())
    }
}

impl ggez::event::EventHandler for Game {
    fn update(&mut self, ctx: &mut Context) -> GameResult {
        // Don't update simulation when stats overlay is shown
        if self.show_stats_overlay {
            return Ok(());
        }

        let current_time = self.get_time();
        let dt = ctx.time.delta().as_secs_f32();

        // PHASE 1: Velocity control - adjust speed based on nearby vehicles FIRST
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
        self.car_manager.prevent_imminent_collisions(dt);

        // PHASE 3: Update vehicles with physics
        self.car_manager.update_vehicles(current_time, dt, &mut self.stats_manager);

        // PHASE 4: Post-movement collision detection
        let collisions = self.car_manager.detect_collisions();
        let close_calls = self.car_manager.detect_close_calls();

        for collision in &collisions {
            self.stats_manager.add_collision(collision);
        }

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

        // Render the simulation
        self.renderer.render_background(ctx, &mut canvas, Some(&self.road_texture))?;
        self.car_manager.render_vehicles(ctx, &mut canvas, Some(&self.vehicle_texture))?;
        self.renderer.render_debug_info(ctx, &mut canvas, &self.car_manager.vehicles)?;
        self.renderer.render_grid(ctx, &mut canvas)?;
        self.renderer.render_hitboxes(ctx, &mut canvas, &self.car_manager.vehicles)?;

        // Render stats overlay if active
        if self.show_stats_overlay {
            self.render_stats_overlay(ctx, &mut canvas)?;
        }

        canvas.finish(ctx)?;
        Ok(())
    }

    fn key_down_event(&mut self, ctx: &mut Context, input: ggez::input::keyboard::KeyInput, _repeat: bool) -> GameResult {
        let current_time = self.get_time();

        match input.keycode {
            Some(KeyCode::Escape) => {
                if self.show_stats_overlay {
                    // Second ESC press - quit the game
                    ctx.request_quit();
                } else {
                    // First ESC press - show stats overlay
                    self.show_stats_overlay = true;
                }
            },
            Some(KeyCode::Up) => {
                if !self.show_stats_overlay {
                    self.car_manager.spawn_vehicle(Direction::South, current_time, &mut self.stats_manager);
                }
            },
            Some(KeyCode::Down) => {
                if !self.show_stats_overlay {
                    self.car_manager.spawn_vehicle(Direction::North, current_time, &mut self.stats_manager);
                }
            },
            Some(KeyCode::Right) => {
                if !self.show_stats_overlay {
                    self.car_manager.spawn_vehicle(Direction::West, current_time, &mut self.stats_manager);
                }
            },
            Some(KeyCode::Left) => {
                if !self.show_stats_overlay {
                    self.car_manager.spawn_vehicle(Direction::East, current_time, &mut self.stats_manager);
                }
            },
            Some(KeyCode::R) => {
                if !self.show_stats_overlay {
                    let directions = [Direction::North, Direction::South, Direction::East, Direction::West];
                    let dir = directions[rand::random::<usize>() % directions.len()];
                    self.car_manager.spawn_vehicle(dir, current_time, &mut self.stats_manager);
                }
            },
            Some(KeyCode::G) => {
                if !self.show_stats_overlay {
                    self.renderer.show_grid = !self.renderer.show_grid;
                }
            },
            Some(KeyCode::H) => {
                if !self.show_stats_overlay {
                    self.renderer.show_hitboxes = !self.renderer.show_hitboxes;
                }
            },
            _ => {}
        }
        Ok(())
    }
}

fn main() -> GameResult {
    let cb = ggez::ContextBuilder::new("smart-road", "author")
        .add_resource_path(std::env::current_dir().unwrap().join("assets"))
        .window_setup(conf::WindowSetup::default().title("Smart Road Intersection"))
        .window_mode(conf::WindowMode::default().dimensions(800.0, 800.0));

    let (mut ctx, event_loop) = cb.build()?;
    let game = Game::new(&mut ctx)?;
    event::run(ctx, event_loop, game);
}
