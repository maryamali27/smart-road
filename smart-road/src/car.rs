use crate::types::{Direction, Vehicle};
use crate::physics::PhysicsEngine;
use crate::collision::CollisionDetector;
use crate::statistics::StatisticsManager;
use sdl2::render::{Canvas, Texture};
use sdl2::video::Window;
use rand::Rng;

pub struct CarManager {
    pub vehicles: Vec<Vehicle>,
    next_id: u32,
    last_spawn_time: f64,
    pub physics_engine: PhysicsEngine,
}

impl CarManager {
    pub fn new() -> Self {
        CarManager {
            vehicles: Vec::new(),
            next_id: 1,
            last_spawn_time: 0.0,
            physics_engine: PhysicsEngine::new(),
        }
    }

    pub fn spawn_vehicle(&mut self, direction: Direction, spawn_time: f64, stats: &mut StatisticsManager) -> bool {
        // Prevent spam spawning (at least 0.2 seconds between spawns)
        if spawn_time - self.last_spawn_time < 0.2 {
            return false;
        }

        // Check if there's already a vehicle near the spawn position
        let spawn_pos = Vehicle::get_start_position(direction);
        for vehicle in &self.vehicles {
            let distance = crate::physics::PhysicsEngine::calculate_distance(spawn_pos, vehicle.position);
            if distance < 50.0 { // Don't spawn if another vehicle is within 50 units
                return false;
            }
        }

        let route = match rand::thread_rng().gen_range(0..3) {
            0 => crate::types::Route::Right,
            1 => crate::types::Route::Straight,
            _ => crate::types::Route::Left,
        };

        let mut vehicle = Vehicle::new(self.next_id, direction, route, spawn_time);

        // Set initial velocity to demonstrate 3+ velocity levels
        vehicle.velocity = match rand::thread_rng().gen_range(0..3) {
            0 => vehicle.min_velocity,      // Slow: 0.5
            1 => 1.5,                      // Medium: 1.5
            _ => vehicle.max_velocity,      // Fast: 3.0
        };

        stats.add_route(vehicle.route);
        self.vehicles.push(vehicle);
        self.next_id += 1;
        self.last_spawn_time = spawn_time;
        true
    }

    pub fn update_vehicles(&mut self, current_time: f64, dt: f32, stats: &mut StatisticsManager) {
        // First, detect potential conflicts and adjust velocities
        self.physics_engine.enforce_safety_distance(&mut self.vehicles);
        
        // Update each vehicle's position and state
        for vehicle in &mut self.vehicles {
            // Record when vehicle enters intersection
            if vehicle.is_in_intersection() && vehicle.entered_intersection_time.is_none() {
                vehicle.entered_intersection_time = Some(current_time);
            }
            
            // Update position using physics
            self.physics_engine.update_position(vehicle, dt);
            
            // Update distance traveled
            vehicle.distance_traveled += vehicle.velocity * dt;
            
            // Check if vehicle has reached its target point
            if vehicle.current_route_index < vehicle.route_points.len() {
                let target_point = vehicle.route_points[vehicle.current_route_index];
                let distance_to_target = PhysicsEngine::calculate_distance(
                    vehicle.position,
                    target_point
                );
                
                if distance_to_target < 2.0 {
                    vehicle.current_route_index += 1;
                    
                    // Mark completion when vehicle exits the simulation area
                    if vehicle.current_route_index >= vehicle.route_points.len() {
                        if vehicle.end_time.is_none() {
                            vehicle.end_time = Some(current_time);
                        }
                    }
                }
            }
        }

        // Collect completed vehicles
        for vehicle in &self.vehicles {
            if vehicle.has_completed_journey() {
                stats.completed_vehicles.push(vehicle.clone());
            }
        }

        // Remove vehicles that have completed their journey
        self.vehicles.retain(|v| !v.has_completed_journey());
    }

    pub fn detect_collisions(&self) -> Vec<crate::collision::CollisionInfo> {
        CollisionDetector::detect_all_collisions(&self.vehicles)
    }

    pub fn detect_close_calls(&self) -> Vec<crate::collision::CollisionInfo> {
        CollisionDetector::detect_all_close_calls(&self.vehicles)
    }

    pub fn render_vehicles(&self, canvas: &mut Canvas<Window>, texture: Option<&Texture>) -> Result<(), String> {
        for vehicle in &self.vehicles {
            if let Some(tex) = texture {
                let rect = sdl2::rect::Rect::new(
                    vehicle.position.x,
                    vehicle.position.y,
                    vehicle.size.0,
                    vehicle.size.1,
                );
                
                // Rotate texture based on route direction for proper animation
                let rotation_angle = match (vehicle.direction, vehicle.route) {
                    (Direction::North, crate::types::Route::Right) => 90.0,
                    (Direction::North, crate::types::Route::Left) => -90.0,
                    (Direction::South, crate::types::Route::Right) => -90.0,
                    (Direction::South, crate::types::Route::Left) => 90.0,
                    (Direction::East, crate::types::Route::Right) => -180.0,
                    (Direction::East, crate::types::Route::Left) => 0.0,
                    (Direction::West, crate::types::Route::Right) => 0.0,
                    (Direction::West, crate::types::Route::Left) => -180.0,
                    _ => 0.0, // Straight routes maintain original orientation
                };
                
                canvas.copy_ex(tex, None, rect, rotation_angle, None, false, false)?;
            } else {
                // Fallback to colored rectangle
                let color = match vehicle.route {
                    crate::types::Route::Right => sdl2::pixels::Color::RGB(255, 0, 0),     // Red
                    crate::types::Route::Straight => sdl2::pixels::Color::RGB(0, 255, 0), // Green
                    crate::types::Route::Left => sdl2::pixels::Color::RGB(0, 0, 255),     // Blue
                };
                canvas.set_draw_color(color);
                canvas.fill_rect(sdl2::rect::Rect::new(
                    vehicle.position.x,
                    vehicle.position.y,
                    vehicle.size.0,
                    vehicle.size.1,
                ))?;
            }
        }
        Ok(())
    }

    pub fn get_active_vehicles(&self) -> usize {
        self.vehicles.len()
    }
}