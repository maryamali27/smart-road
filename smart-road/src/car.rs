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
    max_cars: usize,
    max_per_direction: usize,
}

impl CarManager {
    pub fn new() -> Self {
        CarManager {
            vehicles: Vec::new(),
            next_id: 1,
            last_spawn_time: 0.0,
            physics_engine: PhysicsEngine::new(),
            max_cars: 16,
            max_per_direction: 4,
        }
    }

    pub fn spawn_vehicle(&mut self, direction: Direction, spawn_time: f64, stats: &mut StatisticsManager) -> bool {
        // Rate limiting: New cars can only be added every 333ms
        if spawn_time - self.last_spawn_time < 0.333 {
            return false;
        }

        // Global limit: Total active cars cannot exceed 16
        if self.vehicles.len() >= self.max_cars {
            return false;
        }

        // Direction limit: Maximum of 4 cars per direction
        let cars_in_direction = self.vehicles.iter().filter(|v| v.direction == direction).count();
        if cars_in_direction >= self.max_per_direction {
            return false;
        }

        // Check intersection capacity (limit to 4 vehicles in intersection)
        let vehicles_in_intersection = self.vehicles.iter().filter(|v| self.physics_engine.is_in_intersection(v.position)).count();
        if vehicles_in_intersection >= 4 {
            return false;
        }

        // Assign lane
        let lane = (self.next_id as usize) % crate::types::NUMBER_OF_LANES;

        // Check if there's already a vehicle near the spawn position
        let spawn_pos = Vehicle::get_start_position_with_lane(direction, lane);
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

        let mut vehicle = Vehicle::new(self.next_id, direction, route, lane, spawn_time);

        // Set initial target speed (default 100.0 units per second)
        let initial_speed = 100.0;
        vehicle.speed_controller.set_target_speed(initial_speed);

        stats.add_route(vehicle.route);
        self.vehicles.push(vehicle);
        self.next_id += 1;
        self.last_spawn_time = spawn_time;
        true
    }

    pub fn update_vehicles(&mut self, current_time: f64, dt: f32, stats: &mut StatisticsManager) {
        // Check intersection entry safety
        let vehicles_clone = self.vehicles.clone();
        for vehicle in &mut self.vehicles {
            if vehicle.is_at_intersection_entry() && !self.physics_engine.can_enter_intersection(vehicle, &vehicles_clone) {
                vehicle.speed_controller.set_target_speed(0.0);
            }
        }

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
            vehicle.distance_traveled += vehicle.speed_controller.get_speed() * dt;

            // Check if vehicle has reached its target point
            if let Some(target_point) = vehicle.path.get_current_waypoint() {
                let distance_to_target = PhysicsEngine::calculate_distance(
                    vehicle.position,
                    target_point
                );

                if distance_to_target < 2.0 {
                    vehicle.path.advance();

                    // Mark completion when vehicle exits the simulation area
                    if vehicle.path.is_complete() {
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
                    vehicle.position.x - 20,
                    vehicle.position.y - 20,
                    40,
                    40,
                );
                
                // Rotate texture based on direction (assuming image faces East/right)
                let rotation_angle = match vehicle.direction {
                    Direction::North => 90.0,
                    Direction::South => 270.0,
                    Direction::East => 0.0,
                    Direction::West => 180.0,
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