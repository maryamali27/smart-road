use crate::types::{Direction, Vehicle};
use crate::physics::PhysicsEngine;
use crate::collision::CollisionDetector;
use crate::statistics::StatisticsManager;
use ggez::graphics::{self, DrawParam, Color, MeshBuilder, Rect};
use ggez::Context;
use ggez::mint;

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

    pub fn spawn_vehicle(&mut self, direction: Direction, spawn_time: f64, stats: &mut StatisticsManager, intersection_manager: &mut crate::intersection::IntersectionManager) -> bool {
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
            if distance < 130.0 { // Don't spawn if another vehicle is within safety distance
                return false;
            }
        }

        // Assign route based on lane: each lane has fixed route
        let route = Self::get_route_for_lane(direction, lane);

        let mut vehicle = Vehicle::new(self.next_id, direction, route, lane, spawn_time);

        // Set initial target speed (default 100.0 units per second)
        let initial_speed = 100.0;
        vehicle.speed_controller.set_target_speed(initial_speed);

        stats.add_route(vehicle.route);
        self.vehicles.push(vehicle);
        intersection_manager.register_vehicle(self.vehicles.last().unwrap());
        self.next_id += 1;
        self.last_spawn_time = spawn_time;
        true
    }

    pub fn update_vehicles(&mut self, current_time: f64, dt: f32, stats: &mut StatisticsManager) {
        // Check intersection entry safety and approach behavior
        let vehicles_clone = self.vehicles.clone();
        for vehicle in &mut self.vehicles {
            if vehicle.has_exited_intersection() {
                // Exited intersection - accelerate to fast speed to clear the road
                vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Fast.to_speed());
            } else if vehicle.is_at_intersection_entry() {
                // At the entry point - check if we can enter
                if !self.physics_engine.can_enter_intersection(vehicle, &vehicles_clone) {
                    // Slow down but don't stop completely - allow creeping
                    vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Slow.to_speed() * 0.5); // 25 speed
                } else {
                    // Can enter - proceed at medium speed
                    vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Medium.to_speed());
                }
            } else if vehicle.is_approaching_intersection() {
                // Approaching intersection - slow down gradually based on distance
                let distance = vehicle.distance_to_intersection();
                if distance < 50.0 {
                    // Very close - slow speed
                    vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Slow.to_speed());
                } else if distance < 100.0 {
                    // Getting close - medium speed
                    vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Medium.to_speed());
                }
                // If farther than 100 units, let them go at current speed (handled by CarController)
            } else if vehicle.is_in_intersection() {
                // Inside intersection - maintain medium speed to clear quickly
                if vehicle.speed_controller.get_speed() < crate::types::SpeedLevel::Medium.to_speed() {
                    vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Medium.to_speed());
                }
            } else if vehicle.speed_controller.get_speed() < 30.0 {
                // Vehicle is moving too slowly and not near intersection - resume movement
                vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Medium.to_speed());
            }
        }

        // Detect and resolve deadlocks (handles multiple stopped vehicles)
        self.physics_engine.detect_and_resolve_deadlock(&mut self.vehicles);

        // Update each vehicle's position and state
        for i in 0..self.vehicles.len() {
            // Record when vehicle enters intersection (separate scope)
            let should_record_entry = {
                self.vehicles[i].is_in_intersection() && self.vehicles[i].entered_intersection_time.is_none()
            };
            if should_record_entry {
                self.vehicles[i].entered_intersection_time = Some(current_time);
            }

            // Update position using physics
            self.physics_engine.update_position(&mut self.vehicles[i], dt);

            // Update distance traveled
            self.vehicles[i].distance_traveled += self.vehicles[i].speed_controller.get_speed() * dt;

            // Check if vehicle has completed its journey
            // Note: Waypoint advancement is handled in physics.rs to avoid double-advancement
            if self.vehicles[i].path.is_complete() {
                if self.vehicles[i].end_time.is_none() {
                    self.vehicles[i].end_time = Some(current_time);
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

    pub fn render_vehicles(&self, ctx: &mut Context, canvas: &mut graphics::Canvas, texture: Option<&graphics::Image>) -> Result<(), ggez::GameError> {
        for vehicle in &self.vehicles {
            if let Some(tex) = texture {
                // Calculate rotation based on movement direction
                let rotation_angle = if let Some(next_waypoint) = vehicle.path.get_current_waypoint() {
                    let dx = next_waypoint.x - vehicle.position.x;
                    let dy = next_waypoint.y - vehicle.position.y;
                    dy.atan2(dx) // atan2(dy, dx) gives angle from positive x-axis
                } else {
                    // Fallback to direction-based rotation
                    match vehicle.direction {
                        Direction::North => 90.0_f32.to_radians(),
                        Direction::South => 270.0_f32.to_radians(),
                        Direction::East => 0.0,
                        Direction::West => 180.0_f32.to_radians(),
                    }
                };

                // Scale to fit vehicle size
                let scale_x = vehicle.size.0 as f32 / tex.width() as f32;
                let scale_y = vehicle.size.1 as f32 / tex.height() as f32;

                let draw_param = DrawParam::default()
                    .dest(mint::Point2 { x: vehicle.position.x, y: vehicle.position.y })
                    .rotation(rotation_angle)
                    .scale([scale_x, scale_y])
                    .offset(mint::Point2 { x: 0.5, y: 0.5 }); // center rotation

                canvas.draw(tex, draw_param);
            } else {
                // Fallback to colored rectangle
                let color = match vehicle.route {
                    crate::types::Route::Right => Color::RED,
                    crate::types::Route::Straight => Color::GREEN,
                    crate::types::Route::Left => Color::BLUE,
                };
                let rect = Rect::new(
                    vehicle.position.x,
                    vehicle.position.y,
                    vehicle.size.0 as f32,
                    vehicle.size.1 as f32,
                );
                let mut builder = MeshBuilder::new();
                builder.rectangle(graphics::DrawMode::fill(), rect, color)?;
                let mesh_data = builder.build();
                let mesh = graphics::Mesh::from_data(ctx, mesh_data);
                canvas.draw(&mesh, DrawParam::default());
            }
        }
        Ok(())
    }

    fn get_route_for_lane(direction: Direction, lane: usize) -> crate::types::Route {
        use crate::types::{Direction, Route};
        match direction {
            Direction::North => match lane {
                0 => Route::Right,   // left lane: r (right turn)
                1 => Route::Straight, // center: s
                2 => Route::Left,    // right lane: l (left turn)
                _ => Route::Straight,
            },
            Direction::South => match lane {
                0 => Route::Left,    // left lane: l (left turn)
                1 => Route::Straight, // center: s
                2 => Route::Right,   // right lane: r (right turn)
                _ => Route::Straight,
            },
            Direction::East => match lane {
                0 => Route::Right,   // top lane: r (right turn)
                1 => Route::Straight, // middle: s
                2 => Route::Left,    // bottom lane: l (left turn)
                _ => Route::Straight,
            },
            Direction::West => match lane {
                0 => Route::Left,    // top lane: l (left turn)
                1 => Route::Straight, // middle: s
                2 => Route::Right,   // bottom lane: r (right turn)
                _ => Route::Straight,
            },
        }
    }

    pub fn get_active_vehicles(&self) -> usize {
        self.vehicles.len()
    }
}