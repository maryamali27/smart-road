use crate::types::{Direction, Route, Vehicle};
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
        self.next_id += 1;
        self.last_spawn_time = spawn_time;
        true
    }

    /// Predictive collision check - stop vehicles before they collide
    /// Looks ahead multiple time steps to catch imminent collisions
    pub fn prevent_imminent_collisions(&mut self, dt: f32) {
        let n = self.vehicles.len();
        let mut should_stop = vec![false; n];
        let mut should_slow = vec![false; n];

        // Look ahead multiple time steps (0.5s, 1.0s, 1.5s)
        let look_ahead_times = [dt, 0.5, 1.0, 1.5];

        for i in 0..n {
            let v1 = &self.vehicles[i];
            let v1_speed = v1.speed_controller.get_speed();

            // Skip if already stopped
            if v1_speed < 1.0 {
                continue;
            }

            for j in (i + 1)..n {
                let v2 = &self.vehicles[j];

                // Skip if paths don't conflict - no need to slow down for non-conflicting paths
                if !Self::paths_could_conflict(v1, v2) {
                    continue;
                }

                // Check at multiple time points
                for &look_ahead in &look_ahead_times {
                    // Calculate predicted position for v1
                    let v1_future = self.predict_position(v1, look_ahead);
                    let v2_future = self.predict_position(v2, look_ahead);

                    let future_distance = v1_future.distance(v2_future);

                    // Thresholds based on how far ahead we're looking
                    let collision_threshold = if look_ahead <= dt {
                        30.0 // Immediate collision
                    } else if look_ahead <= 0.5 {
                        40.0 // Very soon
                    } else if look_ahead <= 1.0 {
                        50.0 // Soon
                    } else {
                        60.0 // Approaching
                    };

                    if future_distance < collision_threshold {
                        // Determine who should stop/slow based on priority and position
                        let v1_should_yield = self.should_yield(v1, v2);

                        if look_ahead <= dt {
                            // Immediate collision - emergency stop
                            if v1_should_yield {
                                should_stop[i] = true;
                            } else {
                                should_stop[j] = true;
                            }
                        } else if look_ahead <= 0.5 {
                            // Very imminent - hard brake
                            if v1_should_yield {
                                should_stop[i] = true;
                            } else {
                                should_stop[j] = true;
                            }
                        } else {
                            // Future collision - slow down
                            if v1_should_yield {
                                should_slow[i] = true;
                            } else {
                                should_slow[j] = true;
                            }
                        }
                        break; // Found a collision at this time, no need to check further
                    }
                }
            }
        }

        // Apply stops and slows
        for i in 0..n {
            if should_stop[i] {
                self.vehicles[i].speed_controller.set_target_speed(0.0);
            } else if should_slow[i] {
                let current_target = self.vehicles[i].speed_controller.target_speed;
                self.vehicles[i].speed_controller.set_target_speed(current_target.min(30.0));
            }
        }
    }

    /// Check if two vehicles' paths could potentially conflict
    fn paths_could_conflict(v1: &Vehicle, v2: &Vehicle) -> bool {
        // Same direction - check if in same lane
        if v1.direction == v2.direction {
            let lateral_dist = match v1.direction {
                Direction::North | Direction::South => (v1.position.x - v2.position.x).abs(),
                Direction::East | Direction::West => (v1.position.y - v2.position.y).abs(),
            };
            return lateral_dist < 25.0;
        }

        // Opposite directions - only conflict if one is turning left
        let are_opposite = matches!(
            (v1.direction, v2.direction),
            (Direction::North, Direction::South) |
            (Direction::South, Direction::North) |
            (Direction::East, Direction::West) |
            (Direction::West, Direction::East)
        );

        if are_opposite {
            return v1.route == Route::Left || v2.route == Route::Left;
        }

        // Perpendicular - safe if both turning right
        if v1.route == Route::Right && v2.route == Route::Right {
            return false;
        }

        true
    }

    /// Predict where a vehicle will be after a given time
    fn predict_position(&self, vehicle: &crate::types::Vehicle, time: f32) -> ggez::glam::Vec2 {
        let speed = vehicle.speed_controller.get_speed();
        if let Some(target) = vehicle.path.get_current_waypoint() {
            let dx = target.x - vehicle.position.x;
            let dy = target.y - vehicle.position.y;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 1.0 {
                let move_dist = speed * time;
                ggez::glam::Vec2::new(
                    vehicle.position.x + (dx / dist) * move_dist.min(dist),
                    vehicle.position.y + (dy / dist) * move_dist.min(dist)
                )
            } else {
                vehicle.position
            }
        } else {
            vehicle.position
        }
    }

    /// Determine if v1 should yield to v2
    fn should_yield(&self, v1: &crate::types::Vehicle, v2: &crate::types::Vehicle) -> bool {
        // Lower priority yields
        if v1.priority < v2.priority {
            return true;
        }
        if v1.priority > v2.priority {
            return false;
        }
        // Same priority - later arrival yields
        v1.start_time > v2.start_time
    }

    pub fn update_vehicles(&mut self, current_time: f64, dt: f32, stats: &mut StatisticsManager) {
        // Check intersection entry safety and approach behavior
        let vehicles_clone = self.vehicles.clone();
        for vehicle in &mut self.vehicles {
            // IMPORTANT: Preserve CarController emergency decisions
            // If speed was set very low (< 20) for safety, don't override it
            let current_target = vehicle.speed_controller.target_speed;
            let is_emergency_speed = current_target < 20.0 && current_target > 0.0;

            if vehicle.has_exited_intersection() {
                // Exited intersection - accelerate to fast speed to clear the road
                // Safe to override here since we're leaving the danger zone
                vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Fast.to_speed());
            } else if vehicle.is_at_intersection_entry() {
                // At the entry point - check if we can enter
                if !self.physics_engine.can_enter_intersection(vehicle, &vehicles_clone) {
                    // Cannot enter - slow down significantly to wait
                    vehicle.speed_controller.set_target_speed(10.0);
                } else if !is_emergency_speed {
                    // Can enter and no emergency - proceed at medium speed
                    vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Medium.to_speed());
                }
                // If emergency speed, keep it
            } else if vehicle.is_approaching_intersection() {
                // Approaching intersection - only adjust if not in emergency
                if !is_emergency_speed {
                    let distance = vehicle.distance_to_intersection();
                    if distance < 50.0 {
                        vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Slow.to_speed());
                    } else if distance < 100.0 {
                        vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Medium.to_speed());
                    }
                }
            } else if vehicle.is_in_intersection() {
                // Inside intersection - only boost if completely stopped (prevents stalling)
                // Respect emergency speeds (5-20 range)
                if vehicle.speed_controller.get_speed() < 1.0 && !is_emergency_speed {
                    vehicle.speed_controller.set_target_speed(crate::types::SpeedLevel::Slow.to_speed());
                }
            } else if vehicle.speed_controller.get_speed() < 30.0 && !is_emergency_speed {
                // Vehicle is moving too slowly and not near intersection - resume movement
                // But only if not in an emergency stop situation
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
        // Target car width to fit in lane visually
        // The lanes are spaced 30 units apart, but visually the road is wider
        let target_width = 45.0_f32;

        for vehicle in &self.vehicles {
            if let Some(tex) = texture {
                // The car sprite faces UP by default
                // atan2(dy, dx) gives angle from positive X-axis (facing right)
                // Since sprite faces UP (which is -π/2 from right), we add π/2 to correct
                let rotation_angle = if let Some(next_waypoint) = vehicle.path.get_current_waypoint() {
                    let dx = next_waypoint.x - vehicle.position.x;
                    let dy = next_waypoint.y - vehicle.position.y;
                    let dist = (dx * dx + dy * dy).sqrt();
                    if dist > 0.1 {
                        // Add π/2 because sprite faces UP, not RIGHT
                        dy.atan2(dx) + std::f32::consts::FRAC_PI_2
                    } else {
                        // At waypoint, use direction-based rotation
                        match vehicle.direction {
                            Direction::North => std::f32::consts::PI,
                            Direction::South => 0.0,
                            Direction::East => -std::f32::consts::FRAC_PI_2,
                            Direction::West => std::f32::consts::FRAC_PI_2,
                        }
                    }
                } else {
                    // Fallback to direction-based rotation
                    match vehicle.direction {
                        Direction::North => std::f32::consts::PI,
                        Direction::South => 0.0,
                        Direction::East => -std::f32::consts::FRAC_PI_2,
                        Direction::West => std::f32::consts::FRAC_PI_2,
                    }
                };

                // Scale uniformly to maintain aspect ratio
                // Scale based on width to fit in lane
                let scale = target_width / tex.width() as f32;

                let draw_param = DrawParam::default()
                    .dest(mint::Point2 { x: vehicle.position.x, y: vehicle.position.y })
                    .rotation(rotation_angle)
                    .scale([scale, scale])  // Uniform scale maintains aspect ratio
                    .offset(mint::Point2 { x: 0.5, y: 0.5 });

                canvas.draw(tex, draw_param);
            } else {
                // Fallback to colored rectangle (approximate car shape)
                let color = match vehicle.route {
                    crate::types::Route::Right => Color::RED,
                    crate::types::Route::Straight => Color::GREEN,
                    crate::types::Route::Left => Color::BLUE,
                };
                let car_w = target_width;
                let car_l = target_width * 1.5;  // Car is roughly 1.5x longer than wide
                let half_w = car_w / 2.0;
                let half_l = car_l / 2.0;
                let rect = Rect::new(
                    vehicle.position.x - half_w,
                    vehicle.position.y - half_l,
                    car_w,
                    car_l,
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