use crate::types::{Direction, Route, Vehicle};
use crate::physics::PhysicsEngine;
use crate::collision::CollisionDetector;
use crate::statistics::StatisticsManager;
use ggez::graphics::{self, DrawParam, Color, MeshBuilder, Rect};
use ggez::Context;
use ggez::mint;

// Minimum additional gap to leave when stopping to avoid cars sticking together
const MIN_STOP_GAP: f32 = 2.0; // Was 8.0 -> Tighter following possible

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
            if distance < 80.0 { // Was 130.0 -> now 80.0 for tighter but safe spawning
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
        if n < 2 { return; }

        let should_stop = vec![false; n];
        let mut should_slow = vec![false; n];
        // Optional safe target speeds computed to slow vehicles smoothly
        let mut safe_target: Vec<Option<f32>> = vec![None; n];

        // Look ahead multiple time steps (immediate small step + longer horizons)
        let look_ahead_times = [dt, 0.5, 1.0];

        for i in 0..n {
            let v1 = &self.vehicles[i];
            let v1_speed = v1.speed_controller.get_speed();

            // Skip if already stopped
            if v1_speed < 1.0 {
                continue;
            }

            for j in (0..n).filter(|&x| x != i) {
                let v2 = &self.vehicles[j];

                // Skip if paths don't conflict
                if !Self::paths_could_conflict(v1, v2) {
                    continue;
                }

                // Compare predictions
                for &look_ahead in &look_ahead_times {
                    let v1_future = self.predict_position(v1, look_ahead);
                    let v2_future = self.predict_position(v2, look_ahead);
                    let future_distance = v1_future.distance(v2_future);

                    let collision_threshold = if look_ahead <= dt { 30.0 } else if look_ahead <= 0.5 { 40.0 } else { 50.0 };

                    if future_distance < collision_threshold {
                        // Decide which vehicle should stop/slow based on simple rules:
                        // - If same direction (possible rear-end), trailing vehicle should stop/slow
                        // - If conflicting at intersection, lower priority or later arrival yields
                        if v1.direction == v2.direction {
                            // Determine which is ahead along path by projecting to current waypoint
                            if let (Some(t1), Some(t2)) = (v1.path.get_current_waypoint(), v2.path.get_current_waypoint()) {
                                // Use distance to own waypoint as heuristic: smaller distance => closer to waypoint (ahead)
                                let d1 = (t1.x - v1.position.x).hypot(t1.y - v1.position.y);
                                let d2 = (t2.x - v2.position.x).hypot(t2.y - v2.position.y);
                                // If v1 is behind v2 (d1 > d2) then v1 should stop
                                if d1 > d2 {
                                    // v1 is behind v2: compute smooth stop speed based on braking distance
                                    let separation = (v2.position.distance(v1.position) - (v1.size.1 as f32 + v2.size.1 as f32) / 2.0).max(0.0);
                                    let b = v1.speed_controller.braking_power;
                                    let safe = if separation <= 0.0 { 0.0 } else { (2.0 * b * separation).sqrt() };
                                    safe_target[i] = Some(safe.min(v1.speed_controller.target_speed));
                                    should_slow[i] = true;
                                } else if d2 > d1 {
                                    let separation = (v1.position.distance(v2.position) - (v1.size.1 as f32 + v2.size.1 as f32) / 2.0).max(0.0);
                                    let b = v2.speed_controller.braking_power;
                                    let safe = if separation <= 0.0 { 0.0 } else { (2.0 * b * separation).sqrt() };
                                    safe_target[j] = Some(safe.min(v2.speed_controller.target_speed));
                                    should_slow[j] = true;
                                } else {
                                    // fallback: slow the faster one to be conservative
                                    if v1_speed > v2.speed_controller.get_speed() {
                                        let separation = (v2.position.distance(v1.position) - (v1.size.1 as f32 + v2.size.1 as f32) / 2.0).max(0.0);
                                        let b = v1.speed_controller.braking_power;
                                        let safe = if separation <= 0.0 { 0.0 } else { (2.0 * b * separation).sqrt() };
                                        safe_target[i] = Some(safe.min(v1.speed_controller.target_speed));
                                        should_slow[i] = true;
                                    } else {
                                        let separation = (v1.position.distance(v2.position) - (v1.size.1 as f32 + v2.size.1 as f32) / 2.0).max(0.0);
                                        let b = v2.speed_controller.braking_power;
                                        let safe = if separation <= 0.0 { 0.0 } else { (2.0 * b * separation).sqrt() };
                                        safe_target[j] = Some(safe.min(v2.speed_controller.target_speed));
                                        should_slow[j] = true;
                                    }
                                }
                            } else {
                                // No waypoint info - be conservative and slow the faster one using braking calc
                                if v1_speed > v2.speed_controller.get_speed() {
                                    let separation = (v2.position.distance(v1.position) - (v1.size.1 as f32 + v2.size.1 as f32) / 2.0).max(0.0);
                                    let b = v1.speed_controller.braking_power;
                                    let safe = if separation <= 0.0 { 0.0 } else { (2.0 * b * separation).sqrt() };
                                    safe_target[i] = Some(safe.min(v1.speed_controller.target_speed));
                                    should_slow[i] = true;
                                } else {
                                    let separation = (v1.position.distance(v2.position) - (v1.size.1 as f32 + v2.size.1 as f32) / 2.0).max(0.0);
                                    let b = v2.speed_controller.braking_power;
                                    let safe = if separation <= 0.0 { 0.0 } else { (2.0 * b * separation).sqrt() };
                                    safe_target[j] = Some(safe.min(v2.speed_controller.target_speed));
                                    should_slow[j] = true;
                                }
                            }
                        } else {
                            // Conflicting directions
                            // Use priority and start_time to decide who yields
                            if v1.priority < v2.priority || (v1.priority == v2.priority && v1.start_time > v2.start_time) {
                                // v1 yields: compute safe stop speed based on separation to conflict point
                                let separation = (v2.position.distance(v1.position) - (v1.size.1 as f32 + v2.size.1 as f32) / 2.0).max(0.0);
                                let b = v1.speed_controller.braking_power;
                                let safe = if separation <= 0.0 { 0.0 } else { (2.0 * b * separation).sqrt() };
                                safe_target[i] = Some(safe.min(v1.speed_controller.target_speed));
                                should_slow[i] = true;
                            } else if v2.priority < v1.priority || (v2.priority == v1.priority && v2.start_time > v1.start_time) {
                                let separation = (v1.position.distance(v2.position) - (v1.size.1 as f32 + v2.size.1 as f32) / 2.0).max(0.0);
                                let b = v2.speed_controller.braking_power;
                                let safe = if separation <= 0.0 { 0.0 } else { (2.0 * b * separation).sqrt() };
                                safe_target[j] = Some(safe.min(v2.speed_controller.target_speed));
                                should_slow[j] = true;
                            } else {
                                // If equal, slow both
                                let separation = (v1.position.distance(v2.position) - (v1.size.1 as f32 + v2.size.1 as f32) / 2.0).max(0.0);
                                let b1 = v1.speed_controller.braking_power;
                                let b2 = v2.speed_controller.braking_power;
                                let safe1 = if separation <= 0.0 { 0.0 } else { (2.0 * b1 * separation).sqrt() };
                                let safe2 = if separation <= 0.0 { 0.0 } else { (2.0 * b2 * separation).sqrt() };
                                safe_target[i] = Some(safe1.min(v1.speed_controller.target_speed));
                                safe_target[j] = Some(safe2.min(v2.speed_controller.target_speed));
                                should_slow[i] = true;
                                should_slow[j] = true;
                            }
                        }

                        break; // no need to check further lookahead times for this pair
                    }
                }
            }
        }

        // Apply computed safe targets and slows (do not override emergency low speeds)
        for idx in 0..n {
            let current_target = self.vehicles[idx].speed_controller.target_speed;
            let is_emergency = current_target < 20.0 && current_target > 0.0;
            if is_emergency { continue; }

            if let Some(safe) = safe_target[idx] {
                // If safe is very small, stop; otherwise set to safe (smooth deceleration handled by controller)
                if safe < 1.0 {
                    self.vehicles[idx].speed_controller.set_target_speed(0.0);
                } else {
                    self.vehicles[idx].speed_controller.set_target_speed(safe);
                }
            } else if should_stop[idx] {
                self.vehicles[idx].speed_controller.set_target_speed(0.0);
            } else if should_slow[idx] {
                // Gentle slow if no precise safe speed calculated
                self.vehicles[idx].speed_controller.set_target_speed(current_target.min(30.0));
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
    #[allow(dead_code)]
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
                // If CarController held reservation state, this is where you'd release it:
                // self.car_controller.release_reservation(vehicle.id); // Requires CarController instance in CarManager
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

        // *** REMOVED THE DEADLOCK RESOLUTION CALL ***
        // self.physics_engine.detect_and_resolve_deadlock(&mut self.vehicles);

        // Prevent imminent collisions based on predicted positions
        // This sets target speeds to 0 or slows vehicles so they won't move into each other
        self.prevent_imminent_collisions(dt);

        // Update each vehicle's speed first so predictions use the updated current_speed
        let n = self.vehicles.len();
        for v in &mut self.vehicles {
            v.speed_controller.update(dt);
        }

        // Predict proposed positions after dt using updated speeds
        let mut proposed: Vec<ggez::glam::Vec2> = Vec::with_capacity(n);
        for v in &self.vehicles {
            proposed.push(self.predict_position(v, dt));
        }

        // Commit positions in priority order (higher priority first), breaking ties by earlier start_time
        let mut indices: Vec<usize> = (0..n).collect();
        indices.sort_by(|&a, &b| {
            let va = &self.vehicles[a];
            let vb = &self.vehicles[b];
            vb.priority.cmp(&va.priority).then_with(|| va.start_time.partial_cmp(&vb.start_time).unwrap_or(std::cmp::Ordering::Equal))
        });

        // Track final positions as we commit so later vehicles cannot move into committed spaces
        let mut final_positions: Vec<ggez::glam::Vec2> = self.vehicles.iter().map(|v| v.position).collect();

        for &idx in &indices {
            let current_pos = self.vehicles[idx].position;
            let desired = proposed[idx];

            // quick check: if desired equals current, nothing to do
            if desired == current_pos {
                final_positions[idx] = current_pos;
                continue;
            }

            // If moving to desired would collide with any already-committed position, step back along the path
            let mut collides = false;
            for (j, &other_pos) in final_positions.iter().enumerate() {
                if j == idx { continue; }
                // create temporary clones to test collision
                let mut a = self.vehicles[idx].clone();
                let mut b = self.vehicles[j].clone();
                a.position = desired;
                b.position = other_pos;
                // Use only the small hitbox-based gap to allow tight following and smooth flow
                // When car A moves forward, car B should be able to fill the gap immediately
                let required_distance = ((a.size.1 as f32 + b.size.1 as f32) / 2.0) + MIN_STOP_GAP;
                if CollisionDetector::check_collision(&a, &b) || a.position.distance(b.position) < required_distance {
                    collides = true;
                    break;
                }
            }

            if !collides {
                final_positions[idx] = desired;
            } else {
                // Binary-search along the movement vector to find the farthest safe point
                let mut low = 0.0_f32;
                let mut high = 1.0_f32;
                let dir = desired - current_pos;
                let mut best = current_pos;
                for _ in 0..6 { // 6 iterations gives decent precision
                    let mid = (low + high) / 2.0;
                    let probe = current_pos + dir * mid;
                    let mut hit = false;
                    for (j, &other_pos) in final_positions.iter().enumerate() {
                        if j == idx { continue; }
                        let mut a = self.vehicles[idx].clone();
                        let mut b = self.vehicles[j].clone();
                        a.position = probe;
                        b.position = other_pos;
                        // Use only the small hitbox-based gap to allow tight following and smooth flow
                        let required_distance = ((a.size.1 as f32 + b.size.1 as f32) / 2.0) + MIN_STOP_GAP;
                        if CollisionDetector::check_collision(&a, &b) || a.position.distance(b.position) < required_distance {
                            hit = true;
                            break;
                        }
                    }
                    if hit {
                        high = mid;
                    } else {
                        best = probe;
                        low = mid;
                    }
                }

                // If best is essentially current_pos, we must stop
                if (best - current_pos).length() < 0.1 {
                    final_positions[idx] = current_pos;
                    // set emergency stop target to ensure vehicle remains stopped
                    self.vehicles[idx].speed_controller.set_target_speed(0.0);
                } else {
                    final_positions[idx] = best;
                    // reduce target speed proportionally to movement fraction for smoothness
                    let fraction = (best - current_pos).length() / (desired - current_pos).length().max(1e-6);
                    let new_target = self.vehicles[idx].speed_controller.target_speed * fraction;
                    self.vehicles[idx].speed_controller.set_target_speed(new_target.max(0.0));
                }
            }
        }

        // Apply final positions and update per-vehicle state (distance traveled, waypoint advancement, entry times)
        for i in 0..n {
            let old_pos = self.vehicles[i].position;
            let new_pos = final_positions[i];
            // Record entry to intersection if needed
            if self.vehicles[i].is_in_intersection() && self.vehicles[i].entered_intersection_time.is_none() {
                self.vehicles[i].entered_intersection_time = Some(current_time);
            }

            self.vehicles[i].position = new_pos;

            // Update distance traveled
            let moved = (new_pos - old_pos).length();
            self.vehicles[i].distance_traveled += moved;

            // Advance waypoint if we reached it (use same threshold as physics.rs)
            if let Some(target) = self.vehicles[i].path.get_current_waypoint() {
                let dx = target.x - self.vehicles[i].position.x;
                let dy = target.y - self.vehicles[i].position.y;
                let dist = (dx * dx + dy * dy).sqrt();
                if dist <= 1.0 {
                    self.vehicles[i].path.advance();
                }
            }

            // Check completion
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