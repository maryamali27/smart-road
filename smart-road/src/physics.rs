use crate::types::Vehicle;
use ggez::glam::Vec2;

pub struct PhysicsEngine {
    pub intersection_bounds: (i32, i32, u32, u32),
}

impl PhysicsEngine {
    pub fn new() -> Self {
        PhysicsEngine {
            intersection_bounds: (350, 350, 100, 100),
        }
    }

    pub fn update_position(&mut self, vehicle: &mut Vehicle, dt: f32) {
        // Update speed controller
        vehicle.speed_controller.update(dt);

        // Simplified path following as per description
        if let Some(target) = vehicle.path.get_current_waypoint() {
            let dx = target.x - vehicle.position.x;
            let dy = target.y - vehicle.position.y;
            let distance = (dx * dx + dy * dy).sqrt();

            if distance > 1.0 {  // If not at target
                let speed = vehicle.speed_controller.get_speed();
                vehicle.position.x += (dx / distance) * speed * dt;
                vehicle.position.y += (dy / distance) * speed * dt;
            } else {
                vehicle.path.advance();
            }
        }
    }



    pub fn calculate_distance(p1: Vec2, p2: Vec2) -> f32 {
        p1.distance(p2)
    }

    pub fn is_in_intersection(&self, position: Vec2) -> bool {
        position.x >= self.intersection_bounds.0 as f32 && position.x <= (self.intersection_bounds.0 + self.intersection_bounds.2 as i32) as f32 &&
        position.y >= self.intersection_bounds.1 as f32 && position.y <= (self.intersection_bounds.1 + self.intersection_bounds.3 as i32) as f32
    }

    pub fn can_enter_intersection(&self, vehicle: &Vehicle, vehicles: &[Vehicle]) -> bool {
        // Already in intersection - always allow
        if self.is_in_intersection(vehicle.position) {
            return true;
        }

        // Check for vehicles already in intersection with conflicting paths
        for v in vehicles {
            if v.id == vehicle.id { continue; }
            if self.is_in_intersection(v.position) {
                // Check if their paths conflict
                if self.paths_conflict(vehicle, v) {
                    // Vehicle in intersection has priority - wait for it to clear
                    return false;
                }
            }
        }

        // Check for vehicles at entry with conflicting paths only
        // Don't block if paths don't conflict (parallel directions can enter together)
        for v in vehicles {
            if v.id == vehicle.id { continue; }

            // Skip vehicles that are already moving through (not waiting at entry)
            if v.speed_controller.get_speed() > 20.0 {
                continue;
            }

            if self.is_at_intersection_entry(v) && self.paths_conflict(vehicle, v) {
                // Both waiting at entry with conflicting paths - use priority/time
                if vehicle.priority < v.priority ||
                   (vehicle.priority == v.priority && vehicle.start_time > v.start_time) {
                    return false;
                }
            }
        }

        true
    }

    fn paths_conflict(&self, vehicle1: &Vehicle, vehicle2: &Vehicle) -> bool {
        use crate::types::Direction;
        use crate::types::Route;

        // Same direction vehicles never conflict (they're in same lane flow)
        if vehicle1.direction == vehicle2.direction {
            return false;
        }

        // Opposite directions
        let are_opposite = matches!(
            (vehicle1.direction, vehicle2.direction),
            (Direction::North, Direction::South) |
            (Direction::South, Direction::North) |
            (Direction::East, Direction::West) |
            (Direction::West, Direction::East)
        );

        if are_opposite {
            // Opposite directions only conflict if one is turning left
            return vehicle1.route == Route::Left || vehicle2.route == Route::Left;
        }

        // Perpendicular directions - most combinations can conflict in the intersection
        // Only safe: both turning right (they exit in different directions without crossing)
        if vehicle1.route == Route::Right && vehicle2.route == Route::Right {
            return false;
        }

        // All other perpendicular combinations can potentially conflict
        true
    }

    fn is_at_intersection_entry(&self, vehicle: &Vehicle) -> bool {
        use crate::types::Direction;
        match vehicle.direction {
            Direction::North => vehicle.position.y >= 340.0 && vehicle.position.y <= 350.0,
            Direction::South => vehicle.position.y <= 420.0 && vehicle.position.y >= 410.0,
            Direction::East => vehicle.position.x <= 420.0 && vehicle.position.x >= 410.0,
            Direction::West => vehicle.position.x >= 340.0 && vehicle.position.x <= 350.0,
        }
    }

    pub fn enforce_safety_distance(&self, vehicles: &mut [Vehicle]) {
        for i in 0..vehicles.len() {
            if let Some(emergency) = self.check_emergency_braking(&vehicles[i], vehicles) {
                vehicles[emergency].speed_controller.yield_speed();
            }
        }
    }

    pub fn check_emergency_braking(&self, vehicle: &Vehicle, other_cars: &[Vehicle]) -> Option<usize> {
        for (j, other) in other_cars.iter().enumerate() {
            if vehicle.id == other.id { continue; }

            let time_to_collision = self.calculate_ttc(vehicle, other);
            if time_to_collision < vehicle.safety_distance / vehicle.speed_controller.get_speed().max(0.1) {
                return Some(j);
            }
        }
        None
    }

    pub fn calculate_ttc(&self, vehicle1: &Vehicle, vehicle2: &Vehicle) -> f32 {
        let relative_speed = (vehicle1.speed_controller.get_speed() - vehicle2.speed_controller.get_speed()).abs();
        if relative_speed < 0.1 {
            return f32::INFINITY; // No collision if speeds are similar
        }

        let distance = Self::calculate_distance(vehicle1.position, vehicle2.position);
        distance / relative_speed
    }

    #[allow(dead_code)]
    pub fn predict_future_position(&self, vehicle: &Vehicle, time_ahead: f32) -> ggez::glam::Vec2 {
        let speed = vehicle.speed_controller.get_speed();
        let direction = self.get_direction_vector(vehicle);
        vehicle.position + direction * speed * time_ahead
    }

    #[allow(dead_code)]
    fn get_direction_vector(&self, vehicle: &Vehicle) -> ggez::glam::Vec2 {
        if let Some(target) = vehicle.path.get_current_waypoint() {
            let dx = target.x - vehicle.position.x;
            let dy = target.y - vehicle.position.y;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 0.0 {
                ggez::glam::Vec2::new(dx / dist, dy / dist)
            } else {
                ggez::glam::Vec2::ZERO
            }
        } else {
            ggez::glam::Vec2::ZERO
        }
    }

    pub fn detect_and_resolve_deadlock(&self, vehicles: &mut [Vehicle]) {
        // Identify stopped vehicles (speed < 5.0 to catch slow-moving gridlocks too)
        let stopped_vehicles: Vec<usize> = vehicles.iter().enumerate()
            .filter(|(_, v)| v.speed_controller.get_speed() < 5.0)
            .map(|(i, _)| i)
            .collect();

        if stopped_vehicles.len() >= 2 {
            // Check if they are in a deadlock (all stopped and close to each other)
            let mut in_deadlock = true;
            for &i in &stopped_vehicles {
                for &j in &stopped_vehicles {
                    if i != j {
                        let dist = Self::calculate_distance(vehicles[i].position, vehicles[j].position);
                        if dist > 200.0 { // If any pair is far, not a deadlock
                            in_deadlock = false;
                        }
                    }
                }
            }

            if in_deadlock {
                // Select the vehicle with highest priority to proceed
                // If tied on priority, use earlier arrival time
                let mut best_idx = stopped_vehicles[0];
                for &idx in &stopped_vehicles {
                    let v = &vehicles[idx];
                    let best = &vehicles[best_idx];
                    if v.priority > best.priority ||
                       (v.priority == best.priority && v.start_time < best.start_time) {
                        best_idx = idx;
                    }
                }

                // Before allowing to proceed, check if path is actually clear
                // of non-deadlocked vehicles that might be moving
                let best_vehicle = &vehicles[best_idx];
                let mut path_clear = true;

                for (i, v) in vehicles.iter().enumerate() {
                    if stopped_vehicles.contains(&i) || i == best_idx {
                        continue; // Skip deadlocked vehicles
                    }

                    // Check if this moving vehicle is in our path
                    let dist = Self::calculate_distance(best_vehicle.position, v.position);
                    if dist < 80.0 {
                        // Check if it's actually in our direction of travel
                        if let Some(target) = best_vehicle.path.get_current_waypoint() {
                            let dx = target.x - best_vehicle.position.x;
                            let dy = target.y - best_vehicle.position.y;
                            let to_other_x = v.position.x - best_vehicle.position.x;
                            let to_other_y = v.position.y - best_vehicle.position.y;

                            // Dot product to see if other vehicle is ahead
                            let dot = dx * to_other_x + dy * to_other_y;
                            if dot > 0.0 {
                                path_clear = false;
                                break;
                            }
                        }
                    }
                }

                if path_clear {
                    // Allow the best vehicle to proceed at slow speed (not full speed)
                    vehicles[best_idx].speed_controller.set_target_speed(50.0);
                }
            }
        }
    }


}