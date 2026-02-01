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

    #[allow(dead_code)]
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

        // Check for vehicles approaching or at entry with conflicting paths
        for v in vehicles {
            if v.id == vehicle.id { continue; }

            // Check if other vehicle is near the intersection (within 100 units)
            let near_intersection = self.is_near_intersection(v);

            if near_intersection && self.paths_conflict(vehicle, v) {
                // Both near intersection with conflicting paths - use priority/time
                if vehicle.priority < v.priority ||
                   (vehicle.priority == v.priority && vehicle.start_time > v.start_time) {
                    return false;
                }
            }
        }

        true
    }

    fn is_near_intersection(&self, vehicle: &Vehicle) -> bool {
        let (ix, iy, iw, ih) = self.intersection_bounds;
        let margin = 80.0; // Check vehicles approaching within 80 units
        vehicle.position.x >= (ix as f32 - margin) &&
        vehicle.position.x <= ((ix + iw as i32) as f32 + margin) &&
        vehicle.position.y >= (iy as f32 - margin) &&
        vehicle.position.y <= ((iy + ih as i32) as f32 + margin)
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

    #[allow(dead_code)]
    fn is_at_intersection_entry(&self, vehicle: &Vehicle) -> bool {
        use crate::types::Direction;
        match vehicle.direction {
            Direction::North => vehicle.position.y >= 340.0 && vehicle.position.y <= 350.0,
            Direction::South => vehicle.position.y <= 420.0 && vehicle.position.y >= 410.0,
            Direction::East => vehicle.position.x <= 420.0 && vehicle.position.x >= 410.0,
            Direction::West => vehicle.position.x >= 340.0 && vehicle.position.x <= 350.0,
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