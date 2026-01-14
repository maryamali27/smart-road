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

    pub fn update_position(&mut self, vehicle: &mut Vehicle, dt: f32, vehicle_positions: &[(ggez::glam::Vec2, f32)]) {
        // Check if vehicle has AI controller
        if let Some(ai_controller) = &vehicle.ai_controller {
            // Use AI to decide actions
            let sensor_data = ai_controller.get_sensor_data(vehicle, vehicle_positions);
            let (throttle, _steering) = ai_controller.decide_action(&sensor_data);

            // Apply AI decisions
            if throttle > 0.0 {
                vehicle.speed_controller.set_target_speed(vehicle.speed_controller.get_speed() + throttle * 20.0);
            } else {
                vehicle.speed_controller.set_target_speed(vehicle.speed_controller.get_speed() + throttle * 50.0);
            }

            // For now, steering is not used (vehicles follow predefined paths)
            // Could be extended to adjust path based on steering
        }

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
        if self.is_in_intersection(vehicle.position) {
            return true;
        }

        // Check for vehicles already in intersection blocking entry
        for v in vehicles {
            if v.id == vehicle.id { continue; }
            if self.is_in_intersection(v.position) {
                // Check if their paths conflict
                if self.paths_conflict(vehicle, v) {
                    // Use priority and TTC to decide
                    let ttc = self.calculate_ttc(vehicle, v);
                    if ttc < 2.0 { // If collision imminent
                        if vehicle.priority <= v.priority {
                            return false; // Lower priority yields
                        }
                    }
                }
            }
        }

        // First-come, first-served: check if higher priority or earlier arrival
        for v in vehicles {
            if v.id == vehicle.id { continue; }
            if self.is_at_intersection_entry(v) {
                if vehicle.priority < v.priority || (vehicle.priority == v.priority && vehicle.start_time > v.start_time) {
                    return false;
                }
            }
        }

        true
    }

    fn paths_conflict(&self, vehicle1: &Vehicle, vehicle2: &Vehicle) -> bool {
        // Simple check: if both are moving through similar areas
        // For simplicity, check if directions conflict
        use crate::types::Direction;
        use crate::types::Route;
        match (vehicle1.direction, vehicle1.route, vehicle2.direction, vehicle2.route) {
            // Conflicting turns
            (Direction::North, Route::Left, Direction::East, Route::Straight) |
            (Direction::East, Route::Straight, Direction::North, Route::Left) => true,
            // Add more conflict rules as needed
            _ => false,
        }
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
        // Identify stopped vehicles
        let stopped_vehicles: Vec<usize> = vehicles.iter().enumerate()
            .filter(|(_, v)| v.speed_controller.get_speed() < 0.1)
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
                let mut highest_priority_idx = stopped_vehicles[0];
                for &idx in &stopped_vehicles {
                    if vehicles[idx].priority > vehicles[highest_priority_idx].priority {
                        highest_priority_idx = idx;
                    }
                }

                // Allow it to proceed
                vehicles[highest_priority_idx].speed_controller.set_target_speed(100.0);
            }
        }
    }


}