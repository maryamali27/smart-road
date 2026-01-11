use crate::types::Vehicle;
use sdl2::rect::Point;

pub struct PhysicsEngine {
    pub intersection_bounds: (i32, i32, u32, u32),
}

impl PhysicsEngine {
    pub fn new() -> Self {
        PhysicsEngine {
            intersection_bounds: (300, 200, 200, 200),
        }
    }

    pub fn update_position(&mut self, vehicle: &mut Vehicle, dt: f32) {
        // Update speed controller
        vehicle.speed_controller.update(dt);

        // Calculate direction vector based on current route target
        if vehicle.current_route_index < vehicle.route_points.len() {
            let target = vehicle.route_points[vehicle.current_route_index];
            let current = vehicle.position;

            let dx = target.x as f32 - current.x as f32;
            let dy = target.y as f32 - current.y as f32;
            let distance = (dx * dx + dy * dy).sqrt();

            if distance > 0.0 {
                let move_distance = vehicle.speed_controller.get_speed() * dt;
                let move_ratio = (move_distance / distance).min(1.0);

                vehicle.position.x += (dx * move_ratio) as i32;
                vehicle.position.y += (dy * move_ratio) as i32;
            }
        }
    }



    pub fn calculate_distance(p1: Point, p2: Point) -> f32 {
        let dx = p2.x as f32 - p1.x as f32;
        let dy = p2.y as f32 - p1.y as f32;
        (dx * dx + dy * dy).sqrt()
    }

    pub fn is_in_intersection(&self, position: Point) -> bool {
        position.x >= self.intersection_bounds.0 && position.x <= (self.intersection_bounds.0 + self.intersection_bounds.2 as i32) &&
        position.y >= self.intersection_bounds.1 && position.y <= (self.intersection_bounds.1 + self.intersection_bounds.3 as i32)
    }

    pub fn can_enter_intersection(&self, vehicle: &Vehicle, vehicles: &[Vehicle]) -> bool {
        if self.is_in_intersection(vehicle.position) {
            return true;
        }
        // Check for conflicting traffic in intersection
        let conflicting_directions = match vehicle.direction {
            crate::types::Direction::North | crate::types::Direction::South => vec![crate::types::Direction::East, crate::types::Direction::West],
            crate::types::Direction::East | crate::types::Direction::West => vec![crate::types::Direction::North, crate::types::Direction::South],
        };
        for v in vehicles {
            if self.is_in_intersection(v.position) && conflicting_directions.contains(&v.direction) {
                return false;
            }
        }
        true
    }

    pub fn enforce_safety_distance(&self, vehicles: &mut [Vehicle]) {
        for i in 0..vehicles.len() {
            for j in (i + 1)..vehicles.len() {
                let distance = Self::calculate_distance(vehicles[i].position, vehicles[j].position);
                let in_intersection = self.is_in_intersection(vehicles[i].position) || self.is_in_intersection(vehicles[j].position);
                let safety_distance = if in_intersection { 15.0 } else { vehicles[i].safety_distance };

                if distance <= safety_distance && vehicles[i].speed_controller.get_speed() > 0.0 && vehicles[j].speed_controller.get_speed() > 0.0 {
                    // Determine which vehicle should yield based on intersection entry time
                    let should_yield_i = Self::should_vehicle_yield(&vehicles[i], &vehicles[j], in_intersection);
                    let should_yield_j = Self::should_vehicle_yield(&vehicles[j], &vehicles[i], in_intersection);

                    if should_yield_i {
                        vehicles[i].speed_controller.yield_speed();
                    } else {
                        vehicles[i].speed_controller.emergency_stop();
                    }

                    if should_yield_j {
                        vehicles[j].speed_controller.yield_speed();
                    } else {
                        vehicles[j].speed_controller.emergency_stop();
                    }
                }
            }
        }
    }

    fn should_vehicle_yield(vehicle: &Vehicle, other: &Vehicle, in_intersection: bool) -> bool {
        if !in_intersection {
            // Outside intersection, yield to vehicle that entered intersection first
            if let (Some(t1), Some(t2)) = (vehicle.entered_intersection_time, other.entered_intersection_time) {
                return t1 > t2; // Later entry time yields
            }
            return false; // No yielding if neither has entered
        } else {
            // Inside intersection, more complex rules could be added here
            // For now, yield based on direction priority or entry time
            match (vehicle.direction, other.direction) {
                // Example: North-South have priority over East-West
                (crate::types::Direction::North | crate::types::Direction::South,
                 crate::types::Direction::East | crate::types::Direction::West) => false, // Don't yield, has priority
                (crate::types::Direction::East | crate::types::Direction::West,
                 crate::types::Direction::North | crate::types::Direction::South) => true, // Yield
                _ => {
                    // Same priority directions, yield based on entry time
                    if let (Some(t1), Some(t2)) = (vehicle.entered_intersection_time, other.entered_intersection_time) {
                        t1 > t2
                    } else {
                        false
                    }
                }
            }
        }
    }
}