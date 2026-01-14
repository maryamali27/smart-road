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

        // Calculate direction vector based on current route target
        if let Some(target) = vehicle.path.get_current_waypoint() {
            let current = vehicle.position;

            let dx = target.x - current.x;
            let dy = target.y - current.y;
            let distance = (dx * dx + dy * dy).sqrt();

            if distance > 0.0 {
                let move_distance = vehicle.speed_controller.get_speed() * dt;
                let move_ratio = (move_distance / distance).min(1.0);

                vehicle.position.x += dx * move_ratio;
                vehicle.position.y += dy * move_ratio;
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
        // Smart intersection: allow entry only if no vehicle is currently in the intersection
        for v in vehicles {
            if self.is_in_intersection(v.position) {
                return false;
            }
        }
        true
    }

    pub fn enforce_safety_distance(&self, vehicles: &mut [Vehicle]) {
        for i in 0..vehicles.len() {
            for j in (i + 1)..vehicles.len() {
                let distance = Self::calculate_distance(vehicles[i].position, vehicles[j].position);
                let safety_distance = vehicles[i].safety_distance;

                if distance <= safety_distance && vehicles[i].speed_controller.get_speed() > 0.0 && vehicles[j].speed_controller.get_speed() > 0.0 {
                    // Determine which vehicle should yield based on intersection entry time
                    let in_intersection = self.is_in_intersection(vehicles[i].position) || self.is_in_intersection(vehicles[j].position);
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

    fn should_vehicle_yield(vehicle: &Vehicle, other: &Vehicle, _in_intersection: bool) -> bool {
        // Yield based on direction priority: North-South have priority over East-West
        match (vehicle.direction, other.direction) {
            // North-South have priority over East-West
            (crate::types::Direction::North | crate::types::Direction::South,
             crate::types::Direction::East | crate::types::Direction::West) => false, // Don't yield
            (crate::types::Direction::East | crate::types::Direction::West,
             crate::types::Direction::North | crate::types::Direction::South) => true, // Yield
            _ => {
                // Same priority directions, yield based on entry time into intersection
                if let (Some(t1), Some(t2)) = (vehicle.entered_intersection_time, other.entered_intersection_time) {
                    t1 > t2 // Later entry yields
                } else {
                    // If neither entered, yield based on id (arbitrary)
                    vehicle.id > other.id
                }
            }
        }
    }
}