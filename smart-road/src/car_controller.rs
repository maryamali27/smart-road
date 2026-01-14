use crate::types::Vehicle;
use crate::physics::PhysicsEngine;

pub struct CarController {
    #[allow(dead_code)]
    min_safe_distance: f32,
}

impl CarController {
    pub fn new() -> Self {
        CarController {
            min_safe_distance: 120.0, // Base safe distance
        }
    }

    pub fn update_velocity(&self, vehicle: &mut Vehicle, nearby_vehicles: &[&Vehicle]) {
        // Calculate safe distance based on velocity
        let safe_distance = self.calculate_safe_distance(vehicle.speed_controller.get_speed());

        if let Some(closest_vehicle) = self.find_closest_vehicle_ahead(vehicle, nearby_vehicles) {
            let distance = self.distance_to_vehicle(vehicle, closest_vehicle);

            // Simple rule-based following
            if distance < safe_distance {
                // Too close, decelerate
                vehicle.speed_controller.set_target_speed(vehicle.speed_controller.get_speed() * 0.8);
            } else if distance > safe_distance * 1.5 {
                // Far enough, accelerate
                vehicle.speed_controller.set_target_speed(100.0); // Default speed
            }
        } else {
            // No vehicles ahead, accelerate to max speed
            vehicle.speed_controller.set_target_speed(100.0);
        }
    }

    fn calculate_safe_distance(&self, velocity: f32) -> f32 {
        // Simple calculation: base distance + velocity factor
        self.min_safe_distance + velocity * 0.5
    }

    fn find_closest_vehicle_ahead<'a>(&self, vehicle: &Vehicle, nearby_vehicles: &[&'a Vehicle]) -> Option<&'a Vehicle> {
        let mut closest: Option<&Vehicle> = None;
        let mut min_distance = f32::INFINITY;

        for other in nearby_vehicles {
            if other.id == vehicle.id {
                continue;
            }

            // Check if other vehicle is ahead (simplified: same direction or in path)
            // For simplicity, check if in front based on position
            let is_ahead = match vehicle.direction {
                crate::types::Direction::North => other.position.y > vehicle.position.y,
                crate::types::Direction::South => other.position.y < vehicle.position.y,
                crate::types::Direction::East => other.position.x > vehicle.position.x,
                crate::types::Direction::West => other.position.x < vehicle.position.x,
            };

            if is_ahead {
                let distance = self.distance_to_vehicle(vehicle, other);
                if distance < min_distance {
                    min_distance = distance;
                    closest = Some(other);
                }
            }
        }

        closest
    }

    fn distance_to_vehicle(&self, vehicle: &Vehicle, other: &Vehicle) -> f32 {
        PhysicsEngine::calculate_distance(vehicle.position, other.position)
    }
}