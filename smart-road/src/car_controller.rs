use crate::types::{Vehicle, SpeedLevel};
use crate::physics::PhysicsEngine;

pub struct CarController {
    min_safe_distance: f32,
}

impl CarController {
    pub fn new() -> Self {
        CarController {
            min_safe_distance: 60.0, // Base safe distance in units
        }
    }

    pub fn update_velocity(&self, vehicle: &mut Vehicle, nearby_vehicles: &[&Vehicle]) {
        // Calculate safe distance based on velocity (higher speed = more distance needed)
        let safe_distance = self.calculate_safe_distance(vehicle.speed_controller.get_speed());

        // Find vehicles that are actually in our path (same lane or will intersect)
        if let Some((closest_vehicle, distance)) = self.find_closest_vehicle_in_path(vehicle, nearby_vehicles) {
            if distance < safe_distance * 0.5 {
                // Very close - brake hard but maintain minimum creep speed to avoid deadlock
                let leader_speed = closest_vehicle.speed_controller.get_speed();
                let new_speed = (leader_speed * 0.5).max(10.0); // Minimum 10 to keep moving
                vehicle.speed_controller.set_target_speed(new_speed);
            } else if distance < safe_distance {
                // Within safety distance - match speed or slow down, but keep moving
                let target_speed = closest_vehicle.speed_controller.get_speed().min(SpeedLevel::Slow.to_speed()).max(15.0);
                vehicle.speed_controller.set_target_speed(target_speed);
            } else if distance < safe_distance * 1.5 {
                // Approaching - slow down gradually
                vehicle.speed_controller.set_target_speed(SpeedLevel::Medium.to_speed());
            }
            // If farther than 1.5x safe distance, don't change speed (let other logic handle it)
        }
    }

    fn calculate_safe_distance(&self, velocity: f32) -> f32 {
        // Safety distance increases with velocity
        // At 50 speed: 60 + 25 = 85 units
        // At 100 speed: 60 + 50 = 110 units
        // At 150 speed: 60 + 75 = 135 units
        self.min_safe_distance + velocity * 0.5
    }

    fn find_closest_vehicle_in_path<'a>(&self, vehicle: &Vehicle, nearby_vehicles: &[&'a Vehicle]) -> Option<(&'a Vehicle, f32)> {
        let mut closest: Option<(&Vehicle, f32)> = None;

        for other in nearby_vehicles {
            if other.id == vehicle.id {
                continue;
            }

            // Check if the other vehicle is actually in our path
            if !self.is_in_path(vehicle, other) {
                continue;
            }

            let distance = self.distance_to_vehicle(vehicle, other);

            if closest.is_none() || distance < closest.unwrap().1 {
                closest = Some((other, distance));
            }
        }

        closest
    }

    /// Check if another vehicle is in our path (could cause collision)
    /// Uses actual movement direction from waypoint, not spawn direction
    fn is_in_path(&self, vehicle: &Vehicle, other: &Vehicle) -> bool {
        // Get actual movement direction from current waypoint
        let waypoint = match vehicle.path.get_current_waypoint() {
            Some(wp) => wp,
            None => return false, // No waypoint, not in path
        };

        let dx = waypoint.x - vehicle.position.x;
        let dy = waypoint.y - vehicle.position.y;

        // Determine primary movement axis
        let moving_horizontally = dx.abs() > dy.abs();

        let (is_ahead, lateral_distance) = if moving_horizontally {
            // Moving primarily in X direction
            let is_ahead = if dx > 0.0 {
                // Moving right (+X), other must be to our right
                other.position.x > vehicle.position.x
            } else {
                // Moving left (-X), other must be to our left
                other.position.x < vehicle.position.x
            };
            let lateral = (other.position.y - vehicle.position.y).abs();
            (is_ahead, lateral)
        } else {
            // Moving primarily in Y direction
            let is_ahead = if dy > 0.0 {
                // Moving down (+Y), other must be below us
                other.position.y > vehicle.position.y
            } else {
                // Moving up (-Y), other must be above us
                other.position.y < vehicle.position.y
            };
            let lateral = (other.position.x - vehicle.position.x).abs();
            (is_ahead, lateral)
        };

        // Vehicle is in our path if:
        // 1. It's ahead of us in our direction of travel
        // 2. It's within our lane width (lateral distance < lane width)
        // Lane width is about 60 units (30 offset between lanes), use 40 for tighter tolerance
        is_ahead && lateral_distance < 40.0
    }

    fn distance_to_vehicle(&self, vehicle: &Vehicle, other: &Vehicle) -> f32 {
        PhysicsEngine::calculate_distance(vehicle.position, other.position)
    }
}