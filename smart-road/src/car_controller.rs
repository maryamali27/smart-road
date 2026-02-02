use crate::types::{Vehicle, SpeedLevel};

pub struct CarController;

impl CarController {
    pub fn new() -> Self {
        CarController
    }

    pub fn update_velocity(&self, vehicle: &mut Vehicle, nearby_vehicles: &[&Vehicle]) {
        const MIN_MOVING_SPEED: f32 = 30.0;
        let current_target = vehicle.speed_controller.target_speed;
        if current_target < 20.0 && current_target > 0.0 {
            return; // Respect emergency stops
        }

        // STEP 1: If NOT in intersection → move at Medium speed
        if !vehicle.is_in_intersection() {
            vehicle.speed_controller.set_target_speed(SpeedLevel::Medium.to_speed());
            return;
        }

        // STEP 2: Inside intersection — check if path ahead is clear
        let waypoint = match vehicle.path.get_current_waypoint() {
            Some(wp) => wp,
            None => return, // No path? Do nothing.
        };
        let dx = waypoint.x - vehicle.position.x;
        let dy = waypoint.y - vehicle.position.y;
        let dist_to_waypoint = (dx * dx + dy * dy).sqrt();

        // If we're very close, we're exiting — proceed
        if dist_to_waypoint < 10.0 {
            vehicle.speed_controller.set_target_speed(SpeedLevel::Medium.to_speed());
            return;
        }

        // Project our direction
        let dir_x: f32; 
        let dir_y: f32;
        if dist_to_waypoint > 0.0 {
            dir_x = dx / dist_to_waypoint;
            dir_y = dy / dist_to_waypoint;
        } else {
            dir_x = 0.0;
            dir_y = 0.0;
        }

        // Check for vehicles directly ahead (within 50 units, same lane)
        let mut someone_ahead = false;
        for &other in nearby_vehicles {
            if other.id == vehicle.id { continue; }
            if !other.is_in_intersection() { continue; }

            // Vector from us to other
            let to_other_x = other.position.x - vehicle.position.x;
            let to_other_y = other.position.y - vehicle.position.y;

            // Project onto our direction
            let proj = to_other_x * dir_x + to_other_y * dir_y;
            let perp_dist = ((to_other_x - proj * dir_x).powi(2) + (to_other_y - proj * dir_y).powi(2)).sqrt();

            // If other is ahead of us (proj > 0) and in our lane (perp_dist < 25), block
            if proj > 0.0 && perp_dist < 25.0 && proj < 50.0 {
                someone_ahead = true;
                break;
            }
        }

        if someone_ahead {
            // Yield slowly (but don't stop!)
            vehicle.speed_controller.set_target_speed(MIN_MOVING_SPEED * 0.2); // 6.0
        } else {
            // Path is clear — proceed at Medium speed
            vehicle.speed_controller.set_target_speed(SpeedLevel::Medium.to_speed());
        }
    }
}