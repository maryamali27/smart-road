use crate::types::{Vehicle, SpeedLevel};

// Global token for exclusive access (simple and safe for single-threaded sim)
static mut INTERSECTION_TOKEN: u32 = 0;

pub struct CarController;

impl CarController {
    pub fn new() -> Self {
        CarController
    }

    pub fn update_velocity(&self, vehicle: &mut Vehicle, nearby_vehicles: &[&Vehicle]) {
        const MIN_MOVING_SPEED: f32 = 30.0;
        let current_target = vehicle.speed_controller.target_speed;

        // ONLY respect true emergency stops (very low speed)
        if current_target < 20.0 && current_target > 0.0 {
            return;
        }

        // If NOT in intersection → move at Medium speed
        if !vehicle.is_in_intersection() {
            vehicle.speed_controller.set_target_speed(SpeedLevel::Medium.to_speed());
            return;
        }

        // Inside intersection: check if path ahead is clear
        let waypoint = match vehicle.path.get_current_waypoint() {
            Some(wp) => wp,
            None => {
                // No waypoint? Assume clear and proceed
                vehicle.speed_controller.set_target_speed(SpeedLevel::Medium.to_speed());
                return;
            }
        };

        let dx: f32; 
        let dy: f32;
        let dist_to_waypoint: f32 = ((waypoint.x - vehicle.position.x).powi(2) + (waypoint.y - vehicle.position.y).powi(2)).sqrt();
        if dist_to_waypoint > 0.0 {
            dx = (waypoint.x - vehicle.position.x) / dist_to_waypoint;
            dy = (waypoint.y - vehicle.position.y) / dist_to_waypoint;
        } else {
            dx = 0.0;
            dy = 0.0;
        }

        let mut blocked = false;
        for &other in nearby_vehicles {
            if other.id == vehicle.id { continue; }
            if !other.is_in_intersection() { continue; }

            let ox: f32 = other.position.x - vehicle.position.x;
            let oy: f32 = other.position.y - vehicle.position.y;

            let proj: f32 = ox * dx + oy * dy;
            let perp_dist: f32; 
            if dist_to_waypoint > 0.0 {
                perp_dist = ((ox - proj * dx).powi(2) + (oy - proj * dy).powi(2)).sqrt();
            } else {
                perp_dist = (ox.powi(2) + oy.powi(2)).sqrt();
            }

            if proj > 0.0 && perp_dist < 25.0 && proj < 50.0 {
                blocked = true;
                break;
            }
        }

        if blocked {
            // Yield by setting target_speed to 6.0 — but also ensure current_speed is not 0.0
            vehicle.speed_controller.set_target_speed(MIN_MOVING_SPEED * 0.2); // 6.0
            // CRITICAL: If current_speed is 0.0, force it to 5.0 to prevent freeze
            if vehicle.speed_controller.current_speed < 5.0 {
                vehicle.speed_controller.current_speed = 5.0;
            }
        } else {
            // Path is clear — set target and current to Medium speed
            vehicle.speed_controller.set_target_speed(SpeedLevel::Medium.to_speed());
            vehicle.speed_controller.current_speed = SpeedLevel::Medium.to_speed(); // Force immediate movement
        }
    }

    // Static method to release the token
    pub fn release_reservation(vehicle_id: u32) {
        unsafe {
            if INTERSECTION_TOKEN == vehicle_id {
                INTERSECTION_TOKEN = 0;
            }
        }
    }
}