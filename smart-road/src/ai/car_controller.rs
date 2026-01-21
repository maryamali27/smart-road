#[derive(Debug, Clone)]
pub struct AICarController {
    // Simple rule-based AI parameters
    safe_distance: f32,
    max_speed: f32,
    #[allow(dead_code)]
    min_speed: f32,
}

impl AICarController {
    pub fn new() -> Self {
        AICarController {
            safe_distance: 120.0,
            max_speed: 120.0,
            min_speed: 30.0,
        }
    }

    pub fn decide_action(&self, sensor_data: &[f32]) -> (f32, f32) {
        let normalized_distance = sensor_data[0];
        let normalized_speed = sensor_data[1];
        let normalized_relative_speed = sensor_data[2];
        let safety_violation = sensor_data[4];

        let mut throttle = 0.0;
        let steering = 0.0; // No steering for now (follows path)

        // AI decision logic
        if safety_violation > 0.5 {
            // Emergency brake if too close
            throttle = -1.0;
        } else if normalized_distance < 0.3 {
            // Slow down if getting close
            throttle = -0.5;
        } else if normalized_distance > 0.8 && normalized_speed < 0.8 {
            // Speed up if safe and not at max
            throttle = 0.3;
        } else if normalized_relative_speed > 0.2 {
            // Match speed of vehicle ahead if faster
            throttle = 0.1;
        } else if normalized_relative_speed < -0.2 {
            // Slow down if vehicle ahead is slower
            throttle = -0.2;
        }

        (throttle, steering)
    }

    pub fn get_sensor_data(&self, vehicle: &crate::types::Vehicle, vehicle_positions: &[(ggez::glam::Vec2, f32)]) -> Vec<f32> {
        // vehicle_positions: (position, speed) tuples
        // Simple sensor data: distance to nearest vehicle, current speed, direction alignment
        let mut nearest_distance = 1000.0;
        let mut nearest_relative_speed = 0.0;

        for (pos, speed) in vehicle_positions {
            let distance = (vehicle.position - *pos).length();
            // Skip if distance is very small (this is likely the vehicle itself)
            if distance < 1.0 {
                continue;
            }
            if distance < nearest_distance {
                nearest_distance = distance;
                nearest_relative_speed = speed - vehicle.speed_controller.get_speed();
            }
        }

        // Normalize values
        let normalized_distance = (nearest_distance / 200.0).min(1.0); // Max sensing distance 200
        let normalized_speed = vehicle.speed_controller.get_speed() / self.max_speed;
        let normalized_relative_speed = (nearest_relative_speed / 50.0).clamp(-1.0, 1.0);

        // Direction alignment (simplified)
        let direction_alignment = 1.0; // Perfect alignment for now

        // Safety distance violation
        let safety_violation = if nearest_distance < self.safe_distance { 1.0 } else { 0.0 };

        vec![
            normalized_distance,
            normalized_speed,
            normalized_relative_speed,
            direction_alignment,
            safety_violation,
        ]
    }
}