use crate::types::{Vehicle, Direction, Route};

#[derive(Debug, Clone)]
pub struct CollisionInfo {
    pub vehicle_ids: (u32, u32),
    #[allow(dead_code)]
    pub time: f64,
}

pub struct CollisionDetector;

impl CollisionDetector {
    /// Check if two vehicles' paths actually conflict (could lead to real collision)
    fn paths_conflict(vehicle1: &Vehicle, vehicle2: &Vehicle) -> bool {
        // Same direction vehicles in same lane can conflict (rear-end collision)
        if vehicle1.direction == vehicle2.direction {
            // Check if they're in the same lane (close lateral distance)
            let lateral_dist = match vehicle1.direction {
                Direction::North | Direction::South => (vehicle1.position.x - vehicle2.position.x).abs(),
                Direction::East | Direction::West => (vehicle1.position.y - vehicle2.position.y).abs(),
            };
            // Increased lateral distance check to 45 pixels for even safer lane detection
            // This ensures vehicles stay better separated in their lanes
            return lateral_dist < 45.0;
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

        // Perpendicular directions - only safe if both turning right
        if vehicle1.route == Route::Right && vehicle2.route == Route::Right {
            return false;
        }

        // All other perpendicular combinations can potentially conflict
        true
    }

    pub fn check_collision(vehicle1: &Vehicle, vehicle2: &Vehicle) -> bool {
        // First check if paths even conflict
        if !Self::paths_conflict(vehicle1, vehicle2) {
            return false;
        }

        // Increased safety margin to 10 pixels (from 5) for better collision prevention
        // This creates more space between vehicles in all directions
        let safety_margin = 10.0;
        
        let half_w1 = (vehicle1.size.0 as f32 / 2.0) + safety_margin;
        let half_h1 = (vehicle1.size.1 as f32 / 2.0) + safety_margin;
        let half_w2 = (vehicle2.size.0 as f32 / 2.0) + safety_margin;
        let half_h2 = (vehicle2.size.1 as f32 / 2.0) + safety_margin;

        let left1 = vehicle1.position.x as f32 - half_w1;
        let right1 = vehicle1.position.x as f32 + half_w1;
        let top1 = vehicle1.position.y as f32 - half_h1;
        let bottom1 = vehicle1.position.y as f32 + half_h1;

        let left2 = vehicle2.position.x as f32 - half_w2;
        let right2 = vehicle2.position.x as f32 + half_w2;
        let top2 = vehicle2.position.y as f32 - half_h2;
        let bottom2 = vehicle2.position.y as f32 + half_h2;

        // Check for overlap with safety margins
        !(right1 <= left2 || right2 <= left1 || bottom1 <= top2 || bottom2 <= top1)
    }

    pub fn check_safety_violation(vehicle1: &Vehicle, vehicle2: &Vehicle) -> bool {
        // First check if paths even conflict - no close call if paths don't cross
        if !Self::paths_conflict(vehicle1, vehicle2) {
            return false;
        }

        // Calculate distance between vehicle centers
        let dx = vehicle2.position.x as f32 - vehicle1.position.x as f32;
        let dy = vehicle2.position.y as f32 - vehicle1.position.y as f32;
        let distance = (dx * dx + dy * dy).sqrt();

        // Enhanced safety buffer calculation with higher multiplier and minimum distance
        let speed_factor = (vehicle1.speed_controller.get_speed() + vehicle2.speed_controller.get_speed()) / 2.0;
        // Increased buffer to 50% of average speed with a minimum safety distance
        let min_safety_distance = 20.0; // Minimum additional safety distance
        let safety_buffer = (speed_factor * 0.5).max(min_safety_distance);
        
        distance < (vehicle1.safety_distance + safety_buffer)
    }

    pub fn detect_all_collisions(vehicles: &[Vehicle]) -> Vec<CollisionInfo> {
        let mut collisions = Vec::new();
        let current_time = get_current_time();

        for i in 0..vehicles.len() {
            for j in (i + 1)..vehicles.len() {
                if Self::check_collision(&vehicles[i], &vehicles[j]) {
                    collisions.push(CollisionInfo {
                        vehicle_ids: (vehicles[i].id, vehicles[j].id),
                        time: current_time,
                    });
                }
            }
        }

        collisions
    }

    pub fn detect_all_close_calls(vehicles: &[Vehicle]) -> Vec<CollisionInfo> {
        let mut close_calls = Vec::new();
        let current_time = get_current_time();

        for i in 0..vehicles.len() {
            for j in (i + 1)..vehicles.len() {
                if Self::check_safety_violation(&vehicles[i], &vehicles[j]) {
                    close_calls.push(CollisionInfo {
                        vehicle_ids: (vehicles[i].id, vehicles[j].id),
                        time: current_time,
                    });
                }
            }
        }

        close_calls
    }
}

fn get_current_time() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .expect("Time went backwards")
        .as_secs_f64()
}