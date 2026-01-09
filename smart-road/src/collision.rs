use crate::types::Vehicle;

#[derive(Debug, Clone)]
pub struct CollisionInfo {
    pub vehicle_ids: (u32, u32),
    pub time: f64,
}

pub struct CollisionDetector;

impl CollisionDetector {
    pub fn check_collision(vehicle1: &Vehicle, vehicle2: &Vehicle) -> bool {
        let dx = vehicle2.position.x as f32 - vehicle1.position.x as f32;
        let dy = vehicle2.position.y as f32 - vehicle1.position.y as f32;
        let distance = (dx * dx + dy * dy).sqrt();
        
        distance < 10.0 // Collision if closer than 10 units
    }

    pub fn check_safety_violation(vehicle1: &Vehicle, vehicle2: &Vehicle) -> bool {
        let dx = vehicle2.position.x as f32 - vehicle1.position.x as f32;
        let dy = vehicle2.position.y as f32 - vehicle1.position.y as f32;
        let distance = (dx * dx + dy * dy).sqrt();
        
        distance < vehicle1.safety_distance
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