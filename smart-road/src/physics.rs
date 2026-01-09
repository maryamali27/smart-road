use crate::types::Vehicle;
use sdl2::rect::Point;
use std::collections::HashMap;

pub struct PhysicsEngine {
    pub vehicle_velocities: HashMap<u32, f32>,
    pub acceleration_enabled: bool,
    pub intersection_bounds: (i32, i32, u32, u32),
}

impl PhysicsEngine {
    pub fn new() -> Self {
        PhysicsEngine {
            vehicle_velocities: HashMap::new(),
            acceleration_enabled: true,
            intersection_bounds: (300, 200, 200, 200),
        }
    }

    pub fn update_position(&mut self, vehicle: &mut Vehicle, dt: f32) {
        if self.acceleration_enabled {
            self.apply_acceleration(vehicle, dt);
        }
        
        // Calculate direction vector based on current route target
        if vehicle.current_route_index < vehicle.route_points.len() {
            let target = vehicle.route_points[vehicle.current_route_index];
            let current = vehicle.position;
            
            let vec_x = target.x as f32 - current.x as f32;
            let vec_y = target.y as f32 - current.y as f32;
            let length = (vec_x * vec_x + vec_y * vec_y).sqrt();
            
            if length > 0.0 {
                let unit_x = vec_x / length;
                let unit_y = vec_y / length;
                
                let move_x = unit_x * vehicle.velocity * dt * 60.0;
                let move_y = unit_y * vehicle.velocity * dt * 60.0;
                
                vehicle.position.x += move_x as i32;
                vehicle.position.y += move_y as i32;
            }
        }
    }

    fn apply_acceleration(&mut self, vehicle: &mut Vehicle, dt: f32) {
        let current_velocity = *self.vehicle_velocities.get(&vehicle.id).unwrap_or(&vehicle.velocity);
        
        let target_velocity = vehicle.velocity;
        
        let acceleration_rate = vehicle.acceleration;
        
        if (target_velocity - current_velocity).abs() > 0.01 {
            let new_velocity = if target_velocity > current_velocity {
                (current_velocity + acceleration_rate * dt).min(target_velocity)
            } else {
                (current_velocity - vehicle.braking_power * dt).max(target_velocity)
            };
            
            vehicle.velocity = new_velocity;
            self.vehicle_velocities.insert(vehicle.id, new_velocity);
        } else {
            self.vehicle_velocities.insert(vehicle.id, target_velocity);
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

    pub fn enforce_safety_distance(&self, vehicles: &mut [Vehicle]) {
        for i in 0..vehicles.len() {
            for j in (i + 1)..vehicles.len() {
                let distance = Self::calculate_distance(vehicles[i].position, vehicles[j].position);
                let in_intersection = self.is_in_intersection(vehicles[i].position) || self.is_in_intersection(vehicles[j].position);
                let safety_distance = if in_intersection { 5.0 } else { vehicles[i].safety_distance };

                if distance <= safety_distance {
                    // Too close - stop both vehicles to prevent collision
                    vehicles[i].velocity = 0.0;
                    vehicles[j].velocity = 0.0;
                }
            }
        }
    }
}