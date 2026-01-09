use crate::types::{Direction, Route, Vehicle};
use sdl2::rect::Point;
use std::collections::HashMap;

pub struct IntersectionManager {
    pub intersection_area: (i32, i32, u32, u32), // x, y, width, height
    pub lane_occupancy: HashMap<(Direction, Route), Vec<u32>>, // Vehicles in each lane
    pub intersection_occupancy: Vec<u32>, // Vehicles in intersection
    pub vehicle_routes: HashMap<u32, (Direction, Route)>, // Track vehicle routes
}

impl IntersectionManager {
    pub fn new() -> Self {
        IntersectionManager {
            intersection_area: (350, 350, 100, 100), // Center 100x100 area
            lane_occupancy: HashMap::new(),
            intersection_occupancy: Vec::new(),
            vehicle_routes: HashMap::new(),
        }
    }

    pub fn register_vehicle(&mut self, vehicle: &Vehicle) {
        self.vehicle_routes.insert(vehicle.id, (vehicle.direction, vehicle.route));
        
        let key = (vehicle.direction, vehicle.route);
        self.lane_occupancy.entry(key).or_insert_with(Vec::new).push(vehicle.id);
    }

    pub fn update_vehicle_position(&mut self, vehicle: &Vehicle, in_intersection: bool) {
        if in_intersection {
            if !self.intersection_occupancy.contains(&vehicle.id) {
                self.intersection_occupancy.push(vehicle.id);
            }
        } else {
            self.intersection_occupancy.retain(|&id| id != vehicle.id);
        }
    }

    pub fn can_enter_intersection(&self, vehicle_id: u32) -> bool {
        // Simple rule: allow entry if intersection is not occupied by conflicting vehicles
        // In a real implementation, we would check for conflicts based on routes
        !self.intersection_occupancy.iter().any(|&id| id != vehicle_id)
    }

    pub fn is_in_intersection(&self, position: Point) -> bool {
        let (x, y, w, h) = self.intersection_area;
        position.x >= x && position.x <= x + w as i32 &&
        position.y >= y && position.y <= y + h as i32
    }

    pub fn manage_traffic(&mut self, vehicles: &mut Vec<Vehicle>) {
        for vehicle in vehicles.iter_mut() {
            let in_intersection = self.is_in_intersection(vehicle.position);
            
            if in_intersection {
                self.update_vehicle_position(vehicle, true);
                
                // Check for potential conflicts and adjust velocity
                self.adjust_velocity_for_conflicts(vehicle, vehicles);
            } else {
                self.update_vehicle_position(vehicle, false);
            }
        }
    }

    fn adjust_velocity_for_conflicts(&mut self, vehicle: &mut Vehicle, all_vehicles: &[Vehicle]) {
        // Check for close vehicles
        for other_vehicle in all_vehicles {
            if other_vehicle.id == vehicle.id {
                continue;
            }

            let dx = other_vehicle.position.x as f32 - vehicle.position.x as f32;
            let dy = other_vehicle.position.y as f32 - vehicle.position.y as f32;
            let distance = (dx * dx + dy * dy).sqrt();

            if distance < vehicle.safety_distance {
                // Reduce velocity to maintain safety
                vehicle.velocity = vehicle.min_velocity.max(vehicle.velocity - 0.5);
            } else if distance > vehicle.safety_distance + 30.0 {
                // Gradually increase velocity if safe
                vehicle.velocity = vehicle.max_velocity.min(vehicle.velocity + 0.1);
            }
        }
    }
}