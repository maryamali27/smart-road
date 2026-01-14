use crate::types::{Direction, Route, Vehicle};
use ggez::glam::Vec2;
use std::collections::HashMap;

#[derive(Debug, Clone)]
pub struct Reservation {
    #[allow(dead_code)]
    pub car_id: u32,
    pub path: Vec<Vec2>,
    #[allow(dead_code)]
    pub start_time: f32,
    pub end_time: f32,
}

#[allow(dead_code)]
pub struct IntersectionManager {
    pub intersection_area: (i32, i32, u32, u32), // x, y, width, height
    pub lane_occupancy: HashMap<(Direction, Route), Vec<u32>>, // Vehicles in each lane
    pub intersection_occupancy: Vec<u32>, // Vehicles in intersection
    pub vehicle_routes: HashMap<u32, (Direction, Route)>, // Track vehicle routes
    pub reservations: HashMap<u32, Reservation>, // Reservation-based system
}

#[allow(dead_code)]
impl IntersectionManager {
    pub fn new() -> Self {
        IntersectionManager {
            intersection_area: (350, 350, 100, 100), // Center 100x100 area
            lane_occupancy: HashMap::new(),
            intersection_occupancy: Vec::new(),
            vehicle_routes: HashMap::new(),
            reservations: HashMap::new(),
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



    pub fn is_in_intersection(&self, position: Vec2) -> bool {
        let (x, y, w, h) = self.intersection_area;
        position.x >= x as f32 && position.x <= (x + w as i32) as f32 &&
        position.y >= y as f32 && position.y <= (y + h as i32) as f32
    }

    pub fn manage_traffic(&mut self, vehicles: &mut Vec<Vehicle>) {
        for vehicle in vehicles.iter_mut() {
            let in_intersection = self.is_in_intersection(vehicle.position);

            if in_intersection {
                self.update_vehicle_position(vehicle, true);

                // Check for potential conflicts and adjust velocity
                // self.adjust_velocity_for_conflicts(vehicle, &*vehicles);
            } else {
                self.update_vehicle_position(vehicle, false);
            }
        }
    }

    // Reservation-based system methods
    pub fn can_enter_intersection(&self, vehicle: &Vehicle, time: f32) -> bool {
        // Check if the car's path through the intersection is clear
        let car_path = self.predict_car_path(vehicle);

        // Check for conflicts with other cars' reserved paths
        for (other_car_id, reservation) in &self.reservations {
            if *other_car_id != vehicle.id && self.paths_conflict(&car_path, &reservation.path) {
                let time_until_clear = reservation.end_time - time;
                if time_until_clear > 0.0 {
                    return false; // Path not clear yet
                }
            }
        }

        // If we get here, the path is clear
        true
    }

    pub fn predict_car_path(&self, vehicle: &Vehicle) -> Vec<Vec2> {
        // Predict the car's path through the intersection
        // For simplicity, use the vehicle's current path waypoints
        vehicle.path.waypoints.clone()
    }

    fn paths_conflict(&self, path1: &[Vec2], path2: &[Vec2]) -> bool {
        // Simple conflict detection: check if paths overlap in space and time
        // This is a simplified version; real implementation would consider timing
        for p1 in path1 {
            for p2 in path2 {
                let distance = (p1.x - p2.x).powi(2) + (p1.y - p2.y).powi(2);
                if distance < 100.0 { // Within conflict threshold
                    return true;
                }
            }
        }
        false
    }

    pub fn reserve_path(&mut self, vehicle: &Vehicle, start_time: f32, duration: f32) {
        let path = self.predict_car_path(vehicle);
        let reservation = Reservation {
            car_id: vehicle.id,
            path,
            start_time,
            end_time: start_time + duration,
        };
        self.reservations.insert(vehicle.id, reservation);
    }

    pub fn clear_reservation(&mut self, vehicle_id: u32) {
        self.reservations.remove(&vehicle_id);
    }

}