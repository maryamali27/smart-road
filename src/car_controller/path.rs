use super::Carcontroller;
use crate::car::Car;

impl<'a> Carcontroller<'a> {
    // Check if two cars are in the same lane (same path AND same direction AND laterally close)
    pub(crate) fn are_cars_aligned(&self, car1: &Car, car2: &Car) -> bool {
        // CRITICAL FIX: First check if cars share the same base lane (spawn lane).
        // Compare the first two waypoints which uniquely identify the lane entry segment.
        let waypoints1 = car1.path.waypoints();
        let waypoints2 = car2.path.waypoints();
        if waypoints1.len() < 2 || waypoints2.len() < 2 {
            return false;
        }

        let lane_tolerance = 2.0; // Slight tolerance for floating-point jitter
        let lane_mismatch = (waypoints1[0].x - waypoints2[0].x).abs() > lane_tolerance
            || (waypoints1[0].y - waypoints2[0].y).abs() > lane_tolerance
            || (waypoints1[1].x - waypoints2[1].x).abs() > lane_tolerance
            || (waypoints1[1].y - waypoints2[1].y).abs() > lane_tolerance;

        if lane_mismatch {
            return false;
        }
        
        // Cars are on the same path - now check direction and lateral alignment
        if let (Some(target1), Some(target2)) = (car1.path.get_current_target(), car2.path.get_current_target()) {
            let dx1 = target1.x - car1.pos.0;
            let dy1 = target1.y - car1.pos.1;
            let dist1 = (dx1 * dx1 + dy1 * dy1).sqrt();
            
            let dx2 = target2.x - car2.pos.0;
            let dy2 = target2.y - car2.pos.1;
            let dist2 = (dx2 * dx2 + dy2 * dy2).sqrt();
            
            if dist1 > 0.1 && dist2 > 0.1 {
                // Check 1: Are they moving in the same direction?
                let dir1 = (dx1 / dist1, dy1 / dist1);
                let dir2 = (dx2 / dist2, dy2 / dist2);
                let dot_product = dir1.0 * dir2.0 + dir1.1 * dir2.1;
                
                // Must be moving in same direction (within ~45 degrees)
                if dot_product <= 0.7 {
                    return false;  // Different directions
                }
                
                // Check 2: Are they laterally close (same lane)?
                // Calculate perpendicular distance between the two cars
                let dx_between = car2.pos.0 - car1.pos.0;
                let dy_between = car2.pos.1 - car1.pos.1;
                
                // Calculate lateral offset (perpendicular to car1's direction)
                // This is the cross product magnitude divided by direction length (which is 1)
                let lateral_offset = (dir1.0 * dy_between - dir1.1 * dx_between).abs();
                
                // Cars are in same lane if laterally within 80px (accounts for lane width ~50-100px)
                return lateral_offset < 80.0;
            }
        }
        // If we can't determine direction, assume they're NOT aligned (be conservative)
        false
    }
    
    // Estimate the remaining distance for a car to finish its path (used for lane-based emergency priority)
    #[allow(dead_code)]
    pub(crate) fn distance_to_path_completion(&self, car: &Car) -> f32 {
        let waypoint_count = car.path.waypoints().len();
        if waypoint_count == 0 || car.path.current_waypoint >= waypoint_count {
            return 0.0;
        }

        let mut distance = 0.0;
        let mut last_point = (car.pos.0, car.pos.1);

        for waypoint in &car.path.waypoints()[car.path.current_waypoint..] {
            let dx = waypoint.x - last_point.0;
            let dy = waypoint.y - last_point.1;
            distance += (dx * dx + dy * dy).sqrt();
            last_point = (waypoint.x, waypoint.y);
        }

        distance
    }

    // Calculate separation between two cars (returns actual distance)
    pub(crate) fn calculate_car_separation(&self, car1: &Car, car2: &Car) -> f32 {
        // Simple Euclidean distance calculation
        let dx = car2.pos.0 - car1.pos.0;
        let dy = car2.pos.1 - car1.pos.1;
        let distance = (dx * dx + dy * dy).sqrt();
        
        // Determine if car2 is ahead or behind car1 based on their movement direction
        if let Some(target1) = car1.path.get_current_target() {
            let dx1 = target1.x - car1.pos.0;
            let dy1 = target1.y - car1.pos.1;
            let dist1 = (dx1 * dx1 + dy1 * dy1).sqrt();
            
            if dist1 > 0.0 {
                let direction1 = (dx1 / dist1, dy1 / dist1);
                let to_car2 = (dx / distance, dy / distance);
                let dot_product = direction1.0 * to_car2.0 + direction1.1 * to_car2.1;
                
                // Positive dot product means car2 is ahead of car1, negative means behind
                // Return signed distance: positive if ahead, negative if behind
                distance * dot_product
            } else {
                // Car1 has no target, use simple distance
                distance
            }
        } else {
            // Car1 has no target, use simple distance
            distance
        }
    }
    
    // Check if a car has a clear path to exit the intersection
    #[allow(dead_code)]
    pub(crate) fn has_clear_path_to_exit(&self, car_id: u32, conflicting_cars: &[(u32, u32)]) -> bool {
        if let Some(car) = self.cars.iter().find(|c| c.id == car_id && c.active) {
            // Simple check: car is not blocked by other conflicting cars that are ahead
            // For now, assume all cars have a clear path if they're not stopped
            // (This is a simplified check - can be enhanced later)
            let car_speed = car.speed_controller.get_speed();
            
            // If car is moving, it likely has a path
            if car_speed > 1.0 {
                return true;
            }
            
            // If car is stopped, check if it's blocked by other conflicting cars
            for (other_id, _) in conflicting_cars {
                if *other_id == car_id {
                    continue;
                }
                if let Some(other_car) = self.cars.iter().find(|c| c.id == *other_id && c.active) {
                    // Check if other car is ahead and blocking
                    let dx = other_car.pos.0 - car.pos.0;
                    let dy = other_car.pos.1 - car.pos.1;
                    let distance = (dx * dx + dy * dy).sqrt();
                    
                    // If other car is very close and ahead, might be blocking
                    if distance < 50.0 {
                        // Check direction
                        if let Some(target) = car.path.get_current_target() {
                            let car_dx = target.x - car.pos.0;
                            let car_dy = target.y - car.pos.1;
                            let car_dist = (car_dx * car_dx + car_dy * car_dy).sqrt();
                            if car_dist > 0.1 {
                                let car_dir = (car_dx / car_dist, car_dy / car_dist);
                                let to_other = (dx / distance, dy / distance);
                                let dot = car_dir.0 * to_other.0 + car_dir.1 * to_other.1;
                                // If other car is ahead (dot > 0.5) and very close, it might be blocking
                                if dot > 0.5 {
                                    return false;
                                }
                            }
                        }
                    }
                }
            }
            
            // Default: assume clear path
            return true;
        }
        false
    }
}

