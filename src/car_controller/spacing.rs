use super::Carcontroller;
use crate::car::Car;

impl<'a> Carcontroller<'a> {
    // Check if car is approaching intersection (within a certain distance threshold)
    pub(crate) fn is_approaching_intersection(&self, car: &Car) -> bool {
        // Define intersection boundaries - MUST match RadarSystem and Car bounds!
        let intersection_min_x = 260.0;
        let intersection_max_x = 540.0;
        let intersection_min_y = 288.0;
        let intersection_max_y = 560.0;
        
        let (x, y) = car.pos;
        
        // Only consider cars very close to intersection boundary (stop closer)
        let approaching_threshold = 65.0; // Balanced - enough room for entry sequencing
        
        // Only consider cars that are outside the intersection
        if x >= intersection_min_x && x <= intersection_max_x && y >= intersection_min_y && y <= intersection_max_y {
            return false; // Already inside
        }
        
        // Check if car will enter intersection based on its next target
        if let Some(target) = car.path.get_current_target() {
            let dx = target.x - x;
            let dy = target.y - y;
            let distance_to_target = (dx * dx + dy * dy).sqrt();
            
            if distance_to_target > 0.0 {
                // Calculate distance to nearest intersection edge
                let dist_to_x_min = (x - intersection_min_x).abs();
                let dist_to_x_max = (x - intersection_max_x).abs();
                let dist_to_y_min = (y - intersection_min_y).abs();
                let dist_to_y_max = (y - intersection_max_y).abs();
                
                let min_dist_to_edge = dist_to_x_min.min(dist_to_x_max).min(dist_to_y_min).min(dist_to_y_max);
                
                // Check if the car's movement direction will take it into the intersection
                let direction_x = dx / distance_to_target;
                let direction_y = dy / distance_to_target;
                
                // Determine which edge the car is approaching
                let approaching_edge = if dist_to_x_min < dist_to_x_max.min(dist_to_y_min).min(dist_to_y_max) {
                    // Approaching from left (x_min edge)
                    direction_x > 0.0 // Moving right
                } else if dist_to_x_max < dist_to_y_min.min(dist_to_y_max) {
                    // Approaching from right (x_max edge)  
                    direction_x < 0.0 // Moving left
                } else if dist_to_y_min < dist_to_y_max {
                    // Approaching from top (y_min edge)
                    direction_y > 0.0 // Moving down
                } else {
                    // Approaching from bottom (y_max edge)
                    direction_y < 0.0 // Moving up
                };
                
                // Car is approaching if close to edge and moving toward intersection
                min_dist_to_edge < approaching_threshold && approaching_edge
            } else {
                false
            }
        } else {
            false
        }
    }
    
    // Apply safe spacing: Stop only if intersection blocked OR stopped car ahead in same lane
    pub(crate) fn apply_safe_spacing(&mut self, car_index: usize, dt: f32, cars_in_intersection_count: usize) {
        use crate::types::CAR_HEIGHT;
        
        let minimum_center_distance = CAR_HEIGHT + 40.0; // 80px minimum (40px edge gap, much more safety)
        let safe_following_distance = minimum_center_distance + 50.0; // 130px - much much safer queue gaps
        
        let car = &self.cars[car_index];
        
        // Don't apply spacing if car has already passed through intersection
        if car.has_passed_intersection {
            return;
        }

        // Don't stop cars with emergency override - they've been selected to proceed
        if car.emergency_override_active {
            let car = &mut self.cars[car_index];
            car.speed_controller.v_target = car.speed_controller.v_max;
            car.speed_controller.update(dt);
            return;
        }
        
        // RULE 1: Check if car is yielding
        // CRITICAL: Stop yielding cars BEFORE they reach the conflict point or if already in intersection
        if car.is_yielding {
            // Case 1: Car is approaching intersection and has conflict_distance set
            if car.conflict_distance < f32::INFINITY && car.conflict_distance > 0.0 {
                // conflict_distance is the distance to conflict point (with safety margin already subtracted)
                // We need to check if car is within that distance. Since conflict point is inside intersection,
                // we approximate by checking if car is close to intersection boundary and within conflict_distance
                let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);
                
                // Stop if we're within conflict_distance of where we should stop
                // Add small threshold to account for movement this frame
                let stop_threshold = 50.0; // Increased from 30.0 to stop much earlier
                if distance_to_intersection <= car.conflict_distance + stop_threshold {
                    self.stop_at_line(car_index, dt);
                    return;
                }
            }
            
            // Case 2: Car is approaching intersection and will yield (no conflict_distance set yet)
            // Stop before entering to avoid reaching conflict point
            let is_approaching = self.is_approaching_intersection(car);
            if is_approaching && !car.is_in_intersection() {
                let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);
                // Stop when close to intersection boundary (safety margin)
                let stop_distance = 40.0; // Much larger safety margin - stop much earlier
                if distance_to_intersection <= stop_distance {
                    self.stop_at_line(car_index, dt);
                    return;
                }
            }
            
            // Case 3: Car is already inside intersection and yielding
            // Keep moving at reduced speed to clear the intersection.
            // Stopping inside causes deadlocks (blocks the car that's supposed to pass).
            // Emergency braking still protects against actual collisions.
            if car.is_in_intersection() {
                let car = &mut self.cars[car_index];
                car.speed_controller.v_target = 40.0;
                car.speed_controller.update(dt);
                return;
            }
        }
        
        // RULE 2: Check if intersection is full OR not car's turn to enter
        // If so, stop at intersection boundary (when approaching)
        let is_approaching = self.is_approaching_intersection(car);
        let intersection_full = cars_in_intersection_count >= self.intersection_capacity;
        let is_yielding = car.is_yielding; // Car is yielding = not its turn
        
        if is_approaching && (intersection_full || is_yielding) {
            // Stop at intersection boundary
            self.stop_at_line(car_index, dt);
            return;
        }
        
        // RULE 2: Check for STOPPED car ahead in same lane
        // Only stop if car ahead is actually stopped (speed < 1.0), not just moving slowly
        let mut min_distance_to_stopped_car = f32::INFINITY;
        let mut stopped_car_ahead = false;
        
        for other_car in &self.cars {
            if !other_car.active || other_car.id == car.id || other_car.has_passed_intersection {
                continue;
            }
            
            // Only check cars in the same lane
            if !self.are_cars_aligned(car, other_car) {
                continue;
            }
            
            let separation = self.calculate_car_separation(car, other_car);
            
            // Only consider cars ahead (positive separation)
            if separation > 0.0 && separation < min_distance_to_stopped_car {
                // Check if this car ahead is STOPPED (not just moving slowly)
                let other_car_speed = other_car.speed_controller.get_speed();
                if other_car_speed < 1.0 {
                    // Car ahead is stopped!
                    stopped_car_ahead = true;
                    min_distance_to_stopped_car = separation;
                }
            }
        }
        
        // Apply spacing logic
        let car = &mut self.cars[car_index];
        
        if stopped_car_ahead && min_distance_to_stopped_car <= safe_following_distance {
            // STOPPED car ahead in same lane - stop at safe distance
            car.speed_controller.v_target = 0.0;
            car.speed_controller.update(dt);
            
        } else {
            // No stopped car ahead - continue at normal speed
            // Don't stop for moving cars - they'll clear the intersection
            car.speed_controller.v_target = car.speed_controller.v_max;
            car.speed_controller.update(dt);
        }
    }
    
    // Check if approaching car can safely enter intersection
    // Returns true if car should wait (entry would cause unsolvable conflict)
    pub(crate) fn should_block_entry(&self, car_id: u32) -> bool {
        let car = match self.cars.iter().find(|c| c.id == car_id && c.active) {
            Some(c) => c,
            None => return false,
        };
        
        // Only check for cars approaching (not inside yet)
        if car.is_in_intersection() {
            return false;
        }
        
        // Check if intersection is already occupied - if so, block all entry
        let cars_in_intersection = self.cars.iter()
            .filter(|c| c.active && c.is_in_intersection())
            .count();
            
        if cars_in_intersection > 0 {
            return true; // Block entry - intersection occupied
        }
        
        // Check if car is near intersection (within 100px)
        let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);
        if distance_to_intersection > 60.0 { // Reduced from 100.0 to block cars earlier
            return false; // Too far away, don't block
        }
        
        // Simulate entry: predict if entering would cause unsolvable conflict
        // Get car's direction and projected launch speed (waiting cars accelerate quickly)
        let mut prediction_speed = car.speed_controller.get_speed();
        let near_stop_line = distance_to_intersection < 90.0;
        if near_stop_line {
            let expected_launch = car
                .speed_controller
                .v_max
                .max(car.base_speed)
                .max(80.0);
            prediction_speed = prediction_speed.max(expected_launch * 0.7);
        }
        prediction_speed = prediction_speed.max(10.0);
        let car_dir = if let Some(target) = car.path.get_current_target() {
            let dx = target.x - car.pos.0;
            let dy = target.y - car.pos.1;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 0.1 {
                (dx / dist, dy / dist)
            } else {
                return false;
            }
        } else {
            return false;
        };
        
        // Project car's position when it enters intersection (0.5 seconds ahead)
        let entry_time = distance_to_intersection / prediction_speed;    
        let entry_pos = (
            car.pos.0 + car_dir.0 * prediction_speed * entry_time,
            car.pos.1 + car_dir.1 * prediction_speed * entry_time
        );
        
        // Check for conflicts with cars already inside intersection
        for other_car in &self.cars {
            if other_car.id == car_id || !other_car.active {
                continue;
            }
            
            // Only check cars inside intersection
            if !other_car.is_in_intersection() {
                continue;
            }
            
            // Predict other car's position at entry time
            let other_speed = other_car.speed_controller.get_speed();
            let other_dir = if let Some(target) = other_car.path.get_current_target() {
                let dx = target.x - other_car.pos.0;
                let dy = target.y - other_car.pos.1;
                let dist = (dx * dx + dy * dy).sqrt();
                if dist > 0.1 {
                    (dx / dist, dy / dist)
                } else {
                    (0.0, 0.0)
                }
            } else {
                (0.0, 0.0)
            };
            
            let other_predicted_pos = (
                other_car.pos.0 + other_dir.0 * other_speed * entry_time,
                other_car.pos.1 + other_dir.1 * other_speed * entry_time
            );
            
            // Calculate distance at entry
            let dx = other_predicted_pos.0 - entry_pos.0;
            let dy = other_predicted_pos.1 - entry_pos.1;
            let distance_at_entry = (dx * dx + dy * dy).sqrt();
            
            // Check if would be too close (would cause unsolvable conflict)
            if distance_at_entry < 70.0 { // Increased from 55.0 for more safety
                // Check priorities - if other car has higher priority AND is stopped/slow, block entry
                if other_car.priority < car.priority && other_speed < 30.0 {
                   /* println!("ENTRY BLOCKED: Car {} waiting - would conflict with stopped higher-priority Car {} (dist: {:.1}px)", 
                        car_id, other_car.id, distance_at_entry);*/
                    return true;
                }
                
                // Check if other car is stopped and we can't avoid it
                if other_speed < 1.0 {
                   /* println!("ENTRY BLOCKED: Car {} waiting - Car {} is stopped in intersection (dist: {:.1}px)", 
                        car_id, other_car.id, distance_at_entry);*/
                    return true;
                }
            }
        }
        
        false // Entry is safe
    }
}

