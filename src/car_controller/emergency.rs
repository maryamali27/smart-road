use super::Carcontroller;

impl<'a> Carcontroller<'a> {
    // Detect and resolve emergency conflicts (both cars stopped/braking)
    // Returns true if emergency was resolved
    pub(crate) fn detect_and_resolve_emergency_conflicts(&mut self) -> bool {
        let mut emergency_pairs: Vec<(u32, u32)> = Vec::new();
        
        // Find pairs of cars in intersection that are both stopped/emergency braking
        for i in 0..self.cars.len() {
            if !self.cars[i].active || !self.cars[i].is_in_intersection() {
                continue;
            }
            
            let car1_stopped = self.cars[i].speed_controller.get_speed() < 5.0 || self.cars[i].emergency_brake_active;
            if !car1_stopped {
                continue;
            }
            
            for j in (i + 1)..self.cars.len() {
                if !self.cars[j].active || !self.cars[j].is_in_intersection() {
                    continue;
                }
                
                let car2_stopped = self.cars[j].speed_controller.get_speed() < 5.0 || self.cars[j].emergency_brake_active;
                if !car2_stopped {
                    continue;
                }
                
                // Check if they're close enough to be in conflict
                let dx = self.cars[j].pos.0 - self.cars[i].pos.0;
                let dy = self.cars[j].pos.1 - self.cars[i].pos.1;
                let distance = (dx * dx + dy * dy).sqrt();
                
                if distance < 100.0 {
                    // Emergency conflict detected
                    emergency_pairs.push((self.cars[i].id, self.cars[j].id));
                    println!("EMERGENCY CONFLICT: Car {} and Car {} both stopped in intersection (dist: {:.1}px)", 
                        self.cars[i].id, self.cars[j].id, distance);
                }
            }
        }
        
        if emergency_pairs.is_empty() {
            return false;
        }
        
        // Resolve each emergency pair
        for (car1_id, car2_id) in emergency_pairs {
            // Evaluate which car has clear path
            let car1_score = self.evaluate_car_for_emergency_resolution(car1_id);
            let car2_score = self.evaluate_car_for_emergency_resolution(car2_id);
            
            let selected_car_id = if car1_score > car2_score {
                car1_id
            } else {
                car2_id
            };
            
            println!("EMERGENCY RESOLUTION: Car {} selected to proceed (score: {:.1} vs {:.1})", 
                selected_car_id, car1_score.max(car2_score), car1_score.min(car2_score));
            
            // Force selected car to become priority
            self.active_priority_car = Some(selected_car_id);
            
            // Clear emergency brake and reset speeds
            if let Some(car) = self.cars.iter_mut().find(|c| c.id == selected_car_id) {
                car.emergency_brake_active = false;
                car.is_yielding = false;
                car.speed_controller.v_target = 100.0;
                car.speed_controller.v_max = 130.0; // Give it priority boost
                car.has_priority_boost = true;
                // CRITICAL: Activate emergency override to prevent re-triggering
                car.emergency_override_active = true;
                car.emergency_override_timer = 2.0; // Override for 2 seconds
               // println!("EMERGENCY RESOLUTION: Car {} resuming with priority boost (override active for 2s)", selected_car_id);
            }
            
            // Force other car to yield
            let other_car_id = if selected_car_id == car1_id { car2_id } else { car1_id };
            if let Some(car) = self.cars.iter_mut().find(|c| c.id == other_car_id) {
                car.is_yielding = true;
                car.speed_controller.v_target = 0.0;
               // println!("EMERGENCY RESOLUTION: Car {} forced to yield", other_car_id);
            }
        }
        
        true
    }
    
    // Evaluate car for emergency resolution (higher score = better candidate)
    pub(crate) fn evaluate_car_for_emergency_resolution(&self, car_id: u32) -> f32 {
        let car = match self.cars.iter().find(|c| c.id == car_id && c.active) {
            Some(c) => c,
            None => return -1.0,
        };
        
        let mut score = 0.0;
        
        // 1. Prefer cars with clear path
        if self.is_priority_path_clear(car_id) {
            score += 100.0;
        } else {
            return -1.0; // Must have clear path
        }
        
        // 2. Prefer straight paths
        let path_type = self.radar_system.determine_path_type(car);
        if path_type == crate::types::PathType::Straight {
            score += 50.0;
        }
        
        // 3. Prefer cars closer to exit
        let distance_to_exit = self.radar_system.calculate_distance_to_conflict(car.pos);
        score += (200.0 - distance_to_exit).max(0.0) * 0.5; // Closer to exit = higher score
        
        // 4. Consider priority (lower priority number = higher score)
        score += (1000.0 - car.priority as f32) * 0.1;
        
        score
    }
}

