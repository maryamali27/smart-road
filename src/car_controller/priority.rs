use super::Carcontroller;

impl<'a> Carcontroller<'a> {
    // Check if the priority car's path is clear (no slow/stopped cars ahead)
    #[allow(dead_code)]
    pub(crate) fn is_priority_path_clear(&self, priority_car_id: u32) -> bool {
        let priority_car = match self.cars.iter().find(|c| c.id == priority_car_id) {
            Some(car) => car,
            None => return false,
        };
        
        // Check if priority car has emergency override (more lenient path check)
        let has_override = priority_car.emergency_override_active;
        
        // Get priority car's direction first (needed for path checks)
        let priority_dir = if let Some(target) = priority_car.path.get_current_target() {
            let dx = target.x - priority_car.pos.0;
            let dy = target.y - priority_car.pos.1;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 0.1 {
                (dx / dist, dy / dist)
            } else {
                return true; // At target, path is clear
            }
        } else {
            return true; // No target, path is clear
        };
        
        // CRITICAL FIX: Check if there are yielding cars in the intersection that are actually
        // in the priority car's path (not just nearby on crossing paths)
        // This prevents priority car from moving when yielding cars are in collision path
        for other_car in &self.cars {
            if other_car.id == priority_car_id || !other_car.active {
                continue;
            }
            
            // Only check cars that are in intersection and yielding
            let is_effectively_yielding = other_car.is_yielding || other_car.forced_yield_timer > 0.0;
            if !other_car.is_in_intersection() || !is_effectively_yielding {
                continue;
            }
            
            // Calculate distance to yielding car
            let dx = other_car.pos.0 - priority_car.pos.0;
            let dy = other_car.pos.1 - priority_car.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            // Only block if yielding car is VERY close (within 35px collision risk) AND directly ahead
            if distance < 35.0 {
                let to_yielding = (dx / distance, dy / distance);
                let dot = priority_dir.0 * to_yielding.0 + priority_dir.1 * to_yielding.1;

                // Only block if yielding car is directly in front (dot > 0.7 ≈ 45°)
                // Wider angles mean the yielding car is off to the side and won't collide
                if dot > 0.7 {
                    return false; // Yielding car directly ahead and very close
                }
            }
        }
        
        // Check all other cars to see if any are blocking the path
        for other_car in &self.cars {
            if other_car.id == priority_car_id || !other_car.active {
                continue;
            }
            
            // Calculate distance and direction to other car
            let dx = other_car.pos.0 - priority_car.pos.0;
            let dy = other_car.pos.1 - priority_car.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            if distance < 0.1 {
                continue; // Same position
            }
            
            // Check if other car is ahead in the priority car's path
            let to_other = (dx / distance, dy / distance);
            let dot = priority_dir.0 * to_other.0 + priority_dir.1 * to_other.1;
            
            // CRITICAL FIX: Use stricter angle check if car has emergency override
            // With override: only block if car is DIRECTLY in front (dot > 0.8, ~36 degrees)
            // Without override: normal check (dot > 0.5, ~60 degrees)
            // This allows cars with override to proceed straight even if cars are on the side
            let angle_threshold = if has_override { 0.8 } else { 0.5 };
            let distance_threshold = if has_override { 80.0 } else { 150.0 };
            
            // If other car is ahead and close
            if dot > angle_threshold && distance < distance_threshold {
                // If the blocking car is in the same lane and already ahead, allow the priority car to follow
                // when it has an override (prevents repeated path-check logging for same-lane queues).
                let same_lane_ahead = has_override
                    && self.are_cars_aligned(priority_car, other_car)
                    && self.calculate_car_separation(priority_car, other_car) > 15.0;
                if same_lane_ahead {
                    continue;
                }

                // CRITICAL FIX: Don't block priority car if the other car is yielding
                // Yielding cars are stopped/slow because they're yielding TO the priority car
                // They should not block the priority car's path
                let other_is_effectively_yielding = other_car.is_yielding || other_car.forced_yield_timer > 0.0;
                if other_is_effectively_yielding {
                    continue; // Skip yielding cars - they won't block priority car
                }
                
                // Check if other car is slow or stopped (only for non-yielding cars)
                let other_speed = other_car.speed_controller.get_speed();
                if other_speed < 50.0 { // Car moving slower than 50% of normal speed
                    if has_override {
                        println!("PATH CHECK: Car {} with override blocked by Car {} (dot: {:.2}, dist: {:.1}px, speed: {:.1})", 
                            priority_car_id, other_car.id, dot, distance, other_speed);
                    }
                    return false; // Path is blocked by slow/stopped car
                }
            }
        }
        
        true // Path is clear
    }
    
    // Evaluate a car for deadlock resolution priority
    // Returns a score: higher = better candidate (straight + no collision + clear path)
    #[allow(dead_code)]
    pub(crate) fn evaluate_car_for_deadlock_resolution(&self, car_id: u32, conflicting_cars: &[(u32, u32)]) -> f32 {
        let car = match self.cars.iter().find(|c| c.id == car_id && c.active) {
            Some(c) => c,
            None => return -1.0, // Invalid car
        };
        
        let mut score = 0.0;
        
        // 1. Prefer straight paths (PathType::Straight)
        let path_type = self.radar_system.determine_path_type(car);
        if path_type == crate::types::PathType::Straight {
            score += 100.0; // Big bonus for going straight
        }
        
        // 2. Check if path is clear (won't hit cars)
        if self.is_priority_path_clear(car_id) {
            score += 50.0; // Bonus for clear path
        } else {
            return -1.0; // Must have clear path
        }
        
        // 3. Check if car won't collide with other conflicting cars
        let mut will_collide = false;
        for (other_id, _) in conflicting_cars {
            if *other_id == car_id {
                continue;
            }
            if let Some(other_car) = self.cars.iter().find(|c| c.id == *other_id && c.active) {
                // Simple collision check: if cars are very close and moving towards each other
                let dx = other_car.pos.0 - car.pos.0;
                let dy = other_car.pos.1 - car.pos.1;
                let distance = (dx * dx + dy * dy).sqrt();
                
                if distance < 80.0 { // Within collision risk distance
                    // Check if they're moving towards each other
                    let car_dir = if let Some(target) = car.path.get_current_target() {
                        let dx_car = target.x - car.pos.0;
                        let dy_car = target.y - car.pos.1;
                        let dist_car = (dx_car * dx_car + dy_car * dy_car).sqrt();
                        if dist_car > 0.1 {
                            (dx_car / dist_car, dy_car / dist_car)
                        } else {
                            (0.0, 0.0)
                        }
                    } else {
                        (0.0, 0.0)
                    };
                    
                    let to_other = if distance > 0.1 {
                        (dx / distance, dy / distance)
                    } else {
                        (0.0, 0.0)
                    };
                    
                    let dot = car_dir.0 * to_other.0 + car_dir.1 * to_other.1;
                    if dot > 0.3 { // Moving towards each other
                        will_collide = true;
                        break;
                    }
                }
            }
        }
        
        if will_collide {
            return -1.0; // Will collide, not a good candidate
        }
        
        // 4. Prefer cars that are already moving (not completely stopped)
        let speed = car.speed_controller.get_speed();
        score += speed * 0.5; // Small bonus for speed
        
        score
    }
    
    // Apply priority speed boost to the active priority car
    #[allow(dead_code)]
    pub(crate) fn apply_priority_speed_boost(&mut self, priority_car_id: u32) {
        // First check if car is in intersection (without mutable borrow)
        let is_in_intersection = self.cars.iter()
            .find(|c| c.id == priority_car_id)
            .map(|c| c.is_in_intersection())
            .unwrap_or(false);
        
        if !is_in_intersection {
            return;
        }
        
        // Check if path is clear
        let path_clear = self.is_priority_path_clear(priority_car_id);
        
        // Now apply boost with mutable borrow
        if let Some(car) = self.cars.iter_mut().find(|c| c.id == priority_car_id) {
            let had_boost_before = car.has_priority_boost;
            
            if path_clear {
                if !car.has_priority_boost {
                    car.has_priority_boost = true;
                    car.speed_controller.v_max = 130.0; // 30% boost (100 * 1.3)
                    car.speed_controller.v_target = 130.0;
                  //  println!("PRIORITY BOOST: Car {} granted 30% speed boost (v_max: 130.0, path clear)", priority_car_id);
                    
                    // Track deadlock: if same car lost boost and gained it again
                    if self.last_priority_car == Some(priority_car_id) && !had_boost_before {
                        self.priority_boost_flip_count += 1;
                    } else {
                        self.priority_boost_flip_count = 0; // Reset if different car
                    }
                }
            } else {
                // Path not clear - remove boost if active
                if car.has_priority_boost {
                    car.has_priority_boost = false;
                    car.speed_controller.v_max = 100.0;
                    car.speed_controller.v_target = car.speed_controller.v_target.min(100.0);
                   // println!("PRIORITY BOOST REMOVED: Car {} lost boost (path blocked)", priority_car_id);
                    
                    // Track deadlock: if same car gained boost and lost it again
                    if self.last_priority_car == Some(priority_car_id) && had_boost_before {
                        self.priority_boost_flip_count += 1;
                    } else {
                        self.priority_boost_flip_count = 0; // Reset if different car
                    }
                }
            }
            
            // Update last priority car
            self.last_priority_car = Some(priority_car_id);
            
            // Detect deadlock: if same car has flipped boost 3+ times
            if self.priority_boost_flip_count >= 3 {
                self.deadlock_detected = true;
                println!("DEADLOCK DETECTED: Car {} has flipped boost {} times", priority_car_id, self.priority_boost_flip_count);
            } else if self.priority_boost_flip_count == 0 {
                // Reset deadlock flag when no flips
                self.deadlock_detected = false;
            }
        }
    }
}

