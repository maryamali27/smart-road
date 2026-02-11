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

            // Skip cars already being resolved (override active) to prevent re-detection loop
            if self.cars[i].emergency_override_active {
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

                if self.cars[j].emergency_override_active {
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

        // Track which car gets override this frame (only ONE allowed)
        let mut override_car_this_frame: Option<u32> = None;

        // Resolve each emergency pair
        for (car1_id, car2_id) in emergency_pairs {
            // Score by how close each car is to exiting the intersection.
            let car1_exit_dist = self.distance_to_exit(car1_id);
            let car2_exit_dist = self.distance_to_exit(car2_id);

            // Check if one car blocks the other's path
            let car1_blocks_car2 = self.is_car_blocking(car1_id, car2_id);
            let car2_blocks_car1 = self.is_car_blocking(car2_id, car1_id);

            // CRITICAL FIX: If one car blocks the other but not vice versa, 
            // the BLOCKING car must proceed first (the blocked car can't move without collision)
            // 
            // Priority order:
            // 1. If only one car blocks the other, the blocker MUST go first
            // 2. If both block each other, pick by exit distance
            // 3. If neither blocks, pick by exit distance
            let selected_car_id = if car1_blocks_car2 && !car2_blocks_car1 {
                // Car1 is ahead blocking Car2's path - Car1 should proceed first
                car1_id
            } else if car2_blocks_car1 && !car1_blocks_car2 {
                // Car2 is ahead blocking Car1's path - Car2 should proceed first
                car2_id
            } else {
                // Both block each other OR neither blocks - use exit distance as tiebreaker
                if car1_exit_dist < car2_exit_dist { car1_id } else { car2_id }
            };
            
            let other_car_id = if selected_car_id == car1_id { car2_id } else { car1_id };

            // Does the selected car block the other car's path?
            let selected_blocks_other = if selected_car_id == car1_id { car1_blocks_car2 } else { car2_blocks_car1 };
            // Does the other car block the selected car's path?
            let other_blocks_selected = if selected_car_id == car1_id { car2_blocks_car1 } else { car1_blocks_car2 };

            // CRITICAL: Check if another car already got override this frame
            // If so, check for conflict between them
            if let Some(existing_override_id) = override_car_this_frame {
                // Check if selected_car conflicts with existing override car
                let conflicts_with_existing = self.cars_in_conflict(selected_car_id, existing_override_id);
                
                if conflicts_with_existing {
                    // Two potential override cars conflict - only one can have override
                    // Keep the existing one (first come first served within frame)
                    // Make selected_car yield instead
                    println!("EMERGENCY CONFLICT OVERRIDE: Car {} conflicts with existing override Car {} - yielding",
                        selected_car_id, existing_override_id);
                    
                    if let Some(car) = self.cars.iter_mut().find(|c| c.id == selected_car_id) {
                        car.is_yielding = true;
                        car.emergency_brake_active = false;
                        car.emergency_override_active = false;
                        car.speed_controller.v_target = 0.0;
                        car.forced_yield_timer = 2.0;
                    }
                    
                    // Also make the other car yield
                    if let Some(car) = self.cars.iter_mut().find(|c| c.id == other_car_id) {
                        car.is_yielding = true;
                        car.emergency_brake_active = false;
                        car.emergency_override_active = false;
                        car.speed_controller.v_target = 0.0;
                        car.forced_yield_timer = 2.0;
                    }
                    
                    continue; // Skip normal resolution for this pair
                }
            }

            println!("EMERGENCY RESOLUTION: Car {} selected (exit_dist: {:.0} vs {:.0}, selected_blocks: {}, other_blocks: {})",
                selected_car_id,
                if selected_car_id == car1_id { car1_exit_dist } else { car2_exit_dist },
                if selected_car_id == car1_id { car2_exit_dist } else { car1_exit_dist },
                selected_blocks_other,
                other_blocks_selected);

            // Elevate selected car to active priority
            self.active_priority_car = Some(selected_car_id);
            self.apply_priority_speed_boost(selected_car_id);

            // Selected car: full speed override
            if let Some(car) = self.cars.iter_mut().find(|c| c.id == selected_car_id) {
                car.emergency_brake_active = false;
                car.is_yielding = false;
                car.speed_controller.v_target = 100.0;
                car.speed_controller.v_max = 130.0;
                car.has_priority_boost = true;
                car.emergency_override_active = true;
                car.emergency_override_timer = 3.0;
            }
            
            // Track this car as having override this frame
            override_car_this_frame = Some(selected_car_id);

            // Other car: behavior depends on who blocks whom
            if let Some(car) = self.cars.iter_mut().find(|c| c.id == other_car_id) {
                car.has_priority_boost = false;

                if other_blocks_selected {
                    // CRITICAL: Other car is in selected car's path.
                    // The other car must STOP COMPLETELY - do NOT give it override.
                    // Selected car should also brake (handled by emergency brake logic).
                    // This is a deadlock - both cars block each other.
                    // Make the other car yield and STOP to let selected car find a way.
                    car.is_yielding = true;
                    car.emergency_brake_active = false;
                    car.emergency_override_active = false; // NO override - must stay stopped
                    car.speed_controller.v_target = 0.0; // FULL STOP
                    car.forced_yield_timer = 2.0; // Hold yield for 2 seconds
                    println!("EMERGENCY STOP: Car {} must stop (blocks selected Car {})", 
                        other_car_id, selected_car_id);
                } else {
                    // Other car is NOT in selected car's path — just yield at reduced speed
                    car.is_yielding = true;
                    car.emergency_brake_active = false;
                    car.emergency_override_active = false;
                    car.speed_controller.v_target = 40.0;
                }
            }
        }

        true
    }

    /// Check if two cars are in conflict (close and in each other's paths)
    fn cars_in_conflict(&self, car1_id: u32, car2_id: u32) -> bool {
        let car1 = match self.cars.iter().find(|c| c.id == car1_id && c.active) {
            Some(c) => c,
            None => return false,
        };
        let car2 = match self.cars.iter().find(|c| c.id == car2_id && c.active) {
            Some(c) => c,
            None => return false,
        };
        
        let dx = car2.pos.0 - car1.pos.0;
        let dy = car2.pos.1 - car1.pos.1;
        let distance = (dx * dx + dy * dy).sqrt();
        
        // If they're close enough, consider them in conflict
        if distance < 80.0 {
            // Check if either blocks the other's path
            let car1_blocks_car2 = self.is_car_blocking(car1_id, car2_id);
            let car2_blocks_car1 = self.is_car_blocking(car2_id, car1_id);
            
            return car1_blocks_car2 || car2_blocks_car1;
        }
        
        false
    }

    /// How far is this car from exiting the intersection (lower = closer to exit = better candidate)
    fn distance_to_exit(&self, car_id: u32) -> f32 {
        let car = match self.cars.iter().find(|c| c.id == car_id && c.active) {
            Some(c) => c,
            None => return f32::INFINITY,
        };

        // Use the car's next waypoint to estimate remaining path inside intersection
        if let Some(target) = car.path.get_current_target() {
            let dx = target.x - car.pos.0;
            let dy = target.y - car.pos.1;
            (dx * dx + dy * dy).sqrt()
        } else {
            f32::INFINITY
        }
    }

    /// Check if `blocker` is in `blocked`'s forward path (blocker would need to move first)
    fn is_car_blocking(&self, blocker_id: u32, blocked_id: u32) -> bool {
        let blocker = match self.cars.iter().find(|c| c.id == blocker_id && c.active) {
            Some(c) => c,
            None => return false,
        };
        let blocked = match self.cars.iter().find(|c| c.id == blocked_id && c.active) {
            Some(c) => c,
            None => return false,
        };

        // Get blocked car's forward direction
        let dir = if let Some(target) = blocked.path.get_current_target() {
            let dx = target.x - blocked.pos.0;
            let dy = target.y - blocked.pos.1;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 0.1 { (dx / dist, dy / dist) } else { return false; }
        } else {
            return false;
        };

        // Vector from blocked to blocker
        let dx = blocker.pos.0 - blocked.pos.0;
        let dy = blocker.pos.1 - blocked.pos.1;
        let distance = (dx * dx + dy * dy).sqrt();
        if distance < 0.1 || distance > 80.0 { return false; }

        let to_blocker = (dx / distance, dy / distance);
        let dot = dir.0 * to_blocker.0 + dir.1 * to_blocker.1;

        // Blocker is in front (dot > 0.4 ≈ within 66°) and close
        dot > 0.4
    }

}
