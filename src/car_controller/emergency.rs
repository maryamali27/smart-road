use super::Carcontroller;

impl<'a> Carcontroller<'a> {
    // Detect and resolve emergency conflicts (both cars stopped/braking)
    // Returns true if emergency was resolved
    #[allow(dead_code)]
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

        // Resolve each emergency pair
        for (car1_id, car2_id) in emergency_pairs {
            // Score by how close each car is to exiting the intersection.
            // The car closer to its exit should proceed (shorter time blocking the box).
            let car1_exit_dist = self.distance_to_exit(car1_id);
            let car2_exit_dist = self.distance_to_exit(car2_id);

            // Also check if one car is directly blocking the other
            let car1_blocks_car2 = self.is_car_blocking(car1_id, car2_id);
            let car2_blocks_car1 = self.is_car_blocking(car2_id, car1_id);

            let selected_car_id = if car1_blocks_car2 && !car2_blocks_car1 {
                // Car1 blocks Car2's path but Car2 doesn't block Car1 → Car1 goes first
                car1_id
            } else if car2_blocks_car1 && !car1_blocks_car2 {
                // Car2 blocks Car1's path but Car1 doesn't block Car2 → Car2 goes first
                car2_id
            } else {
                // Neither blocks the other, or mutual blocking → pick the one closer to exit
                if car1_exit_dist < car2_exit_dist { car1_id } else { car2_id }
            };

            println!("EMERGENCY RESOLUTION: Car {} selected (exit_dist: {:.0} vs {:.0}, blocks: {}|{})",
                selected_car_id, car1_exit_dist, car2_exit_dist, car1_blocks_car2, car2_blocks_car1);

            // Elevate this car to active priority so conflict logic keeps yielding to it
            self.active_priority_car = Some(selected_car_id);
            self.apply_priority_speed_boost(selected_car_id);

            // Clear emergency brake and let selected car proceed
            if let Some(car) = self.cars.iter_mut().find(|c| c.id == selected_car_id) {
                car.emergency_brake_active = false;
                car.is_yielding = false;
                car.speed_controller.v_target = 100.0;
                car.speed_controller.v_max = 130.0;
                car.has_priority_boost = true;
                car.emergency_override_active = true;
                car.emergency_override_timer = 3.0;
            }

            // The other car yields but keeps moving to clear the intersection.
            let other_car_id = if selected_car_id == car1_id { car2_id } else { car1_id };
            let mutual_block = car1_blocks_car2 && car2_blocks_car1;
            if let Some(car) = self.cars.iter_mut().find(|c| c.id == other_car_id) {
                car.emergency_brake_active = false;
                car.has_priority_boost = false;

                if mutual_block {
                    // Mutual blocking: both cars' paths go through each other.
                    // The yielding car ALSO needs override so its emergency braking
                    // doesn't re-stop it when the selected car approaches.
                    // Both move on their crossing paths — selected fast, other slow.
                    car.is_yielding = false;
                    car.emergency_override_active = true;
                    car.emergency_override_timer = 2.0;
                    car.speed_controller.v_target = 50.0;
                } else {
                    // One-way block: yielding car is not in selected car's path.
                    // Just yield at reduced speed.
                    car.is_yielding = true;
                    car.speed_controller.v_target = 40.0;
                }
            }
        }

        true
    }

    /// How far is this car from exiting the intersection (lower = closer to exit = better candidate)
    #[allow(dead_code)]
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
    #[allow(dead_code)]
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
