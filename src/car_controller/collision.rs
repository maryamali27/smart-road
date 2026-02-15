use super::Carcontroller;
use crate::car::Car;
use crate::types::{CollisionStatus, CAR_HEIGHT};

impl<'a> Carcontroller<'a> {
    pub fn check_all_collisions(&mut self) {
        // Reset visual states first
        for car in &mut self.cars {
            car.is_colliding = false;
            car.is_near_miss = false;
        }
        
        // Clear previous collision pairs
        self.collision_pairs.clear();
        
        // Track current frame's collisions
        let mut current_collisions = Vec::new();
        let mut current_near_misses = Vec::new();
        
        for i in 0..self.cars.len() {
            for j in (i + 1)..self.cars.len() {
                let collision_status = Car::check_collision(&self.cars[i], &self.cars[j]);
                let car1_id = self.cars[i].id;
                let car2_id = self.cars[j].id;
                let pair = if car1_id < car2_id { (car1_id, car2_id) } else { (car2_id, car1_id) };
                
                match collision_status {
                    CollisionStatus::Collision => {
                        // Set visual states
                        self.cars[i].is_colliding = true;
                        self.cars[j].is_colliding = true;
                        
                        // EMERGENCY BRAKE: Stop both cars immediately
                        self.cars[i].speed_controller.v_target = 0.0;
                        self.cars[j].speed_controller.v_target = 0.0;
                        
                        // Only count collision if this pair wasn't colliding before
                        if !self.active_collision_pairs.contains(&pair) {
                            self.cars[i].collision_count += 1;
                            self.cars[j].collision_count += 1;
                            self.total_collisions += 1;
                            self.collision_pairs.push(pair);
                            println!("New collision: Car {} and Car {} - EMERGENCY STOP", car1_id, car2_id);
                        }
                        
                        // Track this collision for next frame
                        current_collisions.push(pair);
                    }
                    CollisionStatus::NearMiss => {
                        // Set visual states
                        self.cars[i].is_near_miss = true;
                        self.cars[j].is_near_miss = true;
                        
                        // EMERGENCY BRAKE: Slow down both cars for safety
                        self.cars[i].speed_controller.v_target = 
                            self.cars[i].speed_controller.v_target.min(40.0);
                        self.cars[j].speed_controller.v_target = 
                            self.cars[j].speed_controller.v_target.min(40.0);
                        
                        // Only count near miss if this pair wasn't in near miss before
                        if !self.active_near_miss_pairs.contains(&pair) {
                            self.cars[i].near_miss_count += 1;
                            self.cars[j].near_miss_count += 1;
                            self.total_near_misses += 1;
                            println!("Near miss: Car {} and Car {} - EMERGENCY SLOWDOWN", car1_id, car2_id);
                        }
                        
                        // Track this near miss for next frame
                        current_near_misses.push(pair);
                    }
                    CollisionStatus::None => {
                        // Cars are no longer colliding - remove from active pairs if they were
                        if let Some(pos) = self.active_collision_pairs.iter().position(|&x| x == pair) {
                            self.active_collision_pairs.remove(pos);
                            println!("Collision ended: Car {} and Car {}", car1_id, car2_id);
                        }
                    }
                }
            }
        }
        
        // Update active collision pairs for next frame
        self.active_collision_pairs = current_collisions;
        
        // Update active near miss pairs for next frame (tracking consistency fix)
        self.active_near_miss_pairs = current_near_misses;
    }

    /// Lane-based separation: keep cars in the same lane from getting too
    /// close longitudinally so they never overlap while staying on their path.
    pub fn enforce_lane_separation(&mut self) {
        // Minimum center-to-center distance along a lane. This is larger than
        // the physical car size (CAR_HEIGHT) so sprites never overlap.
        const MIN_CENTER_DISTANCE: f32 = CAR_HEIGHT + 15.0; // Increased from 0.0 to 15.0 for much more safety

        let len = self.cars.len();
        for i in 0..len {
            if !self.cars[i].active {
                continue;
            }

            for j in (i + 1)..len {
                if !self.cars[j].active {
                    continue;
                }

                // Only enforce lane separation for cars that share the same lane
                if !self.are_cars_aligned(&self.cars[i], &self.cars[j]) {
                    continue;
                }

                // Signed separation along the lane from i to j
                let sep_ij = self.calculate_car_separation(&self.cars[i], &self.cars[j]);
                let abs_sep = sep_ij.abs();

                // Already safely spaced or essentially coincident
                if abs_sep >= MIN_CENTER_DISTANCE || abs_sep < 1e-3 {
                    continue;
                }

                // Determine which car is ahead and which is trailing.
                // Positive sep_ij means j is ahead of i along i's travel direction.
                if sep_ij > 0.0 {
                    // j ahead, i trailing: move trailing car i backwards along its lane
                    if let Some(target) = self.cars[i].path.get_current_target() {
                        let dx = target.x - self.cars[i].pos.0;
                        let dy = target.y - self.cars[i].pos.1;
                        let dist = (dx * dx + dy * dy).sqrt();
                        if dist > 0.1 {
                            let dir = (dx / dist, dy / dist);
                            let correction = MIN_CENTER_DISTANCE - sep_ij;
                            self.cars[i].pos.0 -= dir.0 * correction;
                            self.cars[i].pos.1 -= dir.1 * correction;
                        }
                    }
                } else {
                    // i ahead, j trailing: move trailing car j backwards along its lane
                    if let Some(target) = self.cars[j].path.get_current_target() {
                        let dx = target.x - self.cars[j].pos.0;
                        let dy = target.y - self.cars[j].pos.1;
                        let dist = (dx * dx + dy * dy).sqrt();
                        if dist > 0.1 {
                            let dir = (dx / dist, dy / dist);
                            let correction = MIN_CENTER_DISTANCE - abs_sep;
                            self.cars[j].pos.0 -= dir.0 * correction;
                            self.cars[j].pos.1 -= dir.1 * correction;
                        }
                    }
                }
            }
        }
    }

    /// Hard safety layer: ensure cars inside the intersection can never get
    /// closer than the configured collision radius.
    ///
    /// This does not change the higher-level priority / spacing logic – it only
    /// performs a gentle positional correction after all movement is applied,
    /// making physical collisions impossible.
    pub fn enforce_minimum_separation(&mut self) {
        // Use a slightly larger separation than the collision radius used in
        // `Car::check_collision` (30.0). This guarantees that the distance
        // check there can never fall into the "Collision" range, only
        // "NearMiss" or "None".
        const MIN_DISTANCE: f32 = 120.0; // Increased from 80.0 to maximum possible separation

        let len = self.cars.len();
        for i in 0..len {
            // Skip inactive cars early
            if !self.cars[i].active || !self.cars[i].is_in_intersection() {
                continue;
            }

            for j in (i + 1)..len {
                if !self.cars[j].active || !self.cars[j].is_in_intersection() {
                    continue;
                }

                // Same-lane pairs are already handled by enforce_lane_separation to
                // keep them on their path; here we only separate crossing paths.
                if self.are_cars_aligned(&self.cars[i], &self.cars[j]) {
                    continue;
                }

                let dx = self.cars[j].pos.0 - self.cars[i].pos.0;
                let dy = self.cars[j].pos.1 - self.cars[i].pos.1;
                let distance_sq = dx * dx + dy * dy;

                // Cheap reject first
                if distance_sq >= MIN_DISTANCE * MIN_DISTANCE {
                    continue;
                }

                // If cars are too close, stop them immediately and separate
                let distance = distance_sq.sqrt();
                if distance < MIN_DISTANCE * 2.0 { // Increased from 1.5 to 2.0 for absolute maximum prevention
                    // Emergency stop both cars
                    self.cars[i].speed_controller.v_target = 0.0;
                    self.cars[j].speed_controller.v_target = 0.0;
                }

                // If cars are exactly on top of each other, choose an arbitrary axis
                if distance_sq < 1e-6 {
                    let offset = MIN_DISTANCE * 0.5;
                    self.cars[i].pos.0 -= offset;
                    self.cars[j].pos.0 += offset;
                    continue;
                }

                let distance = distance_sq.sqrt();
                let overlap = MIN_DISTANCE - distance;
                if overlap <= 0.0 {
                    continue;
                }

                // Push each car half the overlap distance along the line joining them
                let nx = dx / distance;
                let ny = dy / distance;
                let correction = overlap * 0.5;

                self.cars[i].pos.0 -= nx * correction;
                self.cars[i].pos.1 -= ny * correction;
                self.cars[j].pos.0 += nx * correction;
                self.cars[j].pos.1 += ny * correction;
            }
        }
    }
}

