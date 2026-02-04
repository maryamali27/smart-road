use super::Carcontroller;
use crate::car::Car;
use crate::types::CollisionStatus;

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
                        
                        // Only count collision if this pair wasn't colliding before
                        if !self.active_collision_pairs.contains(&pair) {
                            self.cars[i].collision_count += 1;
                            self.cars[j].collision_count += 1;
                            self.total_collisions += 1;
                            self.collision_pairs.push(pair);
                            println!("New collision: Car {} and Car {}", car1_id, car2_id);
                        }
                        
                        // Track this collision for next frame
                        current_collisions.push(pair);
                    }
                    CollisionStatus::NearMiss => {
                        // Set visual states
                        self.cars[i].is_near_miss = true;
                        self.cars[j].is_near_miss = true;
                        
                        // Only count near miss if this pair wasn't in near miss before
                        if !current_near_misses.contains(&pair) {
                            self.cars[i].near_miss_count += 1;
                            self.cars[j].near_miss_count += 1;
                            self.total_near_misses += 1;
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
    }
}

