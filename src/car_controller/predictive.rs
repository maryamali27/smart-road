use super::Carcontroller;



impl<'a> Carcontroller<'a> {

    // Predict conflicts for a car inside intersection within prediction_time seconds

    // Returns: Vec<(other_car_id, time_to_conflict, conflict_distance)>

    #[allow(dead_code)]
    pub(crate) fn predict_conflicts_for_car(&self, car_id: u32, prediction_time: f32) -> Vec<(u32, f32, f32)> {

        let car = match self.cars.iter().find(|c| c.id == car_id && c.active) {

            Some(c) => c,

            None => return Vec::new(),

        };

        

        // Predict for cars inside intersection OR very close to entering (within 50px)

        let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);

        let is_near_entry = distance_to_intersection < 50.0 && !car.is_in_intersection();

        

        if !car.is_in_intersection() && !is_near_entry {

            return Vec::new();

        }

        

        let mut predicted_conflicts = Vec::new();

        

        // Get car's current velocity and position

        let car_speed = car.speed_controller.get_speed();

        let car_dir = if let Some(target) = car.path.get_current_target() {

            let dx = target.x - car.pos.0;

            let dy = target.y - car.pos.1;

            let dist = (dx * dx + dy * dy).sqrt();

            if dist > 0.1 {

                (dx / dist, dy / dist)

            } else {

                (0.0, 0.0)

            }

        } else {

            return Vec::new();

        };

        

        // Predict car's position after prediction_time

        let predicted_pos = (

            car.pos.0 + car_dir.0 * car_speed * prediction_time,

            car.pos.1 + car_dir.1 * car_speed * prediction_time

        );

        

        // Check against all other cars

        for other_car in &self.cars {

            if other_car.id == car_id || !other_car.active {

                continue;

            }

            

            // Only check cars inside or approaching intersection

            let other_in_intersection = other_car.is_in_intersection();

            let other_near_intersection = self.radar_system.calculate_distance_to_conflict(other_car.pos) < 200.0;

            

            if !other_in_intersection && !other_near_intersection {

                continue;

            }

            

            // Get other car's velocity and predict its position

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

                continue;

            };

            

            let other_predicted_pos = (

                other_car.pos.0 + other_dir.0 * other_speed * prediction_time,

                other_car.pos.1 + other_dir.1 * other_speed * prediction_time

            );

            

            // Calculate distance between predicted positions

            let dx = other_predicted_pos.0 - predicted_pos.0;

            let dy = other_predicted_pos.1 - predicted_pos.1;

            let predicted_distance = (dx * dx + dy * dy).sqrt();

            

            // If predicted distance is within collision threshold (40px for collision zone)

            if predicted_distance < 40.0 {

                // Calculate time to conflict (when they'll be closest)

                let current_distance = ((other_car.pos.0 - car.pos.0).powi(2) + (other_car.pos.1 - car.pos.1).powi(2)).sqrt();

                let relative_speed = car_speed + other_speed; // Approaching speed

                let time_to_conflict = if relative_speed > 0.1 {

                    current_distance / relative_speed

                } else {

                    prediction_time

                };

                

                // Only add if within prediction window

                if time_to_conflict <= prediction_time {

                    predicted_conflicts.push((other_car.id, time_to_conflict, predicted_distance));

                }

            }

        }

        

        // Sort by closest distance (priority to most urgent conflict)

        predicted_conflicts.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal));

        

        predicted_conflicts

    }

    

    // Apply predictive speed adjustments for cars inside intersection

    // Returns true if any adjustments were made

    #[allow(dead_code)]
    pub(crate) fn apply_predictive_speed_adjustments(&mut self, dt: f32) -> bool {

        let prediction_time = 3.0; // 3 seconds ahead

        let max_recursion = 3; // Limit recursive conflict resolution

        

        self.apply_predictive_speed_adjustments_recursive(dt, prediction_time, 0, max_recursion)

    }

    

    #[allow(dead_code)]
    fn apply_predictive_speed_adjustments_recursive(&mut self, dt: f32, prediction_time: f32, depth: u32, max_depth: u32) -> bool {

        if depth >= max_depth {

            return false;

        }

        

        let mut adjustments_made = false;

        let mut cars_to_adjust: Vec<(u32, f32, bool)> = Vec::new(); // (car_id, target_speed, is_speedup)

        

        // First pass: identify all cars inside intersection that need adjustment

        let car_ids: Vec<u32> = self.cars.iter()

            .filter(|c| c.active && c.is_in_intersection())

            .map(|c| c.id)

            .collect();

        

        for car_id in &car_ids {

            let predicted_conflicts = self.predict_conflicts_for_car(*car_id, prediction_time);

            

            if predicted_conflicts.is_empty() {

                // No conflicts - reset to normal speed if had adjustment

                if let Some(car) = self.cars.iter().find(|c| c.id == *car_id) {

                    if car.has_predictive_adjustment {

                        cars_to_adjust.push((*car_id, 100.0, false)); // Reset to normal

                    }

                }

                continue;

            }

            

            // Get the most urgent conflict (closest distance)

            let (other_car_id, _time_to_conflict, _conflict_distance) = predicted_conflicts[0];

            

            // Determine priority between cars

            let car = self.cars.iter().find(|c| c.id == *car_id).unwrap();

            let other_car = self.cars.iter().find(|c| c.id == other_car_id).unwrap();

            

            // Use existing priority system

            let car_priority = car.priority;

            let other_priority = other_car.priority;

            

            // Higher priority (lower number) speeds up, lower priority slows down

            if car_priority < other_priority {

                // This car has higher priority - speed up

                let current_speed = car.speed_controller.get_speed();

                let target_speed = 130.0_f32.min(current_speed + 30.0); // Speed up but cap at 130

                

                // Check if other car is stopped

                if other_car.speed_controller.get_speed() < 1.0 {

                    // Other car stopped - trigger emergency brake if we can't resolve

                    if target_speed <= current_speed {

                        // Can't speed up enough - emergency brake

                        cars_to_adjust.push((*car_id, 0.0, false));

                    } else {

                        cars_to_adjust.push((*car_id, target_speed, true));

                    }

                } else {

                    cars_to_adjust.push((*car_id, target_speed, true));

                }

            } else if car_priority > other_priority {

                // This car has lower priority - slow down

                let current_speed = car.speed_controller.get_speed();

                let target_speed = 0.0_f32.max(current_speed - 30.0); // Slow down but not below 0

                cars_to_adjust.push((*car_id, target_speed, false));

            }

        }

        

        // Second pass: apply adjustments

        for (car_id, target_speed, _is_speedup) in &cars_to_adjust {

            if let Some(car) = self.cars.iter_mut().find(|c| c.id == *car_id) {

                // Skip if car has priority boost (priority boost overrides predictive adjustment)

                if car.has_priority_boost {

                    continue;

                }

                

                let current_speed = car.speed_controller.get_speed();

                

                // Save original speed if first time adjusting

                if !car.has_predictive_adjustment {

                    car.original_speed_before_prediction = current_speed;

                    car.has_predictive_adjustment = true;

                }

                

                car.predictive_target_speed = *target_speed;

                

                // Gradually adjust speed using max_accel

                let speed_diff = target_speed - current_speed;

                let max_accel = car.dynamic_window.max_accel;

                let speed_change = speed_diff.signum() * max_accel * dt;

                

                let new_speed = if speed_diff.abs() < speed_change.abs() {

                    *target_speed

                } else {

                    current_speed + speed_change

                };

                

                car.speed_controller.v_target = new_speed;

                

               /* if *is_speedup {

                    println!("PREDICTIVE ADJUSTMENT: Car {} speeding up to {:.1} (target: {:.1}) to avoid conflict", car_id, new_speed, target_speed);

                } else if *target_speed > 0.0 {

                    println!("PREDICTIVE ADJUSTMENT: Car {} slowing down to {:.1} (target: {:.1}) to avoid conflict", car_id, new_speed, target_speed);

                } else {

                    println!("PREDICTIVE ADJUSTMENT: Car {} emergency brake (unsolvable conflict)", car_id);

                }*/

                

                adjustments_made = true;

            }

        }

        

        // Third pass: recalculate conflicts and recurse if needed

        if adjustments_made {

            // Recursively check for new conflicts

            let new_adjustments = self.apply_predictive_speed_adjustments_recursive(dt, prediction_time, depth + 1, max_depth);

            adjustments_made = adjustments_made || new_adjustments;

        }

        

        adjustments_made

    }

}



