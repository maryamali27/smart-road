use super::Carcontroller;
use crate::radar::DetectedCar;
use crate::types::{Priority, WarningState};

impl<'a> Carcontroller<'a> {
    #[allow(dead_code)]
    pub(crate) fn resolve_conflicts(&mut self, conflicts: Vec<(u32, u32)>) {
        // Reset all yielding status and warning states
        for car in &mut self.cars {
            car.is_yielding = false;
            car.conflict_distance = f32::INFINITY;
            car.warning_state = WarningState::None;
        }
        
        // If no conflicts, all cars can proceed
        if conflicts.is_empty() {
            return;
        }
        
        // Build conflict graph: find all cars involved in conflicts
        let mut cars_in_conflicts: std::collections::HashSet<u32> = std::collections::HashSet::new();
        for (car1_id, car2_id) in &conflicts {
            cars_in_conflicts.insert(*car1_id);
            cars_in_conflicts.insert(*car2_id);
        }
        
        // Find cars in intersection that are in conflicts
        let mut conflicting_cars_in_intersection: Vec<(u32, u32)> = Vec::new(); // (car_id, priority)
        for car_id in &cars_in_conflicts {
            if let Some(car) = self.cars.iter().find(|c| c.id == *car_id && c.active) {
                if car.is_in_intersection() {
                    conflicting_cars_in_intersection.push((*car_id, car.priority));
                }
            }
        }
        
        // NEW SEQUENTIAL PRIORITY RESOLUTION: For cars in intersection
        if !conflicting_cars_in_intersection.is_empty() {
            // Check if currently active car has left intersection or is no longer in conflict
            let mut active_car_still_valid = false;
            if let Some(active_id) = self.active_priority_car {
                if let Some(active_car) = self.cars.iter().find(|c| c.id == active_id && c.active) {
                    // Check if active car is still in intersection and still in conflicts
                    if active_car.is_in_intersection() && cars_in_conflicts.contains(&active_id) {
                        // Also check if active car is still in the current conflicting set
                        let still_in_current_conflicts = conflicting_cars_in_intersection.iter()
                            .any(|(id, _)| *id == active_id);
                        if still_in_current_conflicts {
                            active_car_still_valid = true;
                        }
                    }
                }
            }
            
            // If no active car or active car has left, find next highest priority car with clear path
            if !active_car_still_valid {
                let mut selected_car_id = None;
                
                // DEADLOCK RESOLUTION: If deadlock detected, use special evaluation
                if self.deadlock_detected {
                    println!("DEADLOCK RESOLUTION: Using deadlock resolution algorithm");
                    
                    // Evaluate all conflicting cars and select best candidate
                    let mut candidates: Vec<(u32, f32)> = Vec::new(); // (car_id, score)
                    
                    for (car_id, _priority) in &conflicting_cars_in_intersection {
                        let score = self.evaluate_car_for_deadlock_resolution(*car_id, &conflicting_cars_in_intersection);
                        if score > 0.0 {
                            candidates.push((*car_id, score));
                        }
                    }
                    
                    // Sort by score (highest first)
                    candidates.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
                    
                    if !candidates.is_empty() {
                        selected_car_id = Some(candidates[0].0);
                        println!("DEADLOCK RESOLUTION: Selected Car {} (score: {:.1}) - straight={}, clear_path=true, no_collision=true", 
                            candidates[0].0, 
                            candidates[0].1,
                            self.radar_system.determine_path_type(
                                self.cars.iter().find(|c| c.id == candidates[0].0).unwrap()
                            ) == crate::types::PathType::Straight
                        );
                        
                        // Reset deadlock tracking after resolution
                        self.priority_boost_flip_count = 0;
                        self.deadlock_detected = false;
                    } else {
                        println!("DEADLOCK RESOLUTION: No valid candidates found, falling back to normal priority");
                    }
                }
                
                // NORMAL PRIORITY RESOLUTION: If no deadlock or deadlock resolution found no candidate
                if selected_car_id.is_none() {
                    // Sort by priority (lower number = higher priority)
                    conflicting_cars_in_intersection.sort_by_key(|(_, priority)| *priority);
                    
                    // Find the highest priority car (lowest priority number) that has a clear path
                    for (car_id, _priority) in &conflicting_cars_in_intersection {
                        if let Some(_car) = self.cars.iter().find(|c| c.id == *car_id && c.active) {
                            // Check if car has a clear path (simple check: not blocked by other conflicting cars)
                            let has_clear_path = self.has_clear_path_to_exit(*car_id, &conflicting_cars_in_intersection);
                            if has_clear_path {
                                selected_car_id = Some(*car_id);
                                break;
                            }
                        }
                    }
                    
                    // CRITICAL FIX: If no car was selected (all are blocked), force select the highest priority car
                    // This prevents deadlock where all cars are yielding and none can proceed
                    // The priority car will still be checked for yielding cars in is_priority_path_clear
                    if selected_car_id.is_none() && !conflicting_cars_in_intersection.is_empty() {
                        // Select the highest priority car (first in sorted list)
                        selected_car_id = Some(conflicting_cars_in_intersection[0].0);
                        println!("PRIORITY FALLBACK: No clear path found, forcing selection of highest priority car {}", selected_car_id.unwrap());
                    }
                }
                
                // Set the selected car as active
                self.active_priority_car = selected_car_id;
                
                if let Some(active_id) = self.active_priority_car {
                   /* println!("PRIORITY RESOLUTION: Car {} (priority {}) selected to proceed", 
                        active_id, 
                        self.cars.iter().find(|c| c.id == active_id).map(|c| c.priority).unwrap_or(0));*/
                    
                    // Check if the priority car's path is clear and apply 30% speed boost
                    self.apply_priority_speed_boost(active_id);
                }
            }
            
            // Set yielding status: only active car proceeds, all others yield
            // BUT: Don't set cars to yielding if they were just cleared by priority clearance
            // (This prevents cleared cars from being immediately re-set to yielding)
            // First pass: Check path clear status for priority car
            let priority_path_clear = if let Some(priority_id) = self.active_priority_car {
                self.is_priority_path_clear(priority_id)
            } else {
                false
            };
            
            // Second pass: Apply yielding status and speed boost
            for (car_id, _priority) in &conflicting_cars_in_intersection {
                if let Some(car) = self.cars.iter_mut().find(|c| c.id == *car_id) {
                    if Some(*car_id) == self.active_priority_car {
                        // Active car: proceed (not yielding)
                        car.is_yielding = false;
                        car.warning_state = WarningState::None;
                        car.conflict_distance = f32::INFINITY; // CRITICAL: Clear conflict distance when becoming priority
                        
                        // Apply priority speed boost if path is clear
                        if priority_path_clear {
                            if !car.has_priority_boost {
                                car.has_priority_boost = true;
                                car.speed_controller.v_max = 130.0; // 30% boost (100 * 1.3)
                                car.speed_controller.v_target = 130.0;
                                //println!("PRIORITY BOOST: Car {} granted 30% speed boost (v_max: 130.0, path clear)", car_id);
                            }
                        } else {
                            // Path not clear - remove boost if active
                            if car.has_priority_boost {
                                car.has_priority_boost = false;
                                car.speed_controller.v_max = 100.0;
                                car.speed_controller.v_target = car.speed_controller.v_target.min(100.0);
                                //println!("PRIORITY BOOST REMOVED: Car {} lost boost (path blocked)", car_id);
                            }
                        }
                        
                    } else {
                        // Other cars: must yield
                        // CRITICAL FIX: If a car is in conflicting_cars_in_intersection, it's actively in conflict
                        // and MUST hard stop, regardless of whether it was previously cleared
                        // The gentle yield should only apply to cars that are NOT in the conflict list
                        // (i.e., they were cleared and are no longer in conflict)
                        // Since this car is in conflicting_cars_in_intersection, it's in conflict - MUST hard stop
                        car.is_yielding = true;
                        car.warning_state = WarningState::Red; // Hard stop
                    }
                }
            }
            
            // CRITICAL: Return early to prevent old conflict resolution from overriding
            return;
        }
        
        // If no conflicting cars in intersection, use old method for cars approaching
        if conflicting_cars_in_intersection.is_empty() {
            // Process each conflict for approaching cars
            for (car1_id, car2_id) in conflicts {
            if let (Some(car1), Some(car2)) = (
                self.cars.iter().find(|c| c.id == car1_id),
                self.cars.iter().find(|c| c.id == car2_id)
            ) {
                // Calculate conflict point between the two paths
                let conflict_point = self.radar_system.calculate_conflict_point(car1, car2);
                
                // Create detected cars for priority calculation
                // Calculate dynamic arrival time based on current speed and distance
                let arrival_time1 = self.calculate_arrival_time(car1);
                let arrival_time2 = self.calculate_arrival_time(car2);
                
                let detected_car1 = DetectedCar {
                    car_id: car1.id,
                    position: car1.pos,
                    velocity: self.radar_system.calculate_velocity(car1),
                    direction: self.radar_system.get_car_direction(car1),
                    entry_time: arrival_time1,
                    path_type: self.radar_system.determine_path_type(car1),
                };
                
                let detected_car2 = DetectedCar {
                    car_id: car2.id,
                    position: car2.pos,
                    velocity: self.radar_system.calculate_velocity(car2),
                    direction: self.radar_system.get_car_direction(car2),
                    entry_time: arrival_time2,
                    path_type: self.radar_system.determine_path_type(car2),
                };
                
                let (priority1, priority2) = self.radar_system.calculate_priority(&detected_car1, &detected_car2);
                
                // Safety margin: lower priority cars should stop this distance before conflict point
                let safety_margin = 80.0; // Stop 80px before conflict point
                
                // Set yielding status and warning states based on priority and distance to conflict point
                if let Some(car1) = self.cars.iter_mut().find(|c| c.id == car1_id) {
                    if priority1 == Priority::Low {
                        car1.is_yielding = true;
                        
                        // Calculate distance to conflict point (with safety margin)
                        let distance_to_conflict = if let Some(conflict_pt) = conflict_point {
                            let dist = self.radar_system.calculate_distance_to_conflict_point(car1, conflict_pt);
                            // Subtract safety margin so car stops before conflict point
                            (dist - safety_margin).max(0.0)
                        } else {
                            // Fallback: use distance to intersection boundary
                            self.radar_system.calculate_distance_to_conflict(car1.pos)
                        };
                        
                        car1.conflict_distance = distance_to_conflict;
                        
                        // Outside intersection: only gentle pre-brake (Green). Inside: allow strong slow (Red).
                        let inside = self.radar_system.is_in_intersection(car1.pos);
                        if inside {
                            if distance_to_conflict <= 100.0 {
                                car1.warning_state = WarningState::Red;
                            } else if distance_to_conflict <= 200.0 {
                                car1.warning_state = WarningState::Green;
                            }
                        } else {
                            if distance_to_conflict <= 200.0 {
                                car1.warning_state = WarningState::Green;
                            }
                        }
                    } else {
                        // High-priority car: outside intersection may gently slow if extremely close,
                        // but inside intersection it should proceed at normal speed.
                        let inside = self.radar_system.is_in_intersection(car1.pos);
                        if !inside {
                            let distance = self.radar_system.calculate_distance_to_conflict(car1.pos);
                            if distance <= 100.0 {
                                car1.warning_state = WarningState::Green;
                            }
                        } else {
                            car1.warning_state = WarningState::None;
                        }
                    }
                }
                
                if let Some(car2) = self.cars.iter_mut().find(|c| c.id == car2_id) {
                    if priority2 == Priority::Low {
                        car2.is_yielding = true;
                        
                        // Calculate distance to conflict point (with safety margin)
                        let distance_to_conflict = if let Some(conflict_pt) = conflict_point {
                            let dist = self.radar_system.calculate_distance_to_conflict_point(car2, conflict_pt);
                            // Subtract safety margin so car stops before conflict point
                            (dist - safety_margin).max(0.0)
                        } else {
                            // Fallback: use distance to intersection boundary
                            self.radar_system.calculate_distance_to_conflict(car2.pos)
                        };
                        
                        car2.conflict_distance = distance_to_conflict;
                        
                        // Outside intersection: only gentle pre-brake (Green). Inside: allow strong slow (Red).
                        let inside = self.radar_system.is_in_intersection(car2.pos);
                        if inside {
                            if distance_to_conflict <= 100.0 {
                                car2.warning_state = WarningState::Red;
                            } else if distance_to_conflict <= 200.0 {
                                car2.warning_state = WarningState::Green;
                            }
                        } else {
                            if distance_to_conflict <= 200.0 {
                                car2.warning_state = WarningState::Green;
                            }
                        }
                    } else {
                        // High-priority car: outside intersection may gently slow if extremely close,
                        // but inside intersection it should proceed at normal speed.
                        let inside = self.radar_system.is_in_intersection(car2.pos);
                        if !inside {
                            let distance = self.radar_system.calculate_distance_to_conflict(car2.pos);
                            if distance <= 100.0 {
                                car2.warning_state = WarningState::Green;
                            }
                        } else {
                            car2.warning_state = WarningState::None;
                        }
                    }
                }
            }
            }
        }
    }
    
    // Calculate estimated arrival time at intersection based on current speed and distance
    #[allow(dead_code)]
    pub(crate) fn calculate_arrival_time(&self, car: &crate::car::Car) -> f32 {
        // If car is already in intersection, use current entry time
        if car.intersection_entry_time > 0.0 {
            return car.intersection_entry_time;
        }
        
        // Calculate distance to intersection
        let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);
        
        // Get current speed
        let current_speed = car.speed_controller.get_speed();
        
        // Calculate time to reach intersection (distance / speed)
        let time_to_arrive = if current_speed > 0.1 {
            distance_to_intersection / current_speed
        } else {
            f32::INFINITY // Car is stopped, won't arrive
        };
        
        // Convert to a comparable arrival time value
        // Smaller values mean arriving sooner
        time_to_arrive
    }
}

