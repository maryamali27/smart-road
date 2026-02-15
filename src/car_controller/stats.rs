use super::Carcontroller;

impl<'a> Carcontroller<'a> {
    pub fn get_stats(&self) -> (u32, u32, usize, u32) {
        let active_cars = self.cars.len();
        let total_cars_passed = self.total_cars_passed;
        (self.total_collisions, self.total_near_misses, active_cars, total_cars_passed)
    }
    
    // Update speed statistics
    pub fn update_speed_stats(&mut self) {
        // Reset stats every 5 seconds to show current conditions
        const RESET_INTERVAL: f32 = 5.0;
        if self.game_time - self.last_stats_reset >= RESET_INTERVAL {
            // Only reset if we have recorded some data before
            if self.speed_sample_count > 0 {
                self.reset_speed_stats();
                self.last_stats_reset = self.game_time;
            }
        }

        // Track current frame speeds
        let mut current_frame_min = f32::INFINITY;
        let mut current_frame_max: f32 = 0.0;
        let mut current_frame_sum = 0.0;
        let mut current_frame_count = 0;

        // Collect current frame data
        for car in &self.cars {
            if car.active {
                let speed = car.speed_controller.get_speed();

                // Only count moving cars for minimum speed (exclude stopped cars)
                if speed > 1.0 {
                    current_frame_min = current_frame_min.min(speed);
                }

                current_frame_max = current_frame_max.max(speed);
                current_frame_sum += speed;
                current_frame_count += 1;
            }
        }

        // Update all-time extremes (never reset these - track for entire simulation)
        if current_frame_count > 0 {
            // Only update min speed if we found moving cars this frame
            if current_frame_min != f32::INFINITY {
                self.min_speed = self.min_speed.min(current_frame_min);
            }
            // Always update max speed
            self.max_speed = self.max_speed.max(current_frame_max);
        }

        // Update running totals for average
        self.total_speed_sum += current_frame_sum;
        self.speed_sample_count += current_frame_count;

        // Update last recorded average speed for persistence (use current frame average)
        if current_frame_count > 0 {
            self.last_avg_speed = current_frame_sum / current_frame_count as f32;
        }
    }
    
    // Get current speed statistics
    pub fn get_speed_stats(&self) -> (f32, f32, f32) {
        let avg_speed = if self.speed_sample_count > 0 {
            self.total_speed_sum / self.speed_sample_count as f32
        } else {
            // Return last recorded average if no new samples
            self.last_avg_speed
        };
        
        let min_speed = if self.min_speed == f32::INFINITY {
            0.0
        } else {
            self.min_speed
        };
        
        (min_speed, self.max_speed, avg_speed)
    }
    
    // Reset crossing time statistics
    pub fn reset_crossing_time_stats(&mut self) {
        // Don't reset min/max values - they should persist to show last recorded data
        // self.min_crossing_time = f32::INFINITY;
        // self.max_crossing_time = 0.0;
    }
    
    // Get recent crossing time statistics (for real-time display)
    pub fn get_recent_crossing_time_stats(&self) -> (f32, f32) {
        let min_time = if self.min_crossing_time == f32::INFINITY {
            // Return last recorded min if no new crossings
            self.last_min_crossing_time
        } else {
            self.min_crossing_time
        };
        
        let max_time = if self.max_crossing_time == 0.0 {
            // Return last recorded max if no new crossings
            self.last_max_crossing_time
        } else {
            self.max_crossing_time
        };
        
        (min_time, max_time)
    }
    
    // Reset speed statistics
    pub fn reset_speed_stats(&mut self) {
        // Only reset running totals, keep min/max values to show last recorded data
        self.total_speed_sum = 0.0;
        self.speed_sample_count = 0;
        // Don't reset min_speed and max_speed - they should persist to show last recorded values
    }
    
    // Get current frame speed statistics (for real-time display)
    pub fn get_current_frame_speed_stats(&self) -> (f32, f32, f32) {
        let mut current_frame_min = f32::INFINITY;
        let mut current_frame_max: f32 = 0.0;
        let mut current_frame_sum = 0.0;
        let mut current_frame_count = 0;

        for car in &self.cars {
            if car.active {
                let speed = car.speed_controller.get_speed();

                // Only count moving cars for minimum speed (exclude stopped cars)
                if speed > 1.0 {
                    current_frame_min = current_frame_min.min(speed);
                }

                current_frame_max = current_frame_max.max(speed);
                current_frame_sum += speed;
                current_frame_count += 1;
            }
        }

        let avg_speed = if current_frame_count > 0 {
            current_frame_sum / current_frame_count as f32
        } else {
            // Return last recorded average if no active cars
            self.last_avg_speed
        };

        // Use all-time min/max from the controller (shows best values from entire simulation)
        let min_speed = if self.min_speed == f32::INFINITY {
            0.0
        } else {
            self.min_speed
        };

        let max_speed = self.max_speed;

        (min_speed, max_speed, avg_speed)
    }
    
    // Update crossing time statistics
    pub fn update_crossing_time_stats(&mut self) {
        // Reset crossing time stats every 10 seconds to show current conditions
        const RESET_INTERVAL: f32 = 10.0;
        if self.game_time - self.last_crossing_stats_reset >= RESET_INTERVAL {
            // Only reset if we have recorded some crossing times before
            if self.min_crossing_time != f32::INFINITY {
                self.reset_crossing_time_stats();
                self.last_crossing_stats_reset = self.game_time;
            }
        }
        
        // First pass: check for cars entering intersection and mark passed cars
        let mut cars_to_update = Vec::new();
        
        for (idx, car) in self.cars.iter_mut().enumerate() {
            // Check if car just entered intersection
            if car.active && car.is_in_intersection() && car.intersection_entry_time == 0.0 {
                car.intersection_entry_time = self.game_time;
            }
            
            // Check if car has passed through intersection (inline logic to avoid borrowing issues)
            if car.active && !car.has_passed_intersection && car.intersection_entry_time > 0.0 {
                // Define intersection boundaries (same as used in is_in_intersection)
                let intersection_min_x = 260.0;
                let intersection_max_x = 540.0;
                let intersection_min_y = 288.0;
                let intersection_max_y = 560.0;
                
                // Check if car is beyond intersection in any direction
                let beyond_x = car.pos.0 < intersection_min_x - 50.0 || car.pos.0 > intersection_max_x + 50.0;
                let beyond_y = car.pos.1 < intersection_min_y - 50.0 || car.pos.1 > intersection_max_y + 50.0;
                
                if beyond_x || beyond_y {
                    cars_to_update.push(idx);
                }
            }
        }
        
        // Second pass: update crossing times for cars that have passed
        for idx in cars_to_update {
            if let Some(car) = self.cars.get_mut(idx) {
                car.has_passed_intersection = true;
                
                // Calculate crossing time if we have entry time
                if car.intersection_entry_time > 0.0 {
                    let crossing_time = self.game_time - car.intersection_entry_time;
                    
                    // Update crossing time statistics
                    self.min_crossing_time = self.min_crossing_time.min(crossing_time);
                    self.max_crossing_time = self.max_crossing_time.max(crossing_time);
                    
                    // Store last recorded crossing times for persistence
                    self.last_min_crossing_time = self.min_crossing_time;
                    self.last_max_crossing_time = self.max_crossing_time;
                    
                    // Reset entry time so we don't count this car again
                    car.intersection_entry_time = 0.0;
                }
            }
        }
    }
}

