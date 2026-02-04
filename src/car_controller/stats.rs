use super::Carcontroller;

impl<'a> Carcontroller<'a> {
    pub fn get_stats(&self) -> (u32, u32, usize, u32) {
        let active_cars = self.cars.len();
        let total_cars_spawned = self.next_car_id;
        (self.total_collisions, self.total_near_misses, active_cars, total_cars_spawned)
    }
    
    // Update speed statistics
    pub(crate) fn update_speed_stats(&mut self) {
        for car in &self.cars {
            if car.active {
                let speed = car.speed_controller.get_speed();
                self.min_speed = self.min_speed.min(speed);
                self.max_speed = self.max_speed.max(speed);
                self.total_speed_sum += speed;
                self.speed_sample_count += 1;
            }
        }
    }
    
    // Get current speed statistics
    pub fn get_speed_stats(&self) -> (f32, f32, f32) {
        let avg_speed = if self.speed_sample_count > 0 {
            self.total_speed_sum / self.speed_sample_count as f32
        } else {
            0.0
        };
        (self.min_speed, self.max_speed, avg_speed)
    }
    
    // Get crossing time statistics
    pub fn get_crossing_time_stats(&self) -> (f32, f32) {
        let min_time = if self.min_crossing_time == f32::INFINITY {
            0.0
        } else {
            self.min_crossing_time
        };
        (min_time, self.max_crossing_time)
    }
}

