use crate::types::{Vehicle, Route};
use crate::collision::CollisionInfo;
use std::collections::HashMap;

#[derive(Debug, Clone)]
pub struct SimulationStats {

    pub max_velocity: f32,
    pub min_velocity: f32,
    pub max_time: f64,
    pub min_time: f64,
    pub close_calls: u32,
    pub total_vehicles_processed: u32,
    pub collision_count: u32,
    pub route_distribution: HashMap<Route, u32>,
    pub average_time: f64,
    pub peak_congestion: usize,
}

impl Default for SimulationStats {
    fn default() -> Self {
        SimulationStats {
            max_velocity: 0.0,
            min_velocity: f32::MAX,
            max_time: 0.0,
            min_time: f64::MAX,
            close_calls: 0,
            total_vehicles_processed: 0,
            collision_count: 0,
            route_distribution: HashMap::new(),
            average_time: 0.0,
            peak_congestion: 0,
        }
    }
}

pub struct StatisticsManager {
    pub stats: SimulationStats,
    pub active_vehicles_count: Vec<(f64, usize)>,
    pub collision_history: Vec<CollisionInfo>,
    pub close_call_history: Vec<CollisionInfo>,
    pub total_simulation_time: f64,
    pub completed_vehicles: Vec<Vehicle>,
}

impl StatisticsManager {
    pub fn new() -> Self {
        StatisticsManager {
            stats: SimulationStats::default(),
            active_vehicles_count: Vec::new(),
            collision_history: Vec::new(),
            close_call_history: Vec::new(),
            total_simulation_time: 0.0,
            completed_vehicles: Vec::new(),
        }
    }

    pub fn update_stats(&mut self, vehicles: &[Vehicle], current_time: f64, active_count: usize) {
        self.total_simulation_time = current_time;

        // Track peak congestion
        if active_count > self.stats.peak_congestion {
            self.stats.peak_congestion = active_count;
        }

        // Record active vehicle count over time
        self.active_vehicles_count.push((current_time, active_count));

        // Update individual vehicle statistics
        for vehicle in vehicles {
            // Track velocity statistics (only for moving vehicles)
            let speed = vehicle.speed_controller.get_speed();
            self.stats.max_velocity = self.stats.max_velocity.max(speed);

            // For min_velocity: initialize properly on first measurement
            // and only count speeds > 0 to avoid counting stopped vehicles
            if speed > 0.1 {
                if self.stats.min_velocity == f32::MAX {
                    self.stats.min_velocity = speed;
                } else {
                    self.stats.min_velocity = self.stats.min_velocity.min(speed);
                }
            }
        }
    }

    pub fn add_collision(&mut self, collision: &CollisionInfo) {
        self.collision_history.push(collision.clone());
        self.stats.collision_count += 1;
    }

    pub fn add_close_call(&mut self, close_call: &CollisionInfo) {
        self.close_call_history.push(close_call.clone());
        self.stats.close_calls += 1;
    }

    pub fn add_route(&mut self, route: Route) {
        *self.stats.route_distribution.entry(route).or_insert(0) += 1;
    }

    pub fn update_completed_stats(&mut self, _current_time: f64) {
        for vehicle in &self.completed_vehicles {
            // Calculate time from when vehicle was DETECTED by smart intersection algorithm
            // (at spawn/registration time) until removed from canvas (journey complete).
            // Detection time = start_time (when vehicle is spawned and registered)
            // Exit time = end_time (when vehicle completes journey and is removed)
            let detection_time = vehicle.start_time;
            let exit_time = vehicle.end_time.unwrap();
            let time_taken = exit_time - detection_time;

            // Update max/min times
            self.stats.max_time = self.stats.max_time.max(time_taken);

            // For min_time: if this is the first vehicle, set min_time to this value
            // Otherwise, take the minimum
            if self.stats.total_vehicles_processed == 0 {
                self.stats.min_time = time_taken;
            } else {
                self.stats.min_time = self.stats.min_time.min(time_taken);
            }

            self.stats.total_vehicles_processed += 1;

            // Update running average
            self.stats.average_time = ((self.stats.average_time * (self.stats.total_vehicles_processed - 1) as f64) + time_taken) / self.stats.total_vehicles_processed as f64;
        }
        self.completed_vehicles.clear();
    }

    pub fn generate_final_report(&self) -> String {
        let route_summary = if self.stats.route_distribution.is_empty() {
            "None".to_string()
        } else {
            self.stats.route_distribution.iter()
                .map(|(route, count)| format!("{:?}: {}", route, count))
                .collect::<Vec<_>>()
                .join(", ")
        };

        // Handle edge cases for min values when no data
        let min_time = if self.stats.total_vehicles_processed == 0 {
            0.0
        } else {
            self.stats.min_time
        };

        let min_velocity = if self.stats.min_velocity == f32::MAX {
            0.0
        } else {
            self.stats.min_velocity
        };

        format!(
            "=== SMART INTERSECTION SIMULATION - FINAL REPORT ===\n\
             \nTRAFFIC STATISTICS:\n\
             • Maximum vehicles passed: {}\n\
             • Total vehicles processed: {}\n\
             • Peak congestion: {} vehicles\n\
             • Route distribution: {}\n\
             \nTIME STATISTICS (from detection to exit):\n\
             • Max time to pass intersection: {:.2}s (slowest vehicle)\n\
             • Min time to pass intersection: {:.2}s (fastest vehicle)\n\
             • Average crossing time: {:.2}s\n\
             • Total simulation duration: {:.2}s\n\
             \nSAFETY STATISTICS:\n\
             • Collisions: {}\n\
             • Close calls: {}\n\
             • Safety success rate: {:.2}%\n\
             \nPERFORMANCE STATISTICS:\n\
             • Maximum velocity achieved: {:.2}\n\
             • Minimum velocity reached: {:.2}\n\
             \n=== SIMULATION COMPLETED SUCCESSFULLY ===",
            self.stats.total_vehicles_processed,
            self.stats.total_vehicles_processed,
            self.stats.peak_congestion,
            route_summary,
            self.stats.max_time,
            min_time,
            self.stats.average_time,
            self.total_simulation_time,
            self.collision_history.len(),
            self.close_call_history.len(),
            if self.stats.total_vehicles_processed > 0 {
                (1.0 - (self.collision_history.len() as f64 / self.stats.total_vehicles_processed as f64)) * 100.0
            } else {
                100.0
            },
            self.stats.max_velocity,
            min_velocity,
        )
    }
}