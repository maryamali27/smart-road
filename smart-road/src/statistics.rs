use crate::types::{Vehicle, Route};
use crate::collision::CollisionInfo;
use std::collections::{HashMap, HashSet};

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
    // Track which vehicle pairs have already been counted to avoid duplicates
    seen_collisions: HashSet<(u32, u32)>,
    seen_close_calls: HashSet<(u32, u32)>,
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
            seen_collisions: HashSet::new(),
            seen_close_calls: HashSet::new(),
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
        // Normalize the pair so (1,2) and (2,1) are treated the same
        let pair = if collision.vehicle_ids.0 < collision.vehicle_ids.1 {
            collision.vehicle_ids
        } else {
            (collision.vehicle_ids.1, collision.vehicle_ids.0)
        };

        // Only count if we haven't seen this pair before
        if self.seen_collisions.insert(pair) {
            self.collision_history.push(collision.clone());
            self.stats.collision_count += 1;
        }
    }

    pub fn add_close_call(&mut self, close_call: &CollisionInfo) {
        // Normalize the pair
        let pair = if close_call.vehicle_ids.0 < close_call.vehicle_ids.1 {
            close_call.vehicle_ids
        } else {
            (close_call.vehicle_ids.1, close_call.vehicle_ids.0)
        };

        // Only count if we haven't seen this pair before
        if self.seen_close_calls.insert(pair) {
            self.close_call_history.push(close_call.clone());
            self.stats.close_calls += 1;
        }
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
}