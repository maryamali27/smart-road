// Car controller handles spawning, updating, and collision detection



use std::collections::HashMap;

use crate::car::Car;

use crate::collision::ConflictDetector;

use crate::lanes::create_directional_lanes;

use crate::path::Path;

use crate::radar::RadarSystem;

use crate::types::{Direction, WarningState};



mod collision;

mod conflict;

mod priority;

mod spacing;

mod path;

mod emergency;

mod predictive;

mod stats;



// Re-export internal modules (methods are accessed via impl blocks)



pub struct Carcontroller<'a> {

    pub cars: Vec<Car>,

    pub car_texture: &'a sdl2::render::Texture<'a>,

    pub lanes: HashMap<Direction, Vec<Path>>,

    pub next_car_id: u32,

    pub max_cars: usize,

    pub total_collisions: u32,

    pub total_near_misses: u32,

    pub collision_pairs: Vec<(u32, u32)>,

    pub active_collision_pairs: Vec<(u32, u32)>,  // Track currently colliding pairs

    pub radar_system: RadarSystem,

    pub conflict_detector: ConflictDetector,

    pub show_hitboxes: bool,

    // Speed statistics

    pub min_speed: f32,

    pub max_speed: f32,

    pub total_speed_sum: f32,

    pub speed_sample_count: u32,

    // Crossing time statistics

    pub min_crossing_time: f32,

    pub max_crossing_time: f32,

    // Intersection capacity management

    pub intersection_capacity: usize,

	// Spawn rate limiting

	pub last_spawn_instant: Option<std::time::Instant>,

	pub min_spawn_interval: std::time::Duration,

	// Conflict resolution: track which car is currently allowed to proceed

	pub active_priority_car: Option<u32>, // Car ID that's currently allowed to proceed

	// Deadlock detection and resolution

	pub priority_boost_flip_count: u32, // Count of times priority car lost/gained boost

	pub last_priority_car: Option<u32>, // Last priority car to track flips

	pub deadlock_detected: bool, // True when deadlock is detected

	// Entry rate limiting

	pub last_entry_time: Option<f32>, // Time when last car entered intersection (game time, not system time)

	pub game_time: f32, // Accumulated game time (dt summed)

}



impl<'a> Carcontroller<'a> {

    // Entry rate limiting: minimum time (in seconds) between cars entering the intersection

    const ENTRY_RATE_LIMIT_SECONDS: f32 = 0.05;

    

    pub fn new(car_texture: &'a sdl2::render::Texture<'a>) -> Self {

        Self {

            cars: Vec::new(),

            car_texture,

            lanes: create_directional_lanes(),

            next_car_id: 0,

            max_cars: 50,

            total_collisions: 0,

            total_near_misses: 0,

            collision_pairs: Vec::new(),

            active_collision_pairs: Vec::new(),

            radar_system: RadarSystem::new(),

            conflict_detector: ConflictDetector::new(1.0),

            show_hitboxes: false,

            // Initialize speed statistics

            min_speed: f32::INFINITY,

            max_speed: 0.0,

            total_speed_sum: 0.0,

            speed_sample_count: 0,

            // Initialize crossing time statistics

            min_crossing_time: f32::INFINITY,

            max_crossing_time: 0.0,

            // Intersection capacity management

            intersection_capacity: 4,

			// Spawn rate limiting

			last_spawn_instant: None,

			min_spawn_interval: std::time::Duration::from_millis(333), // 4 cars per second

			// Conflict resolution: track which car is currently allowed to proceed

			active_priority_car: None,

			// Deadlock detection and resolution

			priority_boost_flip_count: 0,

			last_priority_car: None,

			deadlock_detected: false,

			// Entry rate limiting

			last_entry_time: None,

			game_time: 0.0,

        }

    }

    

    fn add_car(&mut self, car: Car) {

        if self.cars.len() < self.max_cars {

            self.cars.push(car);

        }

    }

    

    pub fn spawn_car_in_direction(&mut self, direction: Direction) {

		if self.cars.len() >= self.max_cars {

            return;

        }



		// Enforce global spawn rate limit (max 2 per second)

		let now = std::time::Instant::now();

		if let Some(last) = self.last_spawn_instant {

			if now.duration_since(last) < self.min_spawn_interval {

				return;

			}

		}

        

        if let Some(lanes) = self.lanes.get(&direction) {

            let lane_index = (self.next_car_id as usize) % 3;

            let path = lanes[lane_index].clone();

            let start_pos = (path.waypoints()[0].x, path.waypoints()[0].y);

            // Use 100.0 to match v_max in SpeedController (was 150.0 which exceeded v_max causing issues)

            let car = Car::new(self.next_car_id, start_pos, path, 100.0);

			println!("Spawned car {} at pos ({:.1}, {:.1}) in direction {:?}", self.next_car_id, start_pos.0, start_pos.1, direction);

			self.add_car(car);

			self.last_spawn_instant = Some(now);

            self.next_car_id += 1;

        }

    }

    

	pub fn spawn_car_random(&mut self) {

        let directions = [Direction::North, Direction::South, Direction::East, Direction::West];

        let direction = directions[self.next_car_id as usize % 4];

        self.spawn_car_in_direction(direction);

    }

    

    pub fn update_all(&mut self, dt: f32) {

        self.cars.retain(|car| car.active);

        

        // Update game time (accumulated dt)

        self.game_time += dt;

        

        // Track intersection entry times and when cars have passed through

        for car in &mut self.cars {

            if car.active {

                if self.radar_system.is_in_intersection(car.pos) {

                    if car.intersection_entry_time == 0.0 {

                        // Car just entered intersection - record entry time (use game time, not system time)

                        car.intersection_entry_time = self.game_time;

                        car.has_passed_intersection = false;

                        // Record entry time for rate limiting

                        self.last_entry_time = Some(self.game_time);

                        println!("ENTRY: Car {} entered intersection at game time {:.2}s", car.id, self.game_time);

                    }

                } else if car.intersection_entry_time > 0.0 {

                    // Car just exited intersection - calculate crossing time

                    let crossing_time = self.game_time - car.intersection_entry_time;

                    if crossing_time > 0.0 {

                        // Update min and max crossing times

                        self.min_crossing_time = self.min_crossing_time.min(crossing_time);

                        self.max_crossing_time = self.max_crossing_time.max(crossing_time);

                        println!("EXIT: Car {} exited intersection after {:.2}s", car.id, crossing_time);

                    }

                    

                    if !car.has_passed_intersection {

                        car.has_passed_intersection = true;

                    }

                    car.intersection_entry_time = 0.0;

                    

                    if Some(car.id) == self.active_priority_car {

                        self.active_priority_car = None;

                    }

                    

                    if car.is_yielding {

                        car.is_yielding = false;

                        car.warning_state = WarningState::None;

                        car.conflict_distance = f32::INFINITY;

                    }

                    

                    if car.has_priority_boost {

                        car.has_priority_boost = false;

                        car.speed_controller.v_max = 100.0;

                        car.speed_controller.v_target = car.speed_controller.v_target.min(100.0);

                        println!("PRIORITY BOOST REMOVED: Car {} lost boost (left intersection)", car.id);

                    }

                    

                    if car.has_predictive_adjustment {

                        car.has_predictive_adjustment = false;

                        car.speed_controller.v_target = 100.0;

                        println!("PREDICTIVE ADJUSTMENT RESET: Car {} reset to normal speed (left intersection)", car.id);

                    }

                }

            }

        }

        

        self.radar_system.detect_cars(&self.cars);

        

        let conflicts = self.radar_system.detect_conflicts(self.conflict_detector.prediction_time);

        self.resolve_conflicts(conflicts);

        

        self.apply_predictive_speed_adjustments(dt);

        self.detect_and_resolve_emergency_conflicts();

        

        // Collect car data for collision avoidance (exclude cars that passed through)

        let all_cars_data: Vec<(u32, (f32, f32), f32, u32)> = self.cars.iter()

            .filter(|car| car.active && !car.has_passed_intersection)

            .map(|car| (car.id, car.pos, car.speed_controller.get_speed(), car.priority))

            .collect();



        // Emergency stop for low-priority cars with red warning inside intersection

        let mut hard_stopped: Vec<bool> = vec![false; self.cars.len()];

        for i in 0..self.cars.len() {

            if self.cars[i].active

                && self.cars[i].is_in_intersection()

                && self.cars[i].is_yielding

                && matches!(self.cars[i].warning_state, WarningState::Red)

            {

                hard_stopped[i] = true;

            }

        }



        // 2) Propagate stop to cars that are aligned and behind a stopped car (queueing)

        // Iterate until stable to allow multi-car chains

        let mut changed = true;

        while changed {

            changed = false;

            for i in 0..self.cars.len() {

                if !self.cars[i].active || hard_stopped[i] || !self.cars[i].is_in_intersection() {

                    continue;

                }

                // If any hard-stopped car is ahead and aligned within threshold, stop this car too

                let mut should_stop = false;

                for j in 0..self.cars.len() {

                    if i == j || !hard_stopped[j] || !self.cars[j].active { continue; }

                    if !self.are_cars_aligned(&self.cars[i], &self.cars[j]) { continue; }

                    let sep = self.calculate_car_separation(&self.cars[i], &self.cars[j]);

                    if sep > 0.0 && sep < 150.0 { // ahead and close

                        should_stop = true;

                        break;

                    }

                }

                if should_stop {

                    hard_stopped[i] = true;

                    changed = true;

                }

            }

        }

        

        // KICKSTART: Detect genuinely stuck cars (rare with universal spacing)

        // Only kickstart if stopped AND no car ahead in lane

        for i in 0..self.cars.len() {

            if self.cars[i].active && !hard_stopped[i] {

                let speed = self.cars[i].speed_controller.get_speed();

                let v_target = self.cars[i].speed_controller.v_target;

                

                // If car is completely stopped for no apparent reason

                if speed < 1.0 && v_target < 1.0 && !self.cars[i].is_in_intersection() {

                    // Check if there's actually a car ahead blocking

                    let mut has_car_ahead = false;

                    for j in 0..self.cars.len() {

                        if i != j && self.cars[j].active && !self.cars[j].has_passed_intersection {

                            if self.are_cars_aligned(&self.cars[i], &self.cars[j]) {

                                let separation = self.calculate_car_separation(&self.cars[i], &self.cars[j]);

                                if separation > 0.0 && separation < 300.0 {

                                    has_car_ahead = true;

                                    break;

                                }

                            }

                        }

                    }

                    

                    // Only kickstart if NO car ahead (genuine deadlock/bug)

                    if !has_car_ahead {

                        let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(self.cars[i].pos);

                        if distance_to_intersection > 200.0 {

                            //     self.cars[i].id, self.cars[i].pos.0, self.cars[i].pos.1);

                            self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                            self.cars[i].speed_controller.current_speed = 20.0;

                        }

                    }

                }

            }

        }

        

        // OPTION 3: Force hard-stopped cars to clear if they're blocking a priority car

        // Check if any priority car is blocked by a hard-stopped car

        for i in 0..self.cars.len() {

            if !self.cars[i].active || !self.cars[i].is_in_intersection() {

                continue;

            }

            

            // Check if this is the active priority car

            let is_priority_car = Some(self.cars[i].id) == self.active_priority_car;

            

            if is_priority_car && !hard_stopped[i] {

                // Priority car - check if blocked by hard-stopped car

                // Get priority car's direction

                let priority_car_dir = if let Some(target) = self.cars[i].path.get_current_target() {

                    let dx = target.x - self.cars[i].pos.0;

                    let dy = target.y - self.cars[i].pos.1;

                    let dist = (dx * dx + dy * dy).sqrt();

                    if dist > 0.1 {

                        Some((dx / dist, dy / dist))

                    } else {

                        None

                    }

                } else {

                    None

                };

                

                if let Some(priority_dir) = priority_car_dir {

                    for j in 0..self.cars.len() {

                        if i == j || !self.cars[j].active || !hard_stopped[j] {

                            continue;

                        }

                        

                        // Calculate distance and direction to hard-stopped car

                        let dx = self.cars[j].pos.0 - self.cars[i].pos.0;

                        let dy = self.cars[j].pos.1 - self.cars[i].pos.1;

                        let distance = (dx * dx + dy * dy).sqrt();

                        

                        if distance < 0.1 {

                            continue; // Same position

                        }

                        

                        let to_blocking_car = (dx / distance, dy / distance);

                        

                        // Check if hard-stopped car is in priority car's forward path

                        // Use dot product to check if blocking car is ahead (within 90 degrees)

                        let _dot = priority_dir.0 * to_blocking_car.0 + priority_dir.1 * to_blocking_car.1;

                        

                        // CRITICAL FIX: Only clear cars that are in the SAME LANE (aligned)

                        // For crossing paths, clearing the car makes it move toward the priority car (collision!)

                        // Check if cars are aligned (same path) - this handles same-lane blocking

                        let is_aligned_and_blocking = self.are_cars_aligned(&self.cars[i], &self.cars[j]) 

                            && self.calculate_car_separation(&self.cars[i], &self.cars[j]) > 0.0 

                            && self.calculate_car_separation(&self.cars[i], &self.cars[j]) < 100.0;

                        

                        // ONLY clear if cars are aligned (same lane)

                        // Do NOT clear for crossing paths (high dot product but not aligned)

                        if is_aligned_and_blocking {

                            // Force the hard-stopped car to clear by allowing it to proceed

                            println!("PRIORITY CLEARANCE: Car {} (hard-stopped) blocking priority Car {} (distance: {:.1}px, same lane)",

                                self.cars[j].id, self.cars[i].id, distance);

                            hard_stopped[j] = false; // Remove from hard-stopped list

                            self.cars[j].is_yielding = false; // Clear yield status

                            self.cars[j].warning_state = WarningState::None; // Clear warning

                            self.cars[j].speed_controller.v_target = self.cars[j].speed_controller.v_max; // Resume speed

                        }

                        // For crossing paths: car stays hard-stopped until priority car clears

                    }

                }

            }

        }

        

        // Track how many cars have entered the intersection this frame

        // This prevents multiple cars from entering simultaneously

        let mut cars_entered_this_frame = 0;

        let mut cars_resumed_this_frame = 0;

        

        // Calculate time since last entry ONCE per frame (use game time, not system time)

        let time_since_last_entry = if let Some(last_time) = self.last_entry_time {

            let diff = self.game_time - last_time;

            diff.max(0.0)

        } else {

            // No previous entry - allow first car to enter

            Self::ENTRY_RATE_LIMIT_SECONDS

        };

        let rate_limit_passed = time_since_last_entry >= Self::ENTRY_RATE_LIMIT_SECONDS;

        

        for i in 0..self.cars.len() {

            if self.cars[i].active {

                if hard_stopped[i] {

                    self.cars[i].speed_controller.v_target = 0.0;

                    self.cars[i].speed_controller.update(dt);

                    continue;

                }

                if self.cars[i].has_passed_intersection {

                    self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                    self.cars[i].update(dt);

                } else {

                    // Recalculate intersection count dynamically

                    let current_count = self.cars.iter()

                        .filter(|car| {

                            car.active 

                            && car.is_in_intersection() 

                            && !car.has_passed_intersection

                        })

                        .count();

                    let intersection_full = current_count >= self.intersection_capacity;

                    

                    // Find oldest car waiting to enter (first-come-first-served)

                    let is_approaching = !self.cars[i].has_passed_intersection 

                        && !self.cars[i].is_in_intersection() 

                        && self.is_approaching_intersection(&self.cars[i]);

                    

                    let is_oldest_waiting = if is_approaching {

                        // Check if this is the oldest car waiting

                        let this_car_id = self.cars[i].id;

                        let mut is_oldest = true;

                        for j in 0..self.cars.len() {

                            if i != j && self.cars[j].active 

                                && !self.cars[j].has_passed_intersection 

                                && !self.cars[j].is_in_intersection()

                                && self.is_approaching_intersection(&self.cars[j]) {

                                // Compare IDs - lower ID = older car

                                if self.cars[j].id < this_car_id {

                                    is_oldest = false;

                                    break;

                                }

                            }

                        }

                        is_oldest

                    } else {

                        false

                    };

                    

                    // Check if entry should be blocked

                    let entry_blocked = self.should_block_entry(self.cars[i].id);

                    

                    // Block entry if: capacity full OR rate limit not passed OR not oldest waiting OR entry blocked

                    let is_approaching_and_blocked = is_approaching 

                        && (intersection_full || !rate_limit_passed || !is_oldest_waiting || entry_blocked);

                    

                    if is_approaching_and_blocked {

                        // Car is approaching intersection but blocked - stop it

                        // Only log details for first car to reduce spam (once per second)

                        static mut LAST_LOG_GAME_TIME: f32 = 0.0;

                        unsafe {

                            if (i == 0 || self.cars[i].id <= 2) && !rate_limit_passed && (self.game_time - LAST_LOG_GAME_TIME >= 1.0) {

                                println!("ENTRY BLOCKED: Car {} - rate_limit: {}, oldest: {}, capacity_full: {}, entry_blocked: {}, time_since: {:.2}s, game_time: {:.2}s, last_entry: {:?}", 

                                    self.cars[i].id, rate_limit_passed, is_oldest_waiting, intersection_full, entry_blocked, 

                                    time_since_last_entry, self.game_time, self.last_entry_time);

                                LAST_LOG_GAME_TIME = self.game_time;

                            }

                        }

                        self.cars[i].speed_controller.v_target = 0.0;

                        self.cars[i].speed_controller.update(dt);

                    } else {

                        // Car can proceed - ensure it's not stopped

                        if is_approaching {

                            // Car is approaching and not blocked - allow it to proceed

                            if self.cars[i].speed_controller.v_target == 0.0 {

                                // Car was stopped but can now proceed - resume it

                                println!("RESUMING: Car {} can now proceed (rate limit passed, oldest, capacity available)", self.cars[i].id);

                                self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                            }

                        }

                        

                        // Check if car was stopped due to intersection capacity or rate limit

                        let was_stopped = self.cars[i].speed_controller.v_target == 0.0 

                            && self.is_approaching_intersection(&self.cars[i])

                            && !self.cars[i].is_in_intersection();

                        

                        if was_stopped {

                            // CRITICAL FIX: Check if this car would enter the intersection this frame

                            // and if allowing it would exceed capacity

                            let would_enter_this_frame = if let Some(target) = self.cars[i].path.get_current_target() {

                                let dx = target.x - self.cars[i].pos.0;

                                let dy = target.y - self.cars[i].pos.1;

                                let distance = (dx * dx + dy * dy).sqrt();

                                if distance > 0.0 {

                                    let speed = self.cars[i].speed_controller.get_speed();

                                    let move_distance = speed * dt;

                                    let move_ratio = (move_distance / distance).min(1.0);

                                    

                                    let new_x = self.cars[i].pos.0 + dx * move_ratio;

                                    let new_y = self.cars[i].pos.1 + dy * move_ratio;

                                    

                                    let intersection_min_x = 325.0;

                                    let intersection_max_x = 675.0;

                                    let intersection_min_y = 360.0;

                                    let intersection_max_y = 700.0;

                                    

                                    new_x >= intersection_min_x && new_x <= intersection_max_x &&

                                    new_y >= intersection_min_y && new_y <= intersection_max_y

                                } else {

                                    false

                                }

                            } else {

                                false

                            };

                            

                            // Only resume if:

                            // 1. ENTRY_RATE_LIMIT_SECONDS have passed since last entry (rate_limit_passed)

                            // 2. This is the oldest car waiting (is_oldest_waiting)

                            // 3. There's space in the intersection (current_count < capacity)

                            // 4. Allowing this car wouldn't exceed capacity (current_count + cars_entered_this_frame < capacity)

                            let is_active_priority = Some(self.cars[i].id) == self.active_priority_car;

                            let can_enter = rate_limit_passed 

                                && is_oldest_waiting

                                && current_count < self.intersection_capacity 

                                && (current_count + cars_entered_this_frame < self.intersection_capacity || is_active_priority);

                            

                            if can_enter && would_enter_this_frame {

                                // This car would enter - increment counter

                                cars_entered_this_frame += 1;

                                //     self.cars[i].id, 

                                //     current_count, 

                                //     self.intersection_capacity,

                                //     cars_entered_this_frame);

                                self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                            } else if !can_enter {

                                // Still full or would exceed capacity - don't resume

                                // if would_enter_this_frame {

                                //     println!("CAPACITY ENFORCEMENT: Car {} blocked from entering (current: {}, entries this frame: {}, capacity: {})", 

                                //         self.cars[i].id, current_count, cars_entered_this_frame, self.intersection_capacity);

                                // }

                                // Keep car stopped

                                self.cars[i].speed_controller.v_target = 0.0;

                                self.cars[i].speed_controller.update(dt);

                                continue;

                            } else {

                                // Car wouldn't enter this frame, but space is available

                                // Re-check with TARGET speed (v_max) to ensure it really won't enter

                                let would_enter_with_target_speed = if let Some(target) = self.cars[i].path.get_current_target() {

                                    let dx = target.x - self.cars[i].pos.0;

                                    let dy = target.y - self.cars[i].pos.1;

                                    let distance = (dx * dx + dy * dy).sqrt();

                                    if distance > 0.0 {

                                        let target_speed = self.cars[i].speed_controller.v_max; // Use target speed, not current

                                        let move_distance = target_speed * dt;

                                        let move_ratio = (move_distance / distance).min(1.0);

                                        

                                        let new_x = self.cars[i].pos.0 + dx * move_ratio;

                                        let new_y = self.cars[i].pos.1 + dy * move_ratio;

                                        

                                        let intersection_min_x = 325.0;

                                        let intersection_max_x = 675.0;

                                        let intersection_min_y = 360.0;

                                        let intersection_max_y = 700.0;

                                        

                                        new_x >= intersection_min_x && new_x <= intersection_max_x &&

                                        new_y >= intersection_min_y && new_y <= intersection_max_y

                                    } else {

                                        false

                                    }

                                } else {

                                    false

                                };

                                

                                // Only resume if it REALLY won't enter this frame even with target speed

                                // AND we haven't already resumed any cars this frame (only ONE car can resume per frame)

                                // AND rate limit passed (if approaching)

                                if !would_enter_with_target_speed && cars_resumed_this_frame == 0 {

                                    // Check rate limit if approaching

                                    if is_approaching && !rate_limit_passed {

                                        // Approaching but rate limit not passed - keep stopped

                                        self.cars[i].speed_controller.v_target = 0.0;

                                        self.cars[i].speed_controller.update(dt);

                                        continue;

                                    }

                                    // Safe to resume - won't enter this frame and no other cars resumed

                                    cars_resumed_this_frame += 1;

                                    self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                                } else if would_enter_with_target_speed {

                                    // Would enter with target speed - check rate limit and queue position

                                    if rate_limit_passed && is_oldest_waiting 

                                        && (current_count + cars_entered_this_frame < self.intersection_capacity || is_active_priority) {

                                        cars_entered_this_frame += 1;

                                        self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                                    } else {

                                        // Rate limit not passed, not oldest, or would exceed capacity - keep stopped

                                        self.cars[i].speed_controller.v_target = 0.0;

                                        self.cars[i].speed_controller.update(dt);

                                        continue;

                                    }

                                } else {

                                    // Another car already entered/resumed this frame - don't resume to prevent multiple entries

                                    // let reason = if cars_entered_this_frame > 0 {

                                    //     format!("another car already entered this frame, entries: {}", cars_entered_this_frame)

                                    // } else {

                                    //     format!("another car already resumed this frame, resumed: {}", cars_resumed_this_frame)

                                    // };

                                    //     self.cars[i].id, reason);

                                    self.cars[i].speed_controller.v_target = 0.0;

                                    self.cars[i].speed_controller.update(dt);

                                    continue;

                                }

                            }

                        }

                        

                        // Update emergency override timer

                        if self.cars[i].emergency_override_active {

                            self.cars[i].emergency_override_timer -= dt;

                            if self.cars[i].emergency_override_timer <= 0.0 {

                                self.cars[i].emergency_override_active = false;

                                self.cars[i].emergency_override_timer = 0.0;

                                println!("EMERGENCY OVERRIDE EXPIRED: Car {} no longer has override", self.cars[i].id);

                            }

                        }

                        

                        // PHASE I: Multi-Layer Hybrid Integration System

                        // Special case: Car was just resumed - use normal update to get it moving

                        if was_stopped {

                            self.cars[i].update(dt);

                        } else {

                            // Layer 1: Emergency brake takes ABSOLUTE HIGHEST PRIORITY

                            // Checks for imminent collision (TTC < 1.0s) both inside and approaching intersection

                            if self.cars[i].check_emergency_braking(&all_cars_data) {

                                // CRITICAL FIX: If this is the active priority car and it's braking for a stopped car,

                                // check if that stopped car is yielding. If so, don't stop completely - just slow down.

                                let is_priority_car = Some(self.cars[i].id) == self.active_priority_car;

                                let is_braking_for_stopped = self.cars[i].is_stopped_car_ahead;

                                

                                if is_priority_car && is_braking_for_stopped {

                                    // Priority car braking for stopped car - check ALL cars causing the brake

                                    // CRITICAL: Only override if ALL cars causing the brake are stopped yielding cars

                                    // If ANY car is moving or not yielding, we must brake normally

                                    let mut should_override_brake = true; // Start optimistic - assume we can override

                                    let mut found_stopped_yielding_car = false;

                                    

                                    // Get priority car's direction for path checks

                                    let priority_dir = if let Some(target) = self.cars[i].path.get_current_target() {

                                        let dx = target.x - self.cars[i].pos.0;

                                        let dy = target.y - self.cars[i].pos.1;

                                        let dist = (dx * dx + dy * dy).sqrt();

                                        if dist > 0.1 {

                                            Some((dx / dist, dy / dist))

                                        } else {

                                            None

                                        }

                                    } else {

                                        None

                                    };

                                    

                                    // Check ALL cars that could be causing the emergency brake

                                    // (within detection range and in path)

                                    for other_car in &self.cars {

                                        if other_car.id == self.cars[i].id || !other_car.active {

                                            continue;

                                        }

                                        

                                        let dx = other_car.pos.0 - self.cars[i].pos.0;

                                        let dy = other_car.pos.1 - self.cars[i].pos.1;

                                        let distance = (dx * dx + dy * dy).sqrt();

                                        

                                        // CRITICAL SAFETY CHECK: If any car is within collision distance (30px),

                                        // NEVER override the emergency brake - this prevents collisions

                                        if distance < 30.0 {

                                            should_override_brake = false;

                                            break;

                                        }

                                        

                                        // Check if this car is in the emergency brake detection range

                                        if distance < 150.0 {

                                            // Check if it's in the priority car's forward path

                                            let in_path = if let Some(priority_dir) = priority_dir {

                                                let to_other = (dx / distance, dy / distance);

                                                let dot = priority_dir.0 * to_other.0 + priority_dir.1 * to_other.1;

                                                dot > 0.3 // Within ~72 degrees

                                            } else {

                                                false

                                            };

                                            

                                            if in_path {

                                                let other_speed = other_car.speed_controller.get_speed();

                                                let other_priority = other_car.priority;

                                                

                                                // Check if this car would cause emergency brake

                                                // (stopped car OR lower priority moving car)

                                                let would_cause_brake = (other_speed < 1.0 && distance < 120.0) 

                                                    || (other_priority < self.cars[i].priority && distance < 150.0);

                                                

                                                if would_cause_brake {

                                                    // This car is causing the brake - check if it's safe to override

                                                    // Only safe if: stopped AND yielding

                                                    if other_speed < 1.0 && other_car.is_yielding {

                                                        // This is a stopped yielding car - safe to override for this car

                                                        found_stopped_yielding_car = true;

                                                    } else {

                                                        // This car is either moving OR not yielding - CANNOT override

                                                        should_override_brake = false;

                                                        break;

                                                    }

                                                } else {

                                                    // CRITICAL: This car wouldn't normally cause brake (higher priority or moving)

                                                    // BUT if it's very close (< 60px), it could still collide - don't override

                                                    // This prevents collisions with cars that have higher priority but are still in the way

                                                    if distance < 60.0 {

                                                        // Car is very close - even if it wouldn't normally cause brake,

                                                        // we shouldn't override emergency brake when so close to any car

                                                        should_override_brake = false;

                                                        break;

                                                    }

                                                }

                                            }

                                        }

                                    }

                                    

                                    // Only override if we found at least one stopped yielding car AND no problematic cars were found

                                    // (should_override_brake is already false if we found problematic cars)

                                    if !found_stopped_yielding_car {

                                        // No stopped yielding cars found - cannot override

                                        should_override_brake = false;

                                    }

                                    

                                    if should_override_brake {

                                        // Priority car should proceed - don't emergency brake, just slow down slightly

                                        // This allows priority car to move past yielding cars

                                        self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max * 0.7; // 70% speed

                                        self.cars[i].speed_controller.update(dt);

                                        

                                        // Move the car at the reduced speed (similar to emergency brake movement)

                                        if let Some(target) = self.cars[i].path.get_current_target() {

                                            let dx = target.x - self.cars[i].pos.0;

                                            let dy = target.y - self.cars[i].pos.1;

                                            let distance = (dx * dx + dy * dy).sqrt();

                                            

                                            if distance > 5.0 {

                                                let move_distance = self.cars[i].speed_controller.get_speed() * dt;

                                                let move_ratio = (move_distance / distance).min(1.0);

                                                

                                                self.cars[i].pos.0 += dx * move_ratio;

                                                self.cars[i].pos.1 += dy * move_ratio;

                                            }

                                        }

                                        // Skip the rest of the update loop for this car (already moved)

                                        continue;

                                    } else {

                                        // Normal emergency brake

                                        self.cars[i].apply_emergency_brake(dt);

                                    }

                                } else {

                                    // Normal emergency brake for non-priority cars

                                    self.cars[i].apply_emergency_brake(dt);

                                }

                            } else {

                                // Layer 2: UNIVERSAL SAFE SPACING - applies to ALL cars at ALL times

                                let mut spacing_applied = false;

                                if !self.cars[i].is_in_intersection() {

                                    // Recalculate count for spacing check (dynamic)

                                    // OPTION 3: Count ALL cars (including hard-stopped) to prevent >4 cars

                                    let current_count = self.cars.iter()

                                        .filter(|car| {

                                            car.active 

                                                && car.is_in_intersection() 

                                                && !car.has_passed_intersection

                                        })

                                        .count();

                                    // Apply spacing to ALL cars not in intersection (including those at spawn)

                                    self.apply_safe_spacing(i, dt, current_count);

                                    spacing_applied = true;

                                }

                                

                                // Layer 3: Warning-based yield (from conflict resolution) if not overriding

                                if !spacing_applied {

                                    // Extract target position first to avoid borrow conflicts

                                    let target_pos = self.cars[i].path.get_current_target().map(|t| (t.x, t.y));

                                    let warning_state = self.cars[i].warning_state;

                                    

                                    // CRITICAL FIX: Inside intersection, only update speed, don't move

                                    // Movement is handled by RVO/DWA (Layer 4-5) to avoid double movement

                                    if self.cars[i].is_in_intersection() {

                                        // Inside intersection - only update speed, RVO/DWA will handle movement

                                        if !self.cars[i].is_yielding {

                                            // Priority car inside intersection: ensure full speed

                                            self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                                            self.cars[i].speed_controller.update(dt);

                                        } else {

                                            self.cars[i].speed_controller.update_with_yield(dt, warning_state);

                                        }

                                        // DO NOT MOVE HERE - RVO/DWA will handle movement

                                    } else {

                                        // Outside intersection - check capacity before allowing entry

                                        // OPTION 3: Count ALL cars (including hard-stopped) to prevent >4 cars

                                        let current_count = self.cars.iter()

                                            .filter(|car| {

                                                car.active 

                                                    && car.is_in_intersection() 

                                                    && !car.has_passed_intersection

                                            })

                                            .count();

                                        

                                        // Check if this movement would take car into intersection

                                        if let Some((tx, ty)) = target_pos {

                                            let dx = tx - self.cars[i].pos.0;

                                            let dy = ty - self.cars[i].pos.1;

                                            let distance = (dx * dx + dy * dy).sqrt();

                                            

                                            if distance > 5.0 {

                                                let move_distance = self.cars[i].speed_controller.get_speed() * dt;

                                                let move_ratio = (move_distance / distance).min(1.0);

                                                

                                                let new_x = self.cars[i].pos.0 + dx * move_ratio;

                                                let new_y = self.cars[i].pos.1 + dy * move_ratio;

                                                

                                                // Check if new position would be inside intersection

                                                let intersection_min_x = 325.0;

                                                let intersection_max_x = 675.0;

                                                let intersection_min_y = 360.0;

                                                let intersection_max_y = 700.0;

                                                

                                                let would_enter = new_x >= intersection_min_x && new_x <= intersection_max_x &&

                                                    new_y >= intersection_min_y && new_y <= intersection_max_y;

                                                

                                                // Block entry if capacity would be exceeded (unless active priority car)

                                                let is_active_priority = Some(self.cars[i].id) == self.active_priority_car;

                                                if would_enter && current_count + cars_entered_this_frame >= self.intersection_capacity && !is_active_priority {

                                                    // Would exceed capacity - stop before entering

                                                    self.cars[i].speed_controller.v_target = 0.0;

                                                    self.cars[i].speed_controller.update(dt);

                                                } else {

                                                    // Safe to move

                                                    if would_enter {

                                                        cars_entered_this_frame += 1;

                                                    }

                                                    self.cars[i].speed_controller.update_with_yield(dt, warning_state);

                                                    let move_distance = self.cars[i].speed_controller.get_speed() * dt;

                                                    let move_ratio = (move_distance / distance).min(1.0);

                                                    self.cars[i].pos.0 += dx * move_ratio;

                                                    self.cars[i].pos.1 += dy * move_ratio;

                                                }

                                            }

                                        }

                                    }

                                }

                                

                                // Layer 4: RVO velocity for smooth avoidance (only inside intersection)

                                if self.cars[i].is_in_intersection() {

                                    // CRITICAL SAFETY CHECK: If this is a priority car, check if there are yielding cars too close

                                    // This prevents collisions when priority car gets boost but yielding car is still in intersection

                                    let is_priority_car = Some(self.cars[i].id) == self.active_priority_car;

                                    let mut yielding_car_too_close = false;

                                    

                                    if is_priority_car {

                                        for other_car in &self.cars {

                                            if other_car.id == self.cars[i].id || !other_car.active {

                                                continue;

                                            }

                                            if !other_car.is_in_intersection() || !other_car.is_yielding {

                                                continue;

                                            }

                                            

                                            let dx = other_car.pos.0 - self.cars[i].pos.0;

                                            let dy = other_car.pos.1 - self.cars[i].pos.1;

                                            let distance = (dx * dx + dy * dy).sqrt();

                                            

                                            // If yielding car is within 50px (collision radius is 30px), stop priority car

                                            if distance < 50.0 {

                                                yielding_car_too_close = true;

                                                break;

                                            }

                                        }

                                    }

                                    

                                    if yielding_car_too_close {

                                        // Yielding car too close - stop priority car to prevent collision

                                        self.cars[i].speed_controller.v_target = 0.0;

                                        self.cars[i].speed_controller.update(dt);

                                        // Don't apply RVO/DWA - car is stopped

                                        continue;

                                    }

                                    

                                    // If car has priority and no yield, keep its speed target at max to avoid lingering slowdowns

                                    if !self.cars[i].is_yielding && matches!(self.cars[i].warning_state, WarningState::None) {

                                        self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                                    }

                                    let rvo_velocity = self.cars[i].calculate_rvo_velocity_simple(dt, &all_cars_data);

                                    self.cars[i].apply_rvo_velocity(rvo_velocity, dt);

                                    

                                    // Layer 5: DWA for optimal speed selection

                                    if let Some(best_speed) = self.cars[i].find_best_speed(dt, &all_cars_data) {

                                        self.cars[i].apply_dwa_speed(&best_speed, dt);

                                    }

                                } else if spacing_applied {

                                    // Spacing was applied - move the car based on its speed (set by spacing logic)

                                    // Note: apply_safe_spacing already called speed_controller.update(dt)

                                    if let Some(target) = self.cars[i].path.get_current_target() {

                                        let dx = target.x - self.cars[i].pos.0;

                                        let dy = target.y - self.cars[i].pos.1;

                                        let distance = (dx * dx + dy * dy).sqrt();

                                        

                                        if distance > 5.0 {

                                            // Check capacity before allowing entry

                                            // OPTION 3: Count ALL cars (including hard-stopped) to prevent >4 cars

                                            let current_count = self.cars.iter()

                                                .filter(|car| {

                                                    car.active 

                                                        && car.is_in_intersection() 

                                                        && !car.has_passed_intersection

                                                })

                                                .count();

                                            

                                            let move_distance = self.cars[i].speed_controller.get_speed() * dt;

                                            let move_ratio = (move_distance / distance).min(1.0);

                                            

                                            let new_x = self.cars[i].pos.0 + dx * move_ratio;

                                            let new_y = self.cars[i].pos.1 + dy * move_ratio;

                                            

                                            // Check if new position would be inside intersection

                                            let intersection_min_x = 325.0;

                                            let intersection_max_x = 675.0;

                                            let intersection_min_y = 360.0;

                                            let intersection_max_y = 700.0;

                                            

                                            let would_enter = new_x >= intersection_min_x && new_x <= intersection_max_x &&

                                                new_y >= intersection_min_y && new_y <= intersection_max_y;

                                            

                                            // Block entry if capacity would be exceeded (unless active priority car)

                                            let is_active_priority = Some(self.cars[i].id) == self.active_priority_car;

                                            if would_enter && current_count + cars_entered_this_frame >= self.intersection_capacity && !is_active_priority {

                                                // Would exceed capacity - stop before entering

                                                self.cars[i].speed_controller.v_target = 0.0;

                                                self.cars[i].speed_controller.update(dt);

                                            } else {

                                                // Safe to move

                                                if would_enter {

                                                    cars_entered_this_frame += 1;

                                                }

                                                self.cars[i].pos.0 += dx * move_ratio;

                                                self.cars[i].pos.1 += dy * move_ratio;

                                                

                                                // Track distance traveled

                                                let distance_moved = move_ratio * distance;

                                                self.cars[i].distance_traveled += distance_moved;

                                            }

                                        } else {

                                            // Close to waypoint - advance to next

                                            if !self.cars[i].path.advance_to_next() {

                                                self.cars[i].active = false;

                                            }

                                        }

                                    }

                                } else {

                                    // Normal path following when no special conditions apply

                                    // Check capacity before allowing entry

                                    // OPTION 3: Count ALL cars (including hard-stopped) to prevent >4 cars

                                    if !self.cars[i].is_in_intersection() {

                                        let current_count = self.cars.iter()

                                            .filter(|car| {

                                                car.active 

                                                    && car.is_in_intersection() 

                                                    && !car.has_passed_intersection

                                            })

                                            .count();

                                        

                                        // Check if movement would enter intersection

                                        if let Some(target) = self.cars[i].path.get_current_target() {

                                            let dx = target.x - self.cars[i].pos.0;

                                            let dy = target.y - self.cars[i].pos.1;

                                            let distance = (dx * dx + dy * dy).sqrt();

                                            

                                            if distance > 5.0 {

                                                let speed = self.cars[i].speed_controller.get_speed();

                                                let move_distance = speed * dt;

                                                let move_ratio = (move_distance / distance).min(1.0);

                                                

                                                let new_x = self.cars[i].pos.0 + dx * move_ratio;

                                                let new_y = self.cars[i].pos.1 + dy * move_ratio;

                                                

                                                let intersection_min_x = 325.0;

                                                let intersection_max_x = 675.0;

                                                let intersection_min_y = 360.0;

                                                let intersection_max_y = 700.0;

                                                

                                                let would_enter = new_x >= intersection_min_x && new_x <= intersection_max_x &&

                                                    new_y >= intersection_min_y && new_y <= intersection_max_y;

                                                

                                                // Block entry if capacity would be exceeded (unless active priority car)

                                                let is_active_priority = Some(self.cars[i].id) == self.active_priority_car;

                                                if would_enter && current_count + cars_entered_this_frame >= self.intersection_capacity && !is_active_priority {

                                                    // Would exceed capacity - stop before entering

                                                    self.cars[i].speed_controller.v_target = 0.0;

                                                    self.cars[i].speed_controller.update(dt);

                                                    continue;

                                                } else if would_enter {

                                                    cars_entered_this_frame += 1;

                                                }

                                            }

                                        }

                                    }

                                    

                                    // Use the car's update method

                                    let _update_result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {

                                        self.cars[i].update(dt)

                                    }));

                                    // if _update_result.is_err() {

                                    //     println!("Car {} update failed, skipping", self.cars[i].id);

                                    // }

                                }

                            }  // end of else for emergency braking

                        }

                    }

                }

            }

        }

        

        // Check for collisions after all cars have moved

        self.check_all_collisions();

        

        // Update speed statistics

        self.update_speed_stats();

    }

    

    pub fn toggle_hitboxes(&mut self) {

        self.show_hitboxes = !self.show_hitboxes;

    }

}



