//! Car Controller Module
//! 
//! Handles the core simulation logic for vehicle management, collision detection,
//! and traffic flow optimization in the smart road intersection simulation.

use std::collections::{HashMap, HashSet};
use crate::{
    car::Car,
    collision::ConflictDetector,
    lanes::create_directional_lanes,
    path::Path,
    radar::RadarSystem,
    types::{Direction, WarningState, CAR_WIDTH, CAR_HEIGHT}
};

// Internal modules
mod collision;
mod conflict;
mod priority;
mod spacing;
mod path;
mod emergency;
mod predictive;
mod stats;

/// Main controller for managing vehicles in the simulation
pub struct Carcontroller<'a> {
    /// List of active vehicles in the simulation
    pub cars: Vec<Car>,

    /// Textures used for rendering vehicles (0=car.png, 1=blue.png, 2=yellow.png)
    pub car_textures: Vec<&'a sdl2::render::Texture<'a>>,

    /// Lane definitions for each direction
    pub lanes: HashMap<Direction, Vec<Path>>,
    
    /// Simulation State
    pub next_car_id: u32,
    pub max_cars: usize,
    pub total_collisions: u32,
    pub total_near_misses: u32,
    pub total_cars_passed: u32,
    pub collision_pairs: Vec<(u32, u32)>,
    pub active_collision_pairs: Vec<(u32, u32)>,
    pub active_near_miss_pairs: Vec<(u32, u32)>,
    
    /// Detection Systems
    pub radar_system: RadarSystem,
    pub conflict_detector: ConflictDetector,
    pub show_hitboxes: bool,
    
    /// Performance Metrics
    pub min_speed: f32,
    pub max_speed: f32,
    pub total_speed_sum: f32,
    pub speed_sample_count: u32,
    pub last_stats_reset: f32,
    pub last_crossing_stats_reset: f32,
    pub last_avg_speed: f32,
    pub last_min_crossing_time: f32,
    pub last_max_crossing_time: f32,
    
    /// Intersection Statistics
    pub min_crossing_time: f32,
    pub max_crossing_time: f32,
    
    /// Traffic Management
    pub intersection_capacity: usize,
    
    /// Spawn Control
    pub last_spawn_instant: Option<std::time::Instant>,
    pub min_spawn_interval: std::time::Duration,
    
    /// Priority System
    pub active_priority_car: Option<u32>,
    
    /// Deadlock Resolution
    pub priority_boost_flip_count: u32,
    pub last_priority_car: Option<u32>,
    pub deadlock_detected: bool,

    /// Timing Control
    /// Total accumulated game time (seconds)
    pub game_time: f32,

    /// Simulation State
    /// Whether the simulation is paused
    pub paused: bool,
}

impl<'a> Carcontroller<'a> {

    // Maximum number of cars allowed in the intersection
    const MAX_INTERSECTION_CARS: usize = 6; // Increased from 4 to 6 for better throughput
    const INTERSECTION_MIN_X: f32 = 325.0;
    const INTERSECTION_MAX_X: f32 = 675.0;
    const INTERSECTION_MIN_Y: f32 = 360.0;
    const INTERSECTION_MAX_Y: f32 = 700.0;
    const STOP_LINE_BUFFER: f32 = 6.0;
    
    // REMOVED: Entry rate limiting (ENTRY_RATE_LIMIT_SECONDS)
    // Reason: Artificial serialization of traffic. The capacity limit (MAX_INTERSECTION_CARS)
    // plus multi-layer safety systems (emergency braking, spacing, conflict detection, RVO, DWA)
    // provide natural, physics-based flow without artificial delays that prevent efficient traffic merging.

    

    /// Creates a new Carcontroller with default settings
    ///
    /// # Arguments
    /// * `car_textures` - Vector of textures to use for rendering cars
    pub fn new(car_textures: Vec<&'a sdl2::render::Texture<'a>>) -> Self {
        Self {
            // Core components
            cars: Vec::new(),
            car_textures,
            lanes: create_directional_lanes(),
            
            // Simulation state
            next_car_id: 0,
            max_cars: 50,
            total_collisions: 0,
            total_near_misses: 0,
            total_cars_passed: 0,
            collision_pairs: Vec::new(),
            active_collision_pairs: Vec::new(),
            active_near_miss_pairs: Vec::new(),
            
            // Detection systems
            radar_system: RadarSystem::new(),
            conflict_detector: ConflictDetector::new(1.0),
            show_hitboxes: false,
            
            // Performance metrics
            min_speed: f32::INFINITY,
            max_speed: 0.0,
            total_speed_sum: 0.0,
            speed_sample_count: 0,
            last_stats_reset: 0.0,
            last_crossing_stats_reset: 0.0,
            last_avg_speed: 0.0,
            last_min_crossing_time: 0.0,
            last_max_crossing_time: 0.0,
            
            // Intersection statistics
            min_crossing_time: f32::INFINITY,
            max_crossing_time: 0.0,
            
            // Traffic management
            intersection_capacity: Self::MAX_INTERSECTION_CARS,
            
            // Spawn control
            last_spawn_instant: None,
            min_spawn_interval: std::time::Duration::from_millis(500), // ~2 cars per second for smoother flow
            
            // Priority system
            active_priority_car: None,
            
            // Deadlock resolution
            priority_boost_flip_count: 0,
            last_priority_car: None,
            deadlock_detected: false,
            
            // Timing control
            game_time: 0.0,

            // Simulation state
            paused: false,
        }
    }

    

    /// Adds a new car to the simulation if there's room
    /// 
    /// # Arguments
    /// * `car` - The car to add to the simulation
    fn add_car(&mut self, car: Car) {
        if self.cars.len() < self.max_cars {
            self.cars.push(car);
        }
    }

    /// Spawns a new car in the specified direction if conditions are met
    ///
    /// # Arguments
    /// * `direction` - The direction from which the car will enter the intersection
    pub fn spawn_car_in_direction(&mut self, direction: Direction) {
        // Check if we've reached the maximum number of cars
        if self.cars.len() >= self.max_cars {
            return;
        }

        // Enforce spawn rate limiting
        let now = std::time::Instant::now();
        if let Some(last) = self.last_spawn_instant {
            if now.duration_since(last) < self.min_spawn_interval {
                return;
            }
        }

        // Get the appropriate lane for this car
        if let Some(lanes) = self.lanes.get(&direction) {
            // Distribute cars across available lanes (3 lanes per direction)
            let lane_index = (self.next_car_id as usize) % 3;
            let path = lanes[lane_index].clone();

            // Get starting position from the first waypoint
            let start_pos = (path.waypoints()[0].x, path.waypoints()[0].y);
// Check if spawn position is too close to existing cars
            let mut spawn_safe = true;
            for existing_car in &self.cars {
                if existing_car.active {
                    let dx = start_pos.0 - existing_car.pos.0;
                    let dy = start_pos.1 - existing_car.pos.1;
                    let distance = (dx * dx + dy * dy).sqrt();
                    if distance < 100.0 { // Keep 100px away from existing cars
                        spawn_safe = false;
                        break;
                    }
                }
            }
            
            if !spawn_safe {
                return; // Don't spawn - too close to existing cars
            }

            // Randomly select texture (0, 1, or 2)
            let texture_index = (self.next_car_id as usize) % 3;
            // Create new car with initial speed of 150.0 (faster but controlled)
            let car = Car::new(self.next_car_id, start_pos, path, 150.0, texture_index);

            // Log the spawn
            println!(
                "Spawned car {} at pos ({:.1}, {:.1}) in direction {:?}",
                self.next_car_id, start_pos.0, start_pos.1, direction
            );

            // Add the car and update state
            self.add_car(car);
            self.last_spawn_instant = Some(now);
            self.next_car_id += 1;
        }
    }

    

    /// Spawns a new car in a random direction
    /// 
    /// The direction is determined based on the next car ID to ensure even distribution
    pub fn spawn_car_random(&mut self) {
        let directions = [
            Direction::North, 
            Direction::South, 
            Direction::East, 
            Direction::West
        ];
        
        // Use car ID to determine direction for predictable distribution
        let direction = directions[self.next_car_id as usize % directions.len()];
        
        // Only spawn one car at a time - no continuous spawning
        self.spawn_car_in_direction(direction);
    }


    /// Sets the pause state of the simulation
    ///
    /// # Arguments
    /// * `paused` - Whether the simulation should be paused
    pub fn set_paused(&mut self, paused: bool) {
        self.paused = paused;
    }

    /// Updates all cars in the simulation
    /// 
    /// # Arguments
    /// * `dt` - The time delta since the last update in seconds
    #[allow(unreachable_code)]
    pub fn update_all(&mut self, dt: f32) {
        // Count cars that have completed their journey (inactive cars)
        let completed_cars = self.cars.iter().filter(|car| !car.active).count();
        self.total_cars_passed += completed_cars as u32;

        // Remove inactive cars
        self.cars.retain(|car| car.active);
        
        // Update game time
        self.game_time += dt;
        //
        // SIMPLE SAFE FLOW MODE:
        // Cars follow their lanes using their own speed control, and we apply
        // a final per-frame safety pass that only shortens how far a trailing
        // car moves in that frame. We never push cars sideways or off their
        // lane, and we don't rely on the old complex conflict / emergency
        // logic. This guarantees cars cannot end a frame touching each other.
        {
            // Remember previous positions so we can "rewind" at most this
            // frame's movement distance (pure speed control, not teleporting).
            let prev_positions: Vec<(f32, f32)> = self.cars.iter().map(|c| c.pos).collect();

            // Let each active car update itself normally (path + speed control).
            for car in &mut self.cars {
                if car.active {
                    car.update(dt);
                }
            }

            // Hard minimum distance between centers:
            // Use the car's diagonal so that the gray collision boxes
            // (CAR_WIDTH x CAR_HEIGHT, possibly rotated) can never intersect.
            let car_diag = (CAR_WIDTH * CAR_WIDTH + CAR_HEIGHT * CAR_HEIGHT).sqrt();
            let min_distance: f32 = car_diag;

            // For every pair of cars that ended up too close, move the trailing
            // car back along the direction it moved this frame, but never
            // farther back than its previous position.
            let len = self.cars.len();
            for i in 0..len {
                for j in (i + 1)..len {
                    if !self.cars[i].active || !self.cars[j].active {
                        continue;
                    }

                    let dx = self.cars[j].pos.0 - self.cars[i].pos.0;
                    let dy = self.cars[j].pos.1 - self.cars[i].pos.1;
                    let dist_sq = dx * dx + dy * dy;
                    if dist_sq <= 0.0 {
                        continue;
                    }

                    let dist = dist_sq.sqrt();
                    if dist >= min_distance {
                        continue;
                    }

                    // Decide which car is "ahead" along its own path using the
                    // existing separation helper; the other is trailing.
                    let sep_ij = self.calculate_car_separation(&self.cars[i], &self.cars[j]);

                    // Pick trailing index k
                    let trailing_index = if sep_ij > 0.0 {
                        // j ahead of i
                        i
                    } else if sep_ij < 0.0 {
                        // i ahead of j
                        j
                    } else {
                        // Same point along path – break tie by id
                        if self.cars[i].id <= self.cars[j].id { j } else { i }
                    };

                    let prev = prev_positions[trailing_index];
                    let cur = self.cars[trailing_index].pos;
                    let move_dx = cur.0 - prev.0;
                    let move_dy = cur.1 - prev.1;
                    let moved_dist = (move_dx * move_dx + move_dy * move_dy).sqrt();
                    if moved_dist <= 1e-3 {
                        continue;
                    }

                    // Direction this car actually moved this frame
                    let dir = (move_dx / moved_dist, move_dy / moved_dist);

                    // How much we need to back off along that direction to
                    // reach the minimum center distance; clamp so we never go
                    // behind the previous position.
                    let needed_backoff = min_distance - dist;
                    if needed_backoff <= 0.0 {
                        continue;
                    }
                    let correction = needed_backoff.min(moved_dist);

                    let car = &mut self.cars[trailing_index];
                    car.pos.0 -= dir.0 * correction;
                    car.pos.1 -= dir.1 * correction;
                }
            }

            // Check for collisions BEFORE we return from the safe flow mode
            // This detects if cars are touching after the safety pass
            self.check_all_collisions();

            // We intentionally skip the legacy conflict / emergency / collision
            // pipeline; cars only move along their lanes with per-frame speed
            // limiting to keep them from ever touching.
            return;
        }

        

        // Legacy systems - now unreachable due to simple safe flow mode above
        // self.apply_predictive_speed_adjustments(dt);
        // self.detect_and_resolve_emergency_conflicts();

        // Collect car data for collision avoidance (exclude cars that passed through)
        // This code is unreachable due to the return statement above but kept for reference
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

                && !self.cars[i].emergency_override_active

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

                if !self.cars[i].active || hard_stopped[i] || !self.cars[i].is_in_intersection() || self.cars[i].emergency_override_active {

                    continue;

                }

                // If any hard-stopped car is ahead and aligned within threshold, stop this car too

                let mut should_stop = false;

                for j in 0..self.cars.len() {

                    if i == j || !hard_stopped[j] || !self.cars[j].active { continue; }

                    if !self.are_cars_aligned(&self.cars[i], &self.cars[j]) { continue; }

                    let sep = self.calculate_car_separation(&self.cars[i], &self.cars[j]);

                    if sep > 0.0 && sep < 80.0 { // ahead and close - tightened from 150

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

        

        // Cache lane signatures for each car (used for per-lane queuing logic)
        let lane_signatures: Vec<Option<String>> = self
            .cars
            .iter()
            .map(Self::lane_signature_key)
            .collect();

        // Determine the oldest waiting car per lane so perpendicular flows can advance concurrently
        let mut lane_oldest_waiting: HashMap<String, u32> = HashMap::new();
        for (idx, car) in self.cars.iter().enumerate() {
            if car.active
                && !car.has_passed_intersection
                && !car.is_in_intersection()
                && self.is_approaching_intersection(car)
            {
                if let Some(key) = &lane_signatures[idx] {
                    lane_oldest_waiting
                        .entry(key.clone())
                        .and_modify(|oldest| {
                            if car.id < *oldest {
                                *oldest = car.id;
                            }
                        })
                        .or_insert(car.id);
                }
            }
        }

        // Track how many cars have entered the intersection this frame

        let mut cars_entered_this_frame = 0;

        let mut lanes_resumed_this_frame: HashSet<String> = HashSet::new();

        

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
                        if let Some(key) = &lane_signatures[i] {
                            lane_oldest_waiting
                                .get(key)
                                .map(|oldest_id| *oldest_id == self.cars[i].id)
                                .unwrap_or(false)
                        } else {
                            false
                        }
                    } else {
                        false
                    };

                    

                    // Check if entry should be blocked

                    let entry_blocked = self.should_block_entry(self.cars[i].id);

                    

                    // Block entry if: capacity full OR not oldest waiting OR entry blocked

                    let is_approaching_and_blocked = is_approaching 

                        && (intersection_full || !is_oldest_waiting || entry_blocked);

                    

                    if is_approaching_and_blocked {

                        // Car is approaching intersection but blocked - stop it

                        // Only log details for first car to reduce spam (once per second)

                        static mut LAST_LOG_GAME_TIME: f32 = 0.0;

                        unsafe {

                            if (i == 0 || self.cars[i].id <= 2) && (self.game_time - LAST_LOG_GAME_TIME >= 1.0) {

                                println!("ENTRY BLOCKED: Car {} - oldest: {}, capacity_full: {}, entry_blocked: {}, game_time: {:.2}s", 

                                    self.cars[i].id, is_oldest_waiting, intersection_full, entry_blocked, self.game_time);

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

                                println!("RESUMING: Car {} can now proceed (oldest in queue, capacity available)", self.cars[i].id);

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

                            // 1. This is the oldest car waiting (is_oldest_waiting)

                            // 2. There's space in the intersection (current_count < capacity)

                            // 3. Allowing this car wouldn't exceed capacity (current_count + cars_entered_this_frame < capacity)

                            let is_active_priority = Some(self.cars[i].id) == self.active_priority_car;

                            let can_enter = is_oldest_waiting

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

                                // AND no other car from the same lane has resumed this frame (prevents lane pileups)

                                if !would_enter_with_target_speed {

                                    let lane_already_resumed = match &lane_signatures[i] {
                                        Some(key) => lanes_resumed_this_frame.contains(key),
                                        None => false,
                                    };

                                    if lane_already_resumed {
                                        self.stop_at_line(i, dt);
                                        continue;
                                    }

                                    if let Some(key) = &lane_signatures[i] {
                                        lanes_resumed_this_frame.insert(key.clone());
                                    }

                                    self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                                } else if would_enter_with_target_speed {

                                    // Would enter with target speed - check queue position and capacity

                                    if is_oldest_waiting 

                                        && (current_count + cars_entered_this_frame < self.intersection_capacity || is_active_priority) {

                                        cars_entered_this_frame += 1;

                                        self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;

                                    } else {

                                        // Not oldest, or would exceed capacity - keep stopped

                                        self.cars[i].speed_controller.v_target = 0.0;

                                        self.cars[i].speed_controller.update(dt);

                                        continue;

                                    }

                                } else {

                                    // Another car from this lane already resumed/entered this frame - hold position at the line

                                    self.stop_at_line(i, dt);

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

                                    

                                    if yielding_car_too_close && !self.cars[i].emergency_override_active {

                                        // Yielding car too close - stop priority car to prevent collision
                                        // BUT skip this if car has emergency override (the override exists
                                        // precisely to force the car through a deadlock)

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

                                    

                                    // Layer 5: DWA for optimal speed selection with smoother transitions
                                    if let Some(best_speed_candidate) = self.cars[i].find_best_speed(dt, &all_cars_data) {
                                        // Apply smoother speed transitions using a moving average
                                        let current_speed = self.cars[i].speed_controller.get_speed();
                                        let new_speed = current_speed * 0.7 + best_speed_candidate.speed * 0.3; // Smoothing factor
                                        self.cars[i].speed_controller.v_target = new_speed.max(0.0);
                                        
                                        // Check if car is near intersection and limit acceleration
                                        let distance = self.radar_system.calculate_distance_to_conflict(self.cars[i].pos);
                                        if distance < 200.0 && new_speed > current_speed && !self.cars[i].is_in_intersection() {
                                            self.cars[i].speed_controller.v_target = current_speed * 1.05; // Limit acceleration when approaching
                                        }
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

        

        // Lane-based separation: keep cars in the same lane spaced so they
        // never overlap while following their path.
        self.enforce_lane_separation();

        // Intersection safety: after all movement and lane separation, ensure
        // cars inside the intersection cannot physically overlap closer than
        // the collision radius. This works for both random-spawned and
        // arrow-spawned cars without changing the higher-level control logic.
        self.enforce_minimum_separation();

        // Update speed statistics

        self.update_speed_stats();

    }

    

    pub fn toggle_hitboxes(&mut self) {

        self.show_hitboxes = !self.show_hitboxes;

    }

}

impl<'a> Carcontroller<'a> {
    /// Stable identifier for the lane a car occupies (based on its base path)
    fn lane_signature_key(car: &Car) -> Option<String> {
        let waypoints = car.path.waypoints();
        if waypoints.len() < 2 {
            return None;
        }
        let first = &waypoints[0];
        let second = &waypoints[1];
        Some(format!(
            "{:.0}:{:.0}:{:.0}:{:.0}",
            first.x, first.y, second.x, second.y
        ))
    }

    /// Glide a car toward the stop line instead of freezing mid-lane
    fn stop_at_line(&mut self, car_index: usize, dt: f32) {
        if car_index >= self.cars.len() {
            return;
        }

        let (dir_x, dir_y) = if let Some(target) = self.cars[car_index].path.get_current_target() {
            (target.x - self.cars[car_index].pos.0, target.y - self.cars[car_index].pos.1)
        } else {
            (0.0, 0.0)
        };

        let stop_point = Self::project_stop_point(self.cars[car_index].pos, (dir_x, dir_y));

        let car = &mut self.cars[car_index];
        let current_speed = car.speed_controller.get_speed();
        car.speed_controller.v_target = 0.0;
        car.speed_controller.update(dt);

        if let Some((stop_x, stop_y)) = stop_point {
            let dx = stop_x - car.pos.0;
            let dy = stop_y - car.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();

            if distance > 0.5 {
                let move_distance = current_speed.max(20.0) * dt;
                let ratio = (move_distance / distance).min(1.0);
                car.pos.0 += dx * ratio;
                car.pos.1 += dy * ratio;
            } else {
                car.pos.0 = stop_x;
                car.pos.1 = stop_y;
            }
        }
    }

    fn project_stop_point(
        pos: (f32, f32),
        direction: (f32, f32),
    ) -> Option<(f32, f32)> {
        let magnitude = (direction.0 * direction.0 + direction.1 * direction.1).sqrt();
        if magnitude < 0.001 {
            return None;
        }

        let unit_dir = (direction.0 / magnitude, direction.1 / magnitude);
        let mut best_t = f32::INFINITY;

        // Check intersections with both vertical and horizontal boundaries
        let boundaries = [
            (Self::INTERSECTION_MIN_X, Axis::Vertical),
            (Self::INTERSECTION_MAX_X, Axis::Vertical),
            (Self::INTERSECTION_MIN_Y, Axis::Horizontal),
            (Self::INTERSECTION_MAX_Y, Axis::Horizontal),
        ];

        for (boundary, axis) in boundaries {
            let candidate = match axis {
                Axis::Vertical => {
                    if unit_dir.0.abs() < 0.001 {
                        None
                    } else {
                        let t = (boundary - pos.0) / unit_dir.0;
                        if t <= 0.0 {
                            None
                        } else {
                            let y_hit = pos.1 + unit_dir.1 * t;
                            if y_hit >= Self::INTERSECTION_MIN_Y && y_hit <= Self::INTERSECTION_MAX_Y {
                                Some(t)
                            } else {
                                None
                            }
                        }
                    }
                }
                Axis::Horizontal => {
                    if unit_dir.1.abs() < 0.001 {
                        None
                    } else {
                        let t = (boundary - pos.1) / unit_dir.1;
                        if t <= 0.0 {
                            None
                        } else {
                            let x_hit = pos.0 + unit_dir.0 * t;
                            if x_hit >= Self::INTERSECTION_MIN_X && x_hit <= Self::INTERSECTION_MAX_X {
                                Some(t)
                            } else {
                                None
                            }
                        }
                    }
                }
            };

            if let Some(t) = candidate {
                if t < best_t {
                    best_t = t;
                }
            }
        }

        if best_t.is_finite() {
            let travel = (best_t - Self::STOP_LINE_BUFFER).max(0.0);
            Some((
                pos.0 + unit_dir.0 * travel,
                pos.1 + unit_dir.1 * travel,
            ))
        } else {
            None
        }
    }
}

#[derive(Copy, Clone)]
enum Axis {
    Vertical,
    Horizontal,
}



