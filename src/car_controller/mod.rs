//! Car Controller Module
//!
//! Handles the core simulation logic for vehicle management, collision detection,
//! and traffic flow optimization in the smart road intersection simulation.

use std::collections::HashMap;
use crate::{
    car::Car,
    lanes::create_directional_lanes,
    path::Path,
    types::Direction
};

// Internal modules
mod collision;
mod path;
mod stats;
mod spawn;
mod update;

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
    pub show_hitboxes: bool,

    /// Performance Metrics
    pub min_speed: f32,
    pub max_speed: f32,
    pub total_speed_sum: f32,
    pub speed_sample_count: u32,
    pub last_crossing_stats_reset: f32,
    pub last_min_crossing_time: f32,
    pub last_max_crossing_time: f32,

    /// Intersection Statistics
    pub min_crossing_time: f32,
    pub max_crossing_time: f32,

    /// Spawn Control
    pub last_spawn_instant: Option<std::time::Instant>,
    pub min_spawn_interval: std::time::Duration,

    /// Timing Control
    /// Total accumulated game time (seconds)
    pub game_time: f32,

    /// Simulation State
    /// Whether the simulation is paused
    pub paused: bool,
}

impl<'a> Carcontroller<'a> {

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
            show_hitboxes: false,

            // Performance metrics
            min_speed: f32::INFINITY,
            max_speed: 0.0,
            total_speed_sum: 0.0,
            speed_sample_count: 0,
            last_crossing_stats_reset: 0.0,
            last_min_crossing_time: 0.0,
            last_max_crossing_time: 0.0,

            // Intersection statistics
            min_crossing_time: f32::INFINITY,
            max_crossing_time: 0.0,

            // Spawn control
            last_spawn_instant: None,
            min_spawn_interval: std::time::Duration::from_millis(500),

            // Timing control
            game_time: 0.0,

            // Simulation state
            paused: false,
        }
    }

    /// Sets the pause state of the simulation
    ///
    /// # Arguments
    /// * `paused` - Whether the simulation should be paused
    pub fn set_paused(&mut self, paused: bool) {
        self.paused = paused;
    }

    pub fn toggle_hitboxes(&mut self) {
        self.show_hitboxes = !self.show_hitboxes;
    }
}
