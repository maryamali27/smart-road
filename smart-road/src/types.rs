use ggez::glam::Vec2;
use crate::path::Path;

pub const NUMBER_OF_LANES: usize = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    North,
    South,
    East,
    West,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Route {
    Right,
    Straight,
    Left,
}

#[derive(Debug, Clone)]
pub struct SpeedController {
    pub current_speed: f32,
    pub target_speed: f32,
    pub acceleration: f32,
    pub braking_power: f32,
    pub min_speed: f32,
    pub max_speed: f32,
}

impl SpeedController {
    pub fn new(min_speed: f32, max_speed: f32, acceleration: f32, braking_power: f32) -> Self {
        SpeedController {
            current_speed: min_speed,
            target_speed: min_speed,
            acceleration,
            braking_power,
            min_speed,
            max_speed,
        }
    }

    pub fn set_target_speed(&mut self, speed: f32) {
        self.target_speed = speed.clamp(self.min_speed, self.max_speed);
    }

    pub fn get_speed(&self) -> f32 {
        self.current_speed
    }

    pub fn update(&mut self, dt: f32) {
        if (self.target_speed - self.current_speed).abs() > 0.01 {
            if self.target_speed > self.current_speed {
                self.current_speed = (self.current_speed + self.acceleration * dt).min(self.target_speed);
            } else {
                self.current_speed = (self.current_speed - self.braking_power * dt).max(self.target_speed);
            }
        } else {
            self.current_speed = self.target_speed;
        }
    }

    pub fn emergency_stop(&mut self) {
        self.current_speed = 0.0;
        self.target_speed = 0.0;
    }

    pub fn yield_speed(&mut self) {
        self.target_speed = self.min_speed;
    }
}

#[derive(Debug, Clone)]
pub struct Vehicle {
    pub id: u32,
    pub position: Vec2,
    pub speed_controller: SpeedController,
    pub direction: Direction,
    pub route: Route,
    pub size: (u32, u32),
    pub start_time: f64,
    pub end_time: Option<f64>,
    pub path: Path,
    pub safety_distance: f32,
    pub entered_intersection_time: Option<f64>,
    pub distance_traveled: f32,
    #[allow(dead_code)]
    pub entry_point: Vec2, // Point where vehicle enters intersection
    pub ai_controller: Option<crate::ai::AICarController>, // AI controller for autonomous driving
}

impl Vehicle {
    pub fn new(id: u32, direction: Direction, route: Route, lane: usize, start_time: f64) -> Self {
        let path = Path::new(direction, route, lane);
        let position = Self::get_start_position_with_lane(direction, lane);
        let speed_controller = SpeedController::new(30.0, 150.0, 20.0, 50.0); // Normal: 100-150, Yielding: 30-70

        Vehicle {
            id,
            position,
            speed_controller,
            direction,
            route,
            size: (30, 20),
            start_time,
            end_time: None,
            path,
            safety_distance: 120.0,
            entered_intersection_time: None,
            distance_traveled: 0.0,
            entry_point: position, // Initially set to start, will be updated when entering intersection
            ai_controller: None, // Initialize without AI controller
        }
    }

    pub fn get_start_position_with_lane(direction: Direction, lane: usize) -> Vec2 {
        let base_pos = match direction {
            Direction::North => Vec2::new(385.0, -30.0),
            Direction::South => Vec2::new(385.0, 730.0),
            Direction::East => Vec2::new(730.0, 385.0),
            Direction::West => Vec2::new(-30.0, 385.0),
        };
        let offset = match direction {
            Direction::North | Direction::South => {
                // Horizontal lanes: offset x
                let lane_offset = (lane as f32 - 1.0) * 60.0; // lane 0: -60, 1:0, 2:60
                Vec2::new(base_pos.x + lane_offset, base_pos.y)
            }
            Direction::East | Direction::West => {
                // Vertical lanes: offset y
                let lane_offset = (lane as f32 - 1.0) * 60.0;
                Vec2::new(base_pos.x, base_pos.y + lane_offset)
            }
        };
        offset
    }



    pub fn is_in_intersection(&self) -> bool {
        self.position.x >= 350.0 && self.position.x <= 450.0 &&
        self.position.y >= 350.0 && self.position.y <= 450.0
    }

    pub fn has_completed_journey(&self) -> bool {
        self.path.is_complete()
    }

    pub fn is_at_intersection_entry(&self) -> bool {
        match self.direction {
            Direction::North => self.position.y >= 340.0 && self.position.y <= 350.0,
            Direction::South => self.position.y <= 420.0 && self.position.y >= 410.0,
            Direction::East => self.position.x <= 420.0 && self.position.x >= 410.0,
            Direction::West => self.position.x >= 340.0 && self.position.x <= 350.0,
        }
    }

    // AI-based path planning
    #[allow(dead_code)]
    pub fn plan_path(&mut self) {
        // Update entry_point when at intersection entry
        if self.is_at_intersection_entry() {
            self.entry_point = self.position;
        }

        // The path is already set in new(), but we can refine it here if needed
        // For now, use the existing path logic
    }
}