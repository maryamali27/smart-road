use ggez::glam::Vec2;
use crate::path::Path;
use std::collections::HashSet;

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
#[allow(dead_code)]
pub struct Hitbox {
    pub x: f32,
    pub y: f32,
    pub width: f32,
    pub height: f32,
    pub rotation: f32,
}

#[allow(dead_code)]
impl Hitbox {
    pub fn new(x: f32, y: f32, width: f32, height: f32, rotation: f32) -> Self {
        Hitbox { x, y, width, height, rotation }
    }

    pub fn overlaps(&self, other: &Hitbox) -> bool {
        let half_w1 = self.width / 2.0;
        let half_h1 = self.height / 2.0;
        let half_w2 = other.width / 2.0;
        let half_h2 = other.height / 2.0;

        let left1 = self.x - half_w1;
        let right1 = self.x + half_w1;
        let top1 = self.y - half_h1;
        let bottom1 = self.y + half_h1;

        let left2 = other.x - half_w2;
        let right2 = other.x + half_w2;
        let top2 = other.y - half_h2;
        let bottom2 = other.y + half_h2;

        !(right1 <= left2 || right2 <= left1 || bottom1 <= top2 || bottom2 <= top1)
    }
}

/// Speed levels for AVs - the smart intersection can control velocity using these 3 levels
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SpeedLevel {
    Slow,    // 50 units/s - for yielding, approaching intersection
    Medium,  // 100 units/s - normal cruising speed
    Fast,    // 150 units/s - maximum speed when road is clear
}

impl SpeedLevel {
    pub fn to_speed(&self) -> f32 {
        match self {
            SpeedLevel::Slow => 50.0,
            SpeedLevel::Medium => 100.0,
            SpeedLevel::Fast => 150.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct SpeedController {
    pub current_speed: f32,
    pub target_speed: f32,
    pub acceleration: f32,
    pub braking_power: f32,
    pub min_speed: f32,
    pub max_speed: f32,
    pub current_level: SpeedLevel,
}

impl SpeedController {
    pub fn new(min_speed: f32, max_speed: f32, acceleration: f32, braking_power: f32) -> Self {
        SpeedController {
            current_speed: SpeedLevel::Medium.to_speed(), // Start at medium speed
            target_speed: SpeedLevel::Medium.to_speed(),
            acceleration,
            braking_power,
            min_speed,
            max_speed,
            current_level: SpeedLevel::Medium,
        }
    }

    /// Set target speed directly (clamped to min/max)
    pub fn set_target_speed(&mut self, speed: f32) {
        self.target_speed = speed.clamp(0.0, self.max_speed);
        // Update level based on speed
        if speed <= SpeedLevel::Slow.to_speed() {
            self.current_level = SpeedLevel::Slow;
        } else if speed <= SpeedLevel::Medium.to_speed() {
            self.current_level = SpeedLevel::Medium;
        } else {
            self.current_level = SpeedLevel::Fast;
        }
    }

    /// Set speed using one of the 3 predefined levels
    #[allow(dead_code)]
    pub fn set_speed_level(&mut self, level: SpeedLevel) {
        self.current_level = level;
        self.target_speed = level.to_speed();
    }

    pub fn get_speed(&self) -> f32 {
        self.current_speed
    }

    #[allow(dead_code)]
    pub fn get_level(&self) -> SpeedLevel {
        self.current_level
    }

    /// Update speed based on physics: velocity changes over time via acceleration/braking
    pub fn update(&mut self, dt: f32) {
        if (self.target_speed - self.current_speed).abs() > 0.01 {
            if self.target_speed > self.current_speed {
                // Accelerating: v = v0 + a*t
                self.current_speed = (self.current_speed + self.acceleration * dt).min(self.target_speed);
            } else {
                // Braking: v = v0 - b*t
                self.current_speed = (self.current_speed - self.braking_power * dt).max(self.target_speed);
            }
        } else {
            self.current_speed = self.target_speed;
        }
    }

    /// Emergency stop - immediate halt
    #[allow(dead_code)]
    pub fn emergency_stop(&mut self) {
        self.current_speed = 0.0;
        self.target_speed = 0.0;
        self.current_level = SpeedLevel::Slow;
    }

    /// Yield - slow down to minimum safe speed
    pub fn yield_speed(&mut self) {
        self.target_speed = SpeedLevel::Slow.to_speed();
        self.current_level = SpeedLevel::Slow;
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
    pub priority: u32, // Higher number means higher priority
}

impl Vehicle {
    pub fn new(id: u32, direction: Direction, route: Route, lane: usize, start_time: f64) -> Self {
        let path = Path::new(direction, route, lane);
        let position = Self::get_start_position_with_lane(direction, lane);
        let speed_controller = SpeedController::new(30.0, 150.0, 20.0, 50.0); // Normal: 100-150, Yielding: 30-70

        // Assign priority: Right turns have higher priority, then straight, then left
        let priority = match route {
            Route::Right => 3,
            Route::Straight => 2,
            Route::Left => 1,
        };

        Vehicle {
            id,
            position,
            speed_controller,
            direction,
            route,
            size: (45, 30),
            start_time,
            end_time: None,
            path,
            safety_distance: 120.0,
            entered_intersection_time: None,
            distance_traveled: 0.0,
            entry_point: position, // Initially set to start, will be updated when entering intersection
            priority,
        }
    }

    pub fn get_start_position_with_lane(direction: Direction, lane: usize) -> Vec2 {
        let lane_offsets = [-30.0, 0.0, 30.0];
        let lane_offset = if lane < 3 { lane_offsets[lane] } else { 0.0 };

        let base_pos = match direction {
            Direction::North => Vec2::new(300.0, -30.0), // Left vertical road
            Direction::South => Vec2::new(500.0, 730.0), // Right vertical road
            Direction::East => Vec2::new(730.0, 300.0), // Top horizontal road
            Direction::West => Vec2::new(-30.0, 500.0), // Bottom horizontal road
        };

        match direction {
            Direction::North | Direction::South => {
                // Horizontal lanes: offset x
                Vec2::new(base_pos.x + lane_offset, base_pos.y)
            }
            Direction::East | Direction::West => {
                // Vertical lanes: offset y
                Vec2::new(base_pos.x, base_pos.y + lane_offset)
            }
        }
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

    /// Check if vehicle is approaching the intersection (before the entry point)
    /// Returns true if vehicle is heading toward intersection but hasn't reached entry yet
    pub fn is_approaching_intersection(&self) -> bool {
        // Must be on waypoint index 1 (heading to turn/exit point, not yet there)
        // AND must not be at or past the intersection entry
        if self.path.current_index != 1 {
            return false;
        }

        // Check position based on spawn direction - are we before the intersection?
        match self.direction {
            Direction::North => self.position.y < 340.0,  // Haven't reached entry yet
            Direction::South => self.position.y > 420.0,  // Haven't reached entry yet
            Direction::East => self.position.x > 420.0,   // Haven't reached entry yet
            Direction::West => self.position.x < 340.0,   // Haven't reached entry yet
        }
    }

    /// Get distance to intersection entry point
    pub fn distance_to_intersection(&self) -> f32 {
        match self.direction {
            Direction::North => (340.0 - self.position.y).max(0.0),
            Direction::South => (self.position.y - 420.0).max(0.0),
            Direction::East => (self.position.x - 420.0).max(0.0),
            Direction::West => (340.0 - self.position.x).max(0.0),
        }
    }

    /// Check if vehicle has exited the intersection and is on exit road
    pub fn has_exited_intersection(&self) -> bool {
        // For turns: waypoint index becomes 2 after reaching turn point
        // For straight: waypoint index stays at 1 but position is past intersection
        // Check if outside intersection AND past the intersection area
        if self.is_in_intersection() {
            return false;
        }

        // Check if we're on the exit side based on original direction
        match self.direction {
            Direction::North => {
                // Was going down (increasing Y), exited if Y > 450 OR turned
                self.position.y > 450.0 || self.path.current_index >= 2
            },
            Direction::South => {
                // Was going up (decreasing Y), exited if Y < 350 OR turned
                self.position.y < 350.0 || self.path.current_index >= 2
            },
            Direction::East => {
                // Was going left (decreasing X), exited if X < 350 OR turned
                self.position.x < 350.0 || self.path.current_index >= 2
            },
            Direction::West => {
                // Was going right (increasing X), exited if X > 450 OR turned
                self.position.x > 450.0 || self.path.current_index >= 2
            },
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

    #[allow(dead_code)]
    pub fn update_path_to(&mut self, target: (i32, i32), map: &Map) {
        let start = (self.position.x as i32, self.position.y as i32);
        if let Some(path) = crate::path::find_path(start, target, map) {
            let waypoints = crate::path::waypoints_to_vec2(path);
            self.path = Path::from_waypoints(waypoints);
            self.path.current_index = 0;
        }
    }

    /// Get the time the vehicle took to cross the intersection
    /// Returns None if the vehicle hasn't completed yet
    pub fn get_crossing_time(&self) -> Option<f64> {
        match (self.entered_intersection_time, self.end_time) {
            (Some(entry), Some(exit)) => Some(exit - entry),
            _ => None,
        }
    }

    /// Get the distance traveled by this vehicle
    pub fn get_distance(&self) -> f32 {
        self.distance_traveled
    }

    /// Get the current velocity of this vehicle
    pub fn get_velocity(&self) -> f32 {
        self.speed_controller.get_speed()
    }
}

#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct Map {
    pub walkable_positions: HashSet<(i32, i32)>,
    pub width: i32,
    pub height: i32,
}

#[allow(dead_code)]
impl Map {
    pub fn new(width: i32, height: i32) -> Self {
        let mut walkable_positions = HashSet::new();

        // Define roads and intersection as walkable
        // Horizontal roads
        for x in 0..width {
            for y in 325..=475 { // Around intersection
                walkable_positions.insert((x, y));
            }
        }
        // Vertical roads
        for y in 0..height {
            for x in 325..=475 {
                walkable_positions.insert((x, y));
            }
        }

        Map {
            walkable_positions,
            width,
            height,
        }
    }

    pub fn is_walkable(&self, pos: (i32, i32)) -> bool {
        pos.0 >= 0 && pos.0 < self.width && pos.1 >= 0 && pos.1 < self.height && self.walkable_positions.contains(&pos)
    }
}