// Core type definitions and constants for the traffic simulation

// Car dimensions - shared across all cars
pub const CAR_WIDTH: f32 = 40.0;
pub const CAR_HEIGHT: f32 = 40.0;
pub const NEAR_MISS_RADIUS: f32 = 50.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    North,
    South,
    East,
    West,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WarningState {
    None,
    Green,
    Red,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CollisionStatus {
    None,
    NearMiss,
    Collision,
}
