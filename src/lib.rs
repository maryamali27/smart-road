// Smart Road Traffic Simulation Library
// 
// This library provides a modular traffic simulation system with collision detection,
// path following, and intelligent conflict resolution.

pub mod types;
pub mod path;
pub mod speed_controller;
pub mod collision;
pub mod car;
pub mod radar;
pub mod lanes;
pub mod car_controller;
pub mod rendering;

// Re-export commonly used types for convenience
pub use types::{Direction, CollisionStatus, WarningState};
pub use car::Car;
pub use car_controller::Carcontroller;
pub use rendering::{draw_grid, draw_final_stats};