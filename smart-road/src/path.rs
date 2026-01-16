use ggez::glam::Vec2;
use crate::types::{Direction, Route, Map};
use pathfinding::prelude::*;
#[allow(unused_imports)]
use std::collections::HashSet;

#[derive(Debug, Clone)]
pub struct Path {
    pub waypoints: Vec<Vec2>,
    pub current_index: usize,
}

impl Path {
    pub fn new(direction: Direction, route: Route, lane: usize) -> Self {
        let waypoints = Self::calculate_waypoints(direction, route, lane);
        Path {
            waypoints,
            // Start at index 1 to skip the spawn position waypoint
            // This prevents the vehicle from initially moving backwards toward its spawn point
            current_index: 1,
        }
    }

    #[allow(dead_code)]
    pub fn from_waypoints(waypoints: Vec<ggez::glam::Vec2>) -> Self {
        Path {
            waypoints,
            current_index: 0,
        }
    }

    pub fn get_current_waypoint(&self) -> Option<Vec2> {
        self.waypoints.get(self.current_index).cloned()
    }

    pub fn advance(&mut self) {
        if self.current_index < self.waypoints.len() {
            self.current_index += 1;
        }
    }

    pub fn is_complete(&self) -> bool {
        self.current_index >= self.waypoints.len()
    }

    fn calculate_waypoints(direction: Direction, route: Route, lane: usize) -> Vec<Vec2> {
        // Define intersection center and boundaries
        let intersection_center = Vec2::new(400.0, 400.0);
        let far_left = -50.0;
        let far_right = 850.0;
        let far_top = -50.0;
        let far_bottom = 850.0;

        // INCOMING road positions (where cars spawn FROM):
        // - North incoming: left vertical road (x ≈ 300), cars go DOWN
        // - South incoming: right vertical road (x ≈ 500), cars go UP
        // - East incoming: top horizontal road (y ≈ 300), cars go LEFT
        // - West incoming: bottom horizontal road (y ≈ 500), cars go RIGHT

        // OUTGOING road positions (where cars EXIT TO):
        // - To go up (exit north): use RIGHT vertical road (x ≈ 500)
        // - To go down (exit south): use LEFT vertical road (x ≈ 300)
        // - To go left (exit west): use TOP horizontal road (y ≈ 300)
        // - To go right (exit east): use BOTTOM horizontal road (y ≈ 500)

        // Lane offsets from road center (3 lanes per direction)
        let lane_offsets = [-30.0, 0.0, 30.0];
        let lane_offset = if lane < 3 { lane_offsets[lane] } else { 0.0 };

        // Curve control points for smooth turns
        let curve_distance = 50.0;

        match direction {
            // From North: cars enter on LEFT vertical road (x=300), going DOWN
            Direction::North => {
                let start_x = 300.0 + lane_offset;
                match route {
                    Route::Right => {
                        // Right turn -> exit West on TOP horizontal road (y=300), going LEFT
                        let start = Vec2::new(start_x, far_top);
                        let curve1 = Vec2::new(start_x, intersection_center.y - curve_distance);
                        let curve2 = Vec2::new(intersection_center.x - curve_distance, 300.0 - lane_offset);
                        let end = Vec2::new(far_left, 300.0 - lane_offset);
                        vec![start, curve1, curve2, end]
                    },
                    Route::Straight => {
                        // Straight -> exit South on LEFT vertical road (x=300), going DOWN
                        let start = Vec2::new(start_x, far_top);
                        let curve1 = Vec2::new(start_x, intersection_center.y);
                        let end = Vec2::new(start_x, far_bottom);
                        vec![start, curve1, end]
                    },
                    Route::Left => {
                        // Left turn -> exit East on BOTTOM horizontal road (y=500), going RIGHT
                        let start = Vec2::new(start_x, far_top);
                        let curve1 = Vec2::new(start_x, intersection_center.y - curve_distance);
                        let curve2 = Vec2::new(intersection_center.x + curve_distance, 500.0 + lane_offset);
                        let end = Vec2::new(far_right, 500.0 + lane_offset);
                        vec![start, curve1, curve2, end]
                    }
                }
            },

            // From South: cars enter on RIGHT vertical road (x=500), going UP
            Direction::South => {
                let start_x = 500.0 + lane_offset;
                match route {
                    Route::Left => {
                        // Left turn -> exit West on TOP horizontal road (y=300), going LEFT
                        let start = Vec2::new(start_x, far_bottom);
                        let curve1 = Vec2::new(start_x, intersection_center.y + curve_distance);
                        let curve2 = Vec2::new(intersection_center.x - curve_distance, 300.0 - lane_offset);
                        let end = Vec2::new(far_left, 300.0 - lane_offset);
                        vec![start, curve1, curve2, end]
                    },
                    Route::Straight => {
                        // Straight -> exit North on RIGHT vertical road (x=500), going UP
                        let start = Vec2::new(start_x, far_bottom);
                        let curve1 = Vec2::new(start_x, intersection_center.y);
                        let end = Vec2::new(start_x, far_top);
                        vec![start, curve1, end]
                    },
                    Route::Right => {
                        // Right turn -> exit East on BOTTOM horizontal road (y=500), going RIGHT
                        let start = Vec2::new(start_x, far_bottom);
                        let curve1 = Vec2::new(start_x, intersection_center.y + curve_distance);
                        let curve2 = Vec2::new(intersection_center.x + curve_distance, 500.0 + lane_offset);
                        let end = Vec2::new(far_right, 500.0 + lane_offset);
                        vec![start, curve1, curve2, end]
                    }
                }
            },

            // From West: cars enter on BOTTOM horizontal road (y=500), going RIGHT
            Direction::West => {
                let start_y = 500.0 + lane_offset;
                match route {
                    Route::Left => {
                        // Left turn -> exit North on RIGHT vertical road (x=500), going UP
                        let start = Vec2::new(far_left, start_y);
                        let curve1 = Vec2::new(intersection_center.x - curve_distance, start_y);
                        let curve2 = Vec2::new(500.0 + lane_offset, intersection_center.y - curve_distance);
                        let end = Vec2::new(500.0 + lane_offset, far_top);
                        vec![start, curve1, curve2, end]
                    },
                    Route::Straight => {
                        // Straight -> exit East on BOTTOM horizontal road (y=500), going RIGHT
                        let start = Vec2::new(far_left, start_y);
                        let curve1 = Vec2::new(intersection_center.x, start_y);
                        let end = Vec2::new(far_right, start_y);
                        vec![start, curve1, end]
                    },
                    Route::Right => {
                        // Right turn -> exit South on LEFT vertical road (x=300), going DOWN
                        let start = Vec2::new(far_left, start_y);
                        let curve1 = Vec2::new(intersection_center.x - curve_distance, start_y);
                        let curve2 = Vec2::new(300.0 - lane_offset, intersection_center.y + curve_distance);
                        let end = Vec2::new(300.0 - lane_offset, far_bottom);
                        vec![start, curve1, curve2, end]
                    }
                }
            },

            // From East: cars enter on TOP horizontal road (y=300), going LEFT
            Direction::East => {
                let start_y = 300.0 + lane_offset;
                match route {
                    Route::Right => {
                        // Right turn -> exit North on RIGHT vertical road (x=500), going UP
                        let start = Vec2::new(far_right, start_y);
                        let curve1 = Vec2::new(intersection_center.x + curve_distance, start_y);
                        let curve2 = Vec2::new(500.0 + lane_offset, intersection_center.y - curve_distance);
                        let end = Vec2::new(500.0 + lane_offset, far_top);
                        vec![start, curve1, curve2, end]
                    },
                    Route::Straight => {
                        // Straight -> exit West on TOP horizontal road (y=300), going LEFT
                        let start = Vec2::new(far_right, start_y);
                        let curve1 = Vec2::new(intersection_center.x, start_y);
                        let end = Vec2::new(far_left, start_y);
                        vec![start, curve1, end]
                    },
                    Route::Left => {
                        // Left turn -> exit South on LEFT vertical road (x=300), going DOWN
                        let start = Vec2::new(far_right, start_y);
                        let curve1 = Vec2::new(intersection_center.x + curve_distance, start_y);
                        let curve2 = Vec2::new(300.0 - lane_offset, intersection_center.y + curve_distance);
                        let end = Vec2::new(300.0 - lane_offset, far_bottom);
                        vec![start, curve1, curve2, end]
                    }
                }
            }
        }
    }

}

#[allow(dead_code)]
pub fn find_path(start: (i32, i32), end: (i32, i32), map: &Map) -> Option<Vec<(i32, i32)>> {
    astar(
        &start,
        |&(x, y)| {
            let mut successors = vec![];
            // Add valid neighboring positions
            for (dx, dy) in &[(0, 1), (1, 0), (0, -1), (-1, 0)] {
                let new_pos = (x + dx, y + dy);
                if map.is_walkable(new_pos) {
                    successors.push((new_pos, 1)); // Each step costs 1
                }
            }
            successors
        },
        |&(x, y)| ((x - end.0).abs() + (y - end.1).abs()) as u32, // Manhattan distance heuristic
        |&p| p == end
    ).map(|(path, _cost)| path)
}

#[allow(dead_code)]
pub fn waypoints_to_vec2(waypoints: Vec<(i32, i32)>) -> Vec<Vec2> {
    waypoints.into_iter().map(|(x, y)| Vec2::new(x as f32, y as f32)).collect()
}
