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
            current_index: 0,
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
        // Define intersection center
        let intersection_center = Vec2::new(400.0, 400.0);
        let far_left = -50.0;
        let far_right = 850.0;
        let far_top = -50.0;
        let far_bottom = 850.0;

        // Road centers for each direction based on the layout
        let road_center = match direction {
            Direction::North => Vec2::new(300.0, 400.0), // Vertical road on left, lanes horizontal
            Direction::South => Vec2::new(500.0, 400.0), // Vertical road on right, lanes horizontal
            Direction::East => Vec2::new(400.0, 300.0), // Horizontal road on top, lanes vertical
            Direction::West => Vec2::new(400.0, 500.0), // Horizontal road on bottom, lanes vertical
        };

        // Lane offsets from road center (3 lanes per direction)
        let lane_offsets = [-30.0, 0.0, 30.0];
        let lane_offset = if lane < 3 { lane_offsets[lane] } else { 0.0 };

        // Curve control points for smooth turns
        let curve_distance = 50.0;

        match direction {
            // From North (top, left road) to destinations
            Direction::North => match route {
                Route::Right => {  // Right turn (West - bottom road)
                    let start = Vec2::new(road_center.x + lane_offset, far_top);
                    let curve1 = Vec2::new(road_center.x + lane_offset, intersection_center.y - curve_distance);
                    let curve2 = Vec2::new(intersection_center.x - curve_distance, intersection_center.y + lane_offset);
                    let end = Vec2::new(far_left, intersection_center.y + lane_offset);
                    vec![start, curve1, curve2, end]
                },
                Route::Straight => {  // Straight (South - right road)
                    let start = Vec2::new(road_center.x + lane_offset, far_top);
                    let curve1 = Vec2::new(road_center.x + lane_offset, intersection_center.y - curve_distance);
                    let curve2 = Vec2::new(500.0 + lane_offset, intersection_center.y + curve_distance);
                    let end = Vec2::new(500.0 + lane_offset, far_bottom);
                    vec![start, curve1, curve2, end]
                },
                Route::Left => {  // Left turn (East - top road)
                    let start = Vec2::new(road_center.x + lane_offset, far_top);
                    let curve1 = Vec2::new(road_center.x + lane_offset, intersection_center.y - curve_distance);
                    let curve2 = Vec2::new(intersection_center.x + curve_distance, 300.0 + lane_offset);
                    let end = Vec2::new(far_right, 300.0 + lane_offset);
                    vec![start, curve1, curve2, end]
                }
            },

            // From South (bottom, right road) to destinations
            Direction::South => match route {
                Route::Right => {  // Right turn (East - top road)
                    let start = Vec2::new(road_center.x + lane_offset, far_bottom);
                    let curve1 = Vec2::new(road_center.x + lane_offset, intersection_center.y + curve_distance);
                    let curve2 = Vec2::new(intersection_center.x + curve_distance, 300.0 + lane_offset);
                    let end = Vec2::new(far_right, 300.0 + lane_offset);
                    vec![start, curve1, curve2, end]
                },
                Route::Straight => {  // Straight (North - left road)
                    let start = Vec2::new(road_center.x + lane_offset, far_bottom);
                    let curve1 = Vec2::new(road_center.x + lane_offset, intersection_center.y + curve_distance);
                    let curve2 = Vec2::new(300.0 + lane_offset, intersection_center.y - curve_distance);
                    let end = Vec2::new(300.0 + lane_offset, far_top);
                    vec![start, curve1, curve2, end]
                },
                Route::Left => {  // Left turn (West - bottom road)
                    let start = Vec2::new(road_center.x + lane_offset, far_bottom);
                    let curve1 = Vec2::new(road_center.x + lane_offset, intersection_center.y + curve_distance);
                    let curve2 = Vec2::new(intersection_center.x - curve_distance, intersection_center.y + lane_offset);
                    let end = Vec2::new(far_left, intersection_center.y + lane_offset);
                    vec![start, curve1, curve2, end]
                }
            },

            // From West (left, bottom road) to destinations
            Direction::West => match route {
                Route::Right => {  // Right turn (North - left road)
                    let start = Vec2::new(far_left, road_center.y + lane_offset);
                    let curve1 = Vec2::new(intersection_center.x - curve_distance, road_center.y + lane_offset);
                    let curve2 = Vec2::new(300.0 + lane_offset, intersection_center.y - curve_distance);
                    let end = Vec2::new(300.0 + lane_offset, far_top);
                    vec![start, curve1, curve2, end]
                },
                Route::Straight => {  // Straight (East - top road)
                    let start = Vec2::new(far_left, road_center.y + lane_offset);
                    let curve1 = Vec2::new(intersection_center.x - curve_distance, road_center.y + lane_offset);
                    let curve2 = Vec2::new(intersection_center.x + curve_distance, 300.0 + lane_offset);
                    let end = Vec2::new(far_right, 300.0 + lane_offset);
                    vec![start, curve1, curve2, end]
                },
                Route::Left => {  // Left turn (South - right road)
                    let start = Vec2::new(far_left, road_center.y + lane_offset);
                    let curve1 = Vec2::new(intersection_center.x - curve_distance, road_center.y + lane_offset);
                    let curve2 = Vec2::new(500.0 + lane_offset, intersection_center.y + curve_distance);
                    let end = Vec2::new(500.0 + lane_offset, far_bottom);
                    vec![start, curve1, curve2, end]
                }
            },

            // From East (right, top road) to destinations
            Direction::East => match route {
                Route::Right => {  // Right turn (South - right road)
                    let start = Vec2::new(far_right, road_center.y + lane_offset);
                    let curve1 = Vec2::new(intersection_center.x + curve_distance, road_center.y + lane_offset);
                    let curve2 = Vec2::new(500.0 + lane_offset, intersection_center.y + curve_distance);
                    let end = Vec2::new(500.0 + lane_offset, far_bottom);
                    vec![start, curve1, curve2, end]
                },
                Route::Straight => {  // Straight (West - bottom road)
                    let start = Vec2::new(far_right, road_center.y + lane_offset);
                    let curve1 = Vec2::new(intersection_center.x + curve_distance, road_center.y + lane_offset);
                    let curve2 = Vec2::new(intersection_center.x - curve_distance, intersection_center.y + lane_offset);
                    let end = Vec2::new(far_left, intersection_center.y + lane_offset);
                    vec![start, curve1, curve2, end]
                },
                Route::Left => {  // Left turn (North - left road)
                    let start = Vec2::new(far_right, road_center.y + lane_offset);
                    let curve1 = Vec2::new(intersection_center.x + curve_distance, road_center.y + lane_offset);
                    let curve2 = Vec2::new(300.0 + lane_offset, intersection_center.y - curve_distance);
                    let end = Vec2::new(300.0 + lane_offset, far_top);
                    vec![start, curve1, curve2, end]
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
