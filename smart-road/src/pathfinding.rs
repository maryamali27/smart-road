use pathfinding::prelude::*;
use crate::types::Map;
use ggez::glam::Vec2;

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

pub fn waypoints_to_vec2(waypoints: Vec<(i32, i32)>) -> Vec<Vec2> {
    waypoints.into_iter().map(|(x, y)| Vec2::new(x as f32, y as f32)).collect()
}