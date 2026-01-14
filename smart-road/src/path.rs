use ggez::glam::Vec2;
use crate::types::{Direction, Route};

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
        match direction {
            Direction::North => match route {
                Route::Right => match lane {
                    0 => vec![Vec2::new(325.0, 350.0), Vec2::new(360.0, 385.0), Vec2::new(790.0, 385.0)],
                    1 => vec![Vec2::new(385.0, 350.0), Vec2::new(420.0, 385.0), Vec2::new(850.0, 385.0)],
                    2 => vec![Vec2::new(445.0, 350.0), Vec2::new(480.0, 385.0), Vec2::new(910.0, 385.0)],
                    _ => vec![],
                },
                Route::Straight => match lane {
                    0 => vec![Vec2::new(325.0, 850.0)],
                    1 => vec![Vec2::new(385.0, 850.0)],
                    2 => vec![Vec2::new(445.0, 850.0)],
                    _ => vec![],
                },
                Route::Left => match lane {
                    0 => vec![Vec2::new(325.0, 350.0), Vec2::new(290.0, 385.0), Vec2::new(-50.0, 385.0)],
                    1 => vec![Vec2::new(385.0, 350.0), Vec2::new(350.0, 385.0), Vec2::new(-50.0, 385.0)],
                    2 => vec![Vec2::new(445.0, 350.0), Vec2::new(410.0, 385.0), Vec2::new(-50.0, 385.0)],
                    _ => vec![],
                },
            },
            Direction::South => match route {
                Route::Right => match lane {
                    0 => vec![Vec2::new(445.0, 420.0), Vec2::new(410.0, 385.0), Vec2::new(-50.0, 385.0)],
                    1 => vec![Vec2::new(385.0, 420.0), Vec2::new(350.0, 385.0), Vec2::new(-50.0, 385.0)],
                    2 => vec![Vec2::new(325.0, 420.0), Vec2::new(290.0, 385.0), Vec2::new(-50.0, 385.0)],
                    _ => vec![],
                },
                Route::Straight => match lane {
                    0 => vec![Vec2::new(445.0, -50.0)],
                    1 => vec![Vec2::new(385.0, -50.0)],
                    2 => vec![Vec2::new(325.0, -50.0)],
                    _ => vec![],
                },
                Route::Left => match lane {
                    0 => vec![Vec2::new(445.0, 420.0), Vec2::new(480.0, 385.0), Vec2::new(850.0, 385.0)],
                    1 => vec![Vec2::new(385.0, 420.0), Vec2::new(420.0, 385.0), Vec2::new(850.0, 385.0)],
                    2 => vec![Vec2::new(325.0, 420.0), Vec2::new(360.0, 385.0), Vec2::new(790.0, 385.0)],
                    _ => vec![],
                },
            },
            Direction::East => match route {
                Route::Right => match lane {
                    0 => vec![Vec2::new(420.0, 325.0), Vec2::new(385.0, 360.0), Vec2::new(385.0, 790.0)],
                    1 => vec![Vec2::new(420.0, 385.0), Vec2::new(385.0, 420.0), Vec2::new(385.0, 850.0)],
                    2 => vec![Vec2::new(420.0, 445.0), Vec2::new(385.0, 480.0), Vec2::new(385.0, 910.0)],
                    _ => vec![],
                },
                Route::Straight => match lane {
                    0 => vec![Vec2::new(-50.0, 325.0)],
                    1 => vec![Vec2::new(-50.0, 385.0)],
                    2 => vec![Vec2::new(-50.0, 445.0)],
                    _ => vec![],
                },
                Route::Left => match lane {
                    0 => vec![Vec2::new(420.0, 325.0), Vec2::new(385.0, 290.0), Vec2::new(385.0, -50.0)],
                    1 => vec![Vec2::new(420.0, 385.0), Vec2::new(385.0, 350.0), Vec2::new(385.0, -50.0)],
                    2 => vec![Vec2::new(420.0, 445.0), Vec2::new(385.0, 410.0), Vec2::new(385.0, -50.0)],
                    _ => vec![],
                },
            },
            Direction::West => match route {
                Route::Right => match lane {
                    0 => vec![Vec2::new(350.0, 445.0), Vec2::new(385.0, 410.0), Vec2::new(385.0, -50.0)],
                    1 => vec![Vec2::new(350.0, 385.0), Vec2::new(385.0, 350.0), Vec2::new(385.0, -50.0)],
                    2 => vec![Vec2::new(350.0, 325.0), Vec2::new(385.0, 290.0), Vec2::new(385.0, -50.0)],
                    _ => vec![],
                },
                Route::Straight => match lane {
                    0 => vec![Vec2::new(850.0, 445.0)],
                    1 => vec![Vec2::new(850.0, 385.0)],
                    2 => vec![Vec2::new(850.0, 325.0)],
                    _ => vec![],
                },
                Route::Left => match lane {
                    0 => vec![Vec2::new(350.0, 445.0), Vec2::new(385.0, 480.0), Vec2::new(385.0, 910.0)],
                    1 => vec![Vec2::new(350.0, 385.0), Vec2::new(385.0, 420.0), Vec2::new(385.0, 850.0)],
                    2 => vec![Vec2::new(350.0, 325.0), Vec2::new(385.0, 360.0), Vec2::new(385.0, 790.0)],
                    _ => vec![],
                },
            },
        }
    }
}
