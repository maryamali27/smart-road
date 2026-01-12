use sdl2::rect::Point;
use crate::types::{Direction, Route};

#[derive(Debug, Clone)]
pub struct Path {
    pub waypoints: Vec<Point>,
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

    pub fn get_current_waypoint(&self) -> Option<Point> {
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

    fn calculate_waypoints(direction: Direction, route: Route, lane: usize) -> Vec<Point> {
        match direction {
            Direction::North => match route {
                Route::Right => match lane {
                    0 => vec![Point::new(325, 350), Point::new(360, 385), Point::new(790, 385)],
                    1 => vec![Point::new(385, 350), Point::new(420, 385), Point::new(850, 385)],
                    2 => vec![Point::new(445, 350), Point::new(480, 385), Point::new(910, 385)],
                    _ => vec![],
                },
                Route::Straight => match lane {
                    0 => vec![Point::new(325, 850)],
                    1 => vec![Point::new(385, 850)],
                    2 => vec![Point::new(445, 850)],
                    _ => vec![],
                },
                Route::Left => match lane {
                    0 => vec![Point::new(325, 350), Point::new(290, 385), Point::new(-50, 385)],
                    1 => vec![Point::new(385, 350), Point::new(350, 385), Point::new(-50, 385)],
                    2 => vec![Point::new(445, 350), Point::new(410, 385), Point::new(-50, 385)],
                    _ => vec![],
                },
            },
            Direction::South => match route {
                Route::Right => match lane {
                    0 => vec![Point::new(445, 420), Point::new(410, 385), Point::new(-50, 385)],
                    1 => vec![Point::new(385, 420), Point::new(350, 385), Point::new(-50, 385)],
                    2 => vec![Point::new(325, 420), Point::new(290, 385), Point::new(-50, 385)],
                    _ => vec![],
                },
                Route::Straight => match lane {
                    0 => vec![Point::new(445, -50)],
                    1 => vec![Point::new(385, -50)],
                    2 => vec![Point::new(325, -50)],
                    _ => vec![],
                },
                Route::Left => match lane {
                    0 => vec![Point::new(445, 420), Point::new(480, 385), Point::new(850, 385)],
                    1 => vec![Point::new(385, 420), Point::new(420, 385), Point::new(850, 385)],
                    2 => vec![Point::new(325, 420), Point::new(360, 385), Point::new(790, 385)],
                    _ => vec![],
                },
            },
            Direction::East => match route {
                Route::Right => match lane {
                    0 => vec![Point::new(420, 325), Point::new(385, 360), Point::new(385, 790)],
                    1 => vec![Point::new(420, 385), Point::new(385, 420), Point::new(385, 850)],
                    2 => vec![Point::new(420, 445), Point::new(385, 480), Point::new(385, 910)],
                    _ => vec![],
                },
                Route::Straight => match lane {
                    0 => vec![Point::new(-50, 325)],
                    1 => vec![Point::new(-50, 385)],
                    2 => vec![Point::new(-50, 445)],
                    _ => vec![],
                },
                Route::Left => match lane {
                    0 => vec![Point::new(420, 325), Point::new(385, 290), Point::new(385, -50)],
                    1 => vec![Point::new(420, 385), Point::new(385, 350), Point::new(385, -50)],
                    2 => vec![Point::new(420, 445), Point::new(385, 410), Point::new(385, -50)],
                    _ => vec![],
                },
            },
            Direction::West => match route {
                Route::Right => match lane {
                    0 => vec![Point::new(350, 445), Point::new(385, 410), Point::new(385, -50)],
                    1 => vec![Point::new(350, 385), Point::new(385, 350), Point::new(385, -50)],
                    2 => vec![Point::new(350, 325), Point::new(385, 290), Point::new(385, -50)],
                    _ => vec![],
                },
                Route::Straight => match lane {
                    0 => vec![Point::new(850, 445)],
                    1 => vec![Point::new(850, 385)],
                    2 => vec![Point::new(850, 325)],
                    _ => vec![],
                },
                Route::Left => match lane {
                    0 => vec![Point::new(350, 445), Point::new(385, 480), Point::new(385, 910)],
                    1 => vec![Point::new(350, 385), Point::new(385, 420), Point::new(385, 850)],
                    2 => vec![Point::new(350, 325), Point::new(385, 360), Point::new(385, 790)],
                    _ => vec![],
                },
            },
        }
    }
}