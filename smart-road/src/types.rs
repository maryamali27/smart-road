use sdl2::rect::Point;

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
pub struct Vehicle {
    pub id: u32,
    pub position: Point,
    pub velocity: f32,
    pub direction: Direction,
    pub route: Route,
    pub size: (u32, u32),
    pub start_time: f64,
    pub end_time: Option<f64>,
    pub route_points: Vec<Point>,
    pub current_route_index: usize,
    pub max_velocity: f32,
    pub min_velocity: f32,
    pub safety_distance: f32,
    pub acceleration: f32,
    pub braking_power: f32,
    pub entered_intersection_time: Option<f64>,
    pub distance_traveled: f32,
}

impl Vehicle {
    pub fn new(id: u32, direction: Direction, route: Route, start_time: f64) -> Self {
        let route_points = Self::calculate_initial_route_points(direction, route);
        
        Vehicle {
            id,
            position: Self::get_start_position(direction),
            velocity: 2.0,
            direction,
            route,
            size: (30, 20),
            start_time,
            end_time: None,
            route_points,
            current_route_index: 0,
            max_velocity: 3.0,
            min_velocity: 0.5,
            safety_distance: 25.0,
            acceleration: 0.5,
            braking_power: 1.0,
            entered_intersection_time: None,
            distance_traveled: 0.0,
        }
    }

    pub fn get_start_position(direction: Direction) -> Point {
        match direction {
            Direction::North => Point::new(385, -30),
            Direction::South => Point::new(385, 730),
            Direction::East => Point::new(730, 385),
            Direction::West => Point::new(-30, 385),
        }
    }

    fn calculate_initial_route_points(direction: Direction, route: Route) -> Vec<Point> {
        let mut points = Vec::new();

        match direction {
            Direction::North => match route {
                Route::Right => { // right turn: to East
                    points.push(Point::new(385, 385)); // Intersection center
                    points.push(Point::new(850, 385)); // Exit to East
                }
                Route::Straight => {
                    points.push(Point::new(385, 850)); // Direct to South exit
                }
                Route::Left => { // left turn: to West
                    points.push(Point::new(385, 385)); // Intersection center
                    points.push(Point::new(-50, 385)); // Exit to West
                }
            },
            Direction::South => match route {
                Route::Right => { // right turn: to West
                    points.push(Point::new(385, 385)); // Intersection center
                    points.push(Point::new(-50, 385)); // Exit to West
                }
                Route::Straight => {
                    points.push(Point::new(385, -50)); // Direct to North exit
                }
                Route::Left => { // left turn: to East
                    points.push(Point::new(385, 385)); // Intersection center
                    points.push(Point::new(850, 385)); // Exit to East
                }
            },
            Direction::East => match route {
                Route::Right => { // right turn: to South
                    points.push(Point::new(385, 385)); // Intersection center
                    points.push(Point::new(385, 850)); // Exit to South
                }
                Route::Straight => {
                    points.push(Point::new(-50, 385)); // Direct to West exit
                }
                Route::Left => { // left turn: to North
                    points.push(Point::new(385, 385)); // Intersection center
                    points.push(Point::new(385, -50)); // Exit to North
                }
            },
            Direction::West => match route {
                Route::Right => { // right turn: to North
                    points.push(Point::new(385, 385)); // Intersection center
                    points.push(Point::new(385, -50)); // Exit to North
                }
                Route::Straight => {
                    points.push(Point::new(850, 385)); // Direct to East exit
                }
                Route::Left => { // left turn: to South
                    points.push(Point::new(385, 385)); // Intersection center
                    points.push(Point::new(385, 850)); // Exit to South
                }
            },
        }

        points
    }

    pub fn is_in_intersection(&self) -> bool {
        self.position.x >= 350 && self.position.x <= 450 &&
        self.position.y >= 350 && self.position.y <= 450
    }

    pub fn has_completed_journey(&self) -> bool {
        self.current_route_index >= self.route_points.len()
    }
}