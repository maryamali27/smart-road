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
    pub position: Point,
    pub speed_controller: SpeedController,
    pub direction: Direction,
    pub route: Route,
    pub lane: usize, // 0, 1, 2 for left, straight, right
    pub size: (u32, u32),
    pub start_time: f64,
    pub end_time: Option<f64>,
    pub route_points: Vec<Point>,
    pub current_route_index: usize,
    pub safety_distance: f32,
    pub entered_intersection_time: Option<f64>,
    pub distance_traveled: f32,
}

impl Vehicle {
    pub fn new(id: u32, direction: Direction, route: Route, lane: usize, start_time: f64) -> Self {
        let route_points = Self::calculate_initial_route_points(direction, route, lane);
        let speed_controller = SpeedController::new(30.0, 150.0, 20.0, 50.0); // Normal: 100-150, Yielding: 30-70

        Vehicle {
            id,
            position: Self::get_start_position_with_lane(direction, lane),
            speed_controller,
            direction,
            route,
            lane,
            size: (30, 20),
            start_time,
            end_time: None,
            route_points,
            current_route_index: 0,
            safety_distance: 80.0,
            entered_intersection_time: None,
            distance_traveled: 0.0,
        }
    }

    pub fn get_start_position_with_lane(direction: Direction, lane: usize) -> Point {
        let base_pos = match direction {
            Direction::North => Point::new(385, -30),
            Direction::South => Point::new(385, 730),
            Direction::East => Point::new(730, 385),
            Direction::West => Point::new(-30, 385),
        };
        let offset = match direction {
            Direction::North | Direction::South => {
                // Horizontal lanes: offset x
                let lane_offset = (lane as i32 - 1) * 40; // lane 0: -40, 1:0, 2:40
                Point::new(base_pos.x + lane_offset, base_pos.y)
            }
            Direction::East | Direction::West => {
                // Vertical lanes: offset y
                let lane_offset = (lane as i32 - 1) * 40;
                Point::new(base_pos.x, base_pos.y + lane_offset)
            }
        };
        offset
    }

    fn calculate_initial_route_points(direction: Direction, route: Route, lane: usize) -> Vec<Point> {
        let mut points = Vec::new();

        match direction {
            Direction::North => match route {
                Route::Right => { // right turn: to East, curve right
                    points.push(Point::new(385, 350)); // Approach
                    points.push(Point::new(420, 385)); // Turn point
                    points.push(Point::new(850, 385)); // Exit to East
                }
                Route::Straight => {
                    points.push(Point::new(385, 850)); // Direct to South exit
                }
                Route::Left => { // left turn: to West, curve left
                    points.push(Point::new(385, 350)); // Approach
                    points.push(Point::new(350, 385)); // Turn point
                    points.push(Point::new(-50, 385)); // Exit to West
                }
            },
            Direction::South => match route {
                Route::Right => { // right turn: to West, curve right
                    points.push(Point::new(385, 420)); // Approach
                    points.push(Point::new(350, 385)); // Turn point
                    points.push(Point::new(-50, 385)); // Exit to West
                }
                Route::Straight => {
                    points.push(Point::new(385, -50)); // Direct to North exit
                }
                Route::Left => { // left turn: to East, curve left
                    points.push(Point::new(385, 420)); // Approach
                    points.push(Point::new(420, 385)); // Turn point
                    points.push(Point::new(850, 385)); // Exit to East
                }
            },
            Direction::East => match route {
                Route::Right => { // right turn: to South, curve right
                    points.push(Point::new(420, 385)); // Approach
                    points.push(Point::new(385, 420)); // Turn point
                    points.push(Point::new(385, 850)); // Exit to South
                }
                Route::Straight => {
                    points.push(Point::new(-50, 385)); // Direct to West exit
                }
                Route::Left => { // left turn: to North, curve left
                    points.push(Point::new(420, 385)); // Approach
                    points.push(Point::new(385, 350)); // Turn point
                    points.push(Point::new(385, -50)); // Exit to North
                }
            },
            Direction::West => match route {
                Route::Right => { // right turn: to North, curve right
                    points.push(Point::new(350, 385)); // Approach
                    points.push(Point::new(385, 350)); // Turn point
                    points.push(Point::new(385, -50)); // Exit to North
                }
                Route::Straight => {
                    points.push(Point::new(850, 385)); // Direct to East exit
                }
                Route::Left => { // left turn: to South, curve left
                    points.push(Point::new(350, 385)); // Approach
                    points.push(Point::new(385, 420)); // Turn point
                    points.push(Point::new(385, 850)); // Exit to South
                }
            },
        }

        // Apply lane offset
        let offset = match direction {
            Direction::North | Direction::South => (lane as i32 - 1) * 60,
            Direction::East | Direction::West => (lane as i32 - 1) * 60,
        };
        for point in &mut points {
            match direction {
                Direction::North | Direction::South => point.x += offset,
                Direction::East | Direction::West => point.y += offset,
            }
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

    pub fn is_at_intersection_entry(&self) -> bool {
        match self.direction {
            Direction::North => self.position.y >= 340 && self.position.y <= 350,
            Direction::South => self.position.y <= 420 && self.position.y >= 410,
            Direction::East => self.position.x <= 420 && self.position.x >= 410,
            Direction::West => self.position.x >= 340 && self.position.x <= 350,
        }
    }
}