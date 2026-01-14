pub mod car_controller;
pub mod train;

pub use car_controller::AICarController;
#[allow(unused_imports)]
pub use train::{train_model, load_model};

// Re-export the RL intersection manager and other AI components
use ggez::glam::Vec2;
use crate::types::{Vehicle, Direction};

#[derive(Debug, Clone)]
pub struct CarState {
    #[allow(dead_code)]
    pub id: u32,
    #[allow(dead_code)]
    pub position: Vec2,
    pub speed: f32,
    #[allow(dead_code)]
    pub direction: Direction,
}

#[derive(Debug, Clone)]
pub struct Grid {
    pub cells: Vec<Vec<bool>>, // Occupancy grid
    pub width: usize,
    pub height: usize,
}

impl Grid {
    pub fn new(width: usize, height: usize) -> Self {
        Grid {
            cells: vec![vec![false; width]; height],
            width,
            height,
        }
    }

    pub fn set_occupied(&mut self, x: usize, y: usize, occupied: bool) {
        if x < self.width && y < self.height {
            self.cells[y][x] = occupied;
        }
    }

    #[allow(dead_code)]
    pub fn is_occupied(&self, x: usize, y: usize) -> bool {
        if x < self.width && y < self.height {
            self.cells[y][x]
        } else {
            false
        }
    }
}

#[derive(Debug, Clone)]
pub struct State {
    // Intersection state
    #[allow(dead_code)]
    pub intersection_occupancy: Grid,  // Grid representation of intersection
    pub approaching_cars: Vec<CarState>,  // Cars about to enter

    // Traffic conditions
    pub traffic_density: [f32; 4],  // One value per direction (N, S, E, W)
    pub average_speeds: [f32; 4],   // Average speed per direction

    // Current phase timing
    #[allow(dead_code)]
    pub time_since_last_phase: f32,
    pub close_calls: u32,
}

impl State {
    pub fn observe(vehicles: &[Vehicle], intersection_bounds: (i32, i32, u32, u32)) -> Self {
        let mut intersection_occupancy = Grid::new(10, 10); // 10x10 grid for simplicity
        let mut approaching_cars = Vec::new();
        let mut traffic_density = [0.0; 4];
        let mut average_speeds = [0.0; 4];
        let mut speed_counts = [0; 4];

        // Populate intersection occupancy grid
        for vehicle in vehicles {
            let grid_x = ((vehicle.position.x - intersection_bounds.0 as f32) / intersection_bounds.2 as f32 * 10.0) as usize;
            let grid_y = ((vehicle.position.y - intersection_bounds.1 as f32) / intersection_bounds.3 as f32 * 10.0) as usize;
            intersection_occupancy.set_occupied(grid_x, grid_y, true);

            // Check if approaching
            if vehicle.is_at_intersection_entry() {
                approaching_cars.push(CarState {
                    id: vehicle.id,
                    position: vehicle.position,
                    speed: vehicle.speed_controller.get_speed(),
                    direction: vehicle.direction,
                });
            }

            // Calculate traffic density per direction
            let dir_index = match vehicle.direction {
                Direction::North => 0,
                Direction::South => 1,
                Direction::East => 2,
                Direction::West => 3,
            };
            traffic_density[dir_index] += 1.0;
            average_speeds[dir_index] += vehicle.speed_controller.get_speed();
            speed_counts[dir_index] += 1;
        }

        // Calculate average speeds
        for i in 0..4 {
            if speed_counts[i] > 0 {
                average_speeds[i] /= speed_counts[i] as f32;
            }
        }

        State {
            intersection_occupancy,
            approaching_cars,
            traffic_density,
            average_speeds,
            time_since_last_phase: 0.0,
            close_calls: 0,
        }
    }
}

#[derive(Debug, Clone)]
pub enum Action {
    // Traffic light style controls
    SetGreen(Direction, f32), // Direction, duration
    #[allow(dead_code)]
    SetYellow(Direction, f32),
    #[allow(dead_code)]
    SetRed(Direction, f32),

    // Direct vehicle control (for AVs)
    #[allow(dead_code)]
    AdjustSpeed(u32, f32), // Car ID, new speed
    #[allow(dead_code)]
    ChangeLane(u32, usize), // Car ID, new lane
}

pub struct RLIntersectionManager {
    replay_buffer: ReplayBuffer,
    last_action: Option<Action>,
}

impl RLIntersectionManager {
    pub fn new() -> Self {
        RLIntersectionManager {
            replay_buffer: ReplayBuffer::new(1000),
            last_action: None,
        }
    }

    pub fn decide_action(&self, state: &State) -> Action {
        // Simple rule-based decision: choose direction with highest traffic density
        let max_density_idx = state.traffic_density.iter().enumerate()
            .max_by(|a, b| a.1.partial_cmp(b.1).unwrap()).unwrap().0;

        let direction = match max_density_idx {
            0 => Direction::North,
            1 => Direction::South,
            2 => Direction::East,
            _ => Direction::West,
        };

        Action::SetGreen(direction, 10.0)
    }

    pub fn update_model(&mut self, state: &State, action: &Action, reward: f32, next_state: &State) {
        let experience = Experience {
            state: state.clone(),
            action: action.clone(),
            reward,
            next_state: next_state.clone(),
            done: false,
        };

        self.replay_buffer.push(experience);
        self.last_action = Some(action.clone());

        const BATCH_SIZE: usize = 32;
        if self.replay_buffer.len() >= BATCH_SIZE {
            self.train_on_batch();
        }
    }

    fn train_on_batch(&mut self) {
        println!("RL Training on batch...");
    }

    pub fn calculate_reward(&self, _old_state: &State, new_state: &State, action: &Action) -> f32 {
        let mut reward = 0.0;

        // Reward for keeping traffic moving
        reward += new_state.average_speeds.iter().sum::<f32>() * 0.1;

        // Penalize stops
        for car_state in &new_state.approaching_cars {
            if car_state.speed < 0.1 {
                reward -= 0.5;
            }
        }

        // Penalize close calls
        reward -= new_state.close_calls as f32 * 10.0;

        // Small penalty for changing actions too frequently
        if let Some(last_action) = &self.last_action {
            if std::mem::discriminant(last_action) != std::mem::discriminant(action) {
                reward -= 0.1;
            }
        }

        reward
    }
}

#[derive(Debug, Clone)]
pub struct Experience {
    #[allow(dead_code)]
    pub state: State,
    #[allow(dead_code)]
    pub action: Action,
    #[allow(dead_code)]
    pub reward: f32,
    #[allow(dead_code)]
    pub next_state: State,
    #[allow(dead_code)]
    pub done: bool,
}

#[derive(Debug)]
pub struct ReplayBuffer {
    experiences: Vec<Experience>,
    capacity: usize,
}

impl ReplayBuffer {
    pub fn new(capacity: usize) -> Self {
        ReplayBuffer {
            experiences: Vec::with_capacity(capacity),
            capacity,
        }
    }

    pub fn push(&mut self, experience: Experience) {
        if self.experiences.len() >= self.capacity {
            self.experiences.remove(0);
        }
        self.experiences.push(experience);
    }

    pub fn len(&self) -> usize {
        self.experiences.len()
    }
}