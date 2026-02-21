//! Car spawning logic for the Carcontroller

use crate::car::Car;
use crate::types::Direction;
use super::Carcontroller;

impl<'a> Carcontroller<'a> {
    /// Adds a new car to the simulation if there's room
    ///
    /// # Arguments
    /// * `car` - The car to add to the simulation
    fn add_car(&mut self, car: Car) {
        if self.cars.len() < self.max_cars {
            self.cars.push(car);
        }
    }

    /// Spawns a new car in the specified direction if conditions are met
    ///
    /// # Arguments
    /// * `direction` - The direction from which the car will enter the intersection
    pub fn spawn_car_in_direction(&mut self, direction: Direction) {
        // Check if we've reached the maximum number of cars
        if self.cars.len() >= self.max_cars {
            return;
        }

        // Enforce spawn rate limiting
        let now = std::time::Instant::now();
        if let Some(last) = self.last_spawn_instant {
            if now.duration_since(last) < self.min_spawn_interval {
                return;
            }
        }

        // Get the appropriate lane for this car
        if let Some(lanes) = self.lanes.get(&direction) {
            // Distribute cars across available lanes (3 lanes per direction)
            let lane_index = (self.next_car_id as usize) % 3;
            let path = lanes[lane_index].clone();

            // Get starting position from the first waypoint
            let start_pos = (path.waypoints()[0].x, path.waypoints()[0].y);
            // Check if spawn position is too close to existing cars
            let mut spawn_safe = true;
            for existing_car in &self.cars {
                if existing_car.active {
                    let dx = start_pos.0 - existing_car.pos.0;
                    let dy = start_pos.1 - existing_car.pos.1;
                    let distance = (dx * dx + dy * dy).sqrt();
                    if distance < 100.0 { // Keep 100px away from existing cars
                        spawn_safe = false;
                        break;
                    }
                }
            }

            if !spawn_safe {
                return; // Don't spawn - too close to existing cars
            }

            // Randomly select texture (0, 1, or 2)
            let texture_index = (self.next_car_id as usize) % 3;
            // Create new car with initial speed of 150.0 (faster but controlled)
            let car = Car::new(self.next_car_id, start_pos, path, 150.0, texture_index);

            // Add the car and update state
            self.add_car(car);
            self.last_spawn_instant = Some(now);
            self.next_car_id += 1;
        }
    }

    /// Spawns a new car in a random direction
    ///
    /// The direction is determined based on the next car ID to ensure even distribution
    pub fn spawn_car_random(&mut self) {
        let directions = [
            Direction::North,
            Direction::South,
            Direction::East,
            Direction::West
        ];

        // Use car ID to determine direction for predictable distribution
        let direction = directions[self.next_car_id as usize % directions.len()];

        // Only spawn one car at a time - no continuous spawning
        self.spawn_car_in_direction(direction);
    }
}
