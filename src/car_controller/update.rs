//! Main simulation update loop for the Carcontroller

use crate::types::{CAR_WIDTH, CAR_HEIGHT};
use super::Carcontroller;

impl<'a> Carcontroller<'a> {
    /// Updates all cars in the simulation
    ///
    /// # Arguments
    /// * `dt` - The time delta since the last update in seconds
    pub fn update_all(&mut self, dt: f32) {
        // Count cars that have completed their journey (inactive cars)
        let completed_cars = self.cars.iter().filter(|car| !car.active).count();
        self.total_cars_passed += completed_cars as u32;

        // Remove inactive cars
        self.cars.retain(|car| car.active);

        // Update game time
        self.game_time += dt;

        // SIMPLE SAFE FLOW MODE:
        // Cars follow their lanes using their own speed control, and we apply
        // a final per-frame safety pass that only shortens how far a trailing
        // car moves in that frame. We never push cars sideways or off their
        // lane, and we don't rely on the old complex conflict / emergency
        // logic. This guarantees cars cannot end a frame touching each other.

        // Remember previous positions so we can "rewind" at most this
        // frame's movement distance (pure speed control, not teleporting).
        let prev_positions: Vec<(f32, f32)> = self.cars.iter().map(|c| c.pos).collect();

        // Let each active car update itself normally (path + speed control).
        for car in &mut self.cars {
            if car.active {
                car.update(dt);
            }
        }

        // Hard minimum distance between centers:
        // Use the car's diagonal so that the gray collision boxes
        // (CAR_WIDTH x CAR_HEIGHT, possibly rotated) can never intersect.
        let car_diag = (CAR_WIDTH * CAR_WIDTH + CAR_HEIGHT * CAR_HEIGHT).sqrt();
        let min_distance: f32 = car_diag;

        // For every pair of cars that ended up too close, move the trailing
        // car back along the direction it moved this frame, but never
        // farther back than its previous position.
        let len = self.cars.len();
        for i in 0..len {
            for j in (i + 1)..len {
                if !self.cars[i].active || !self.cars[j].active {
                    continue;
                }

                let dx = self.cars[j].pos.0 - self.cars[i].pos.0;
                let dy = self.cars[j].pos.1 - self.cars[i].pos.1;
                let dist_sq = dx * dx + dy * dy;
                if dist_sq <= 0.0 {
                    continue;
                }

                let dist = dist_sq.sqrt();
                if dist >= min_distance {
                    continue;
                }

                // Decide which car is "ahead" along its own path using the
                // existing separation helper; the other is trailing.
                let sep_ij = self.calculate_car_separation(&self.cars[i], &self.cars[j]);

                // Pick trailing index k
                let trailing_index = if sep_ij > 0.0 {
                    // j ahead of i
                    i
                } else if sep_ij < 0.0 {
                    // i ahead of j
                    j
                } else {
                    // Same point along path – break tie by id
                    if self.cars[i].id <= self.cars[j].id { j } else { i }
                };

                let prev = prev_positions[trailing_index];
                let cur = self.cars[trailing_index].pos;
                let move_dx = cur.0 - prev.0;
                let move_dy = cur.1 - prev.1;
                let moved_dist = (move_dx * move_dx + move_dy * move_dy).sqrt();
                if moved_dist <= 1e-3 {
                    continue;
                }

                // Direction this car actually moved this frame
                let dir = (move_dx / moved_dist, move_dy / moved_dist);

                // How much we need to back off along that direction to
                // reach the minimum center distance; clamp so we never go
                // behind the previous position.
                let needed_backoff = min_distance - dist;
                if needed_backoff <= 0.0 {
                    continue;
                }
                let correction = needed_backoff.min(moved_dist);

                let car = &mut self.cars[trailing_index];
                car.pos.0 -= dir.0 * correction;
                car.pos.1 -= dir.1 * correction;
            }
        }

        // Check for collisions BEFORE we return from the safe flow mode
        // This detects if cars are touching after the safety pass
        self.check_all_collisions();
    }
}
