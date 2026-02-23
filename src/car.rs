// Car entity with movement and collision tracking

use crate::collision::Hitbox;
use crate::path::{Path, Waypoint};
use crate::speed_controller::SpeedController;
use crate::types::{CollisionStatus, WarningState, NEAR_MISS_RADIUS};

#[derive(Debug)]
pub struct Car {
    pub id: u32,
    pub pos: (f32, f32),
    pub path: Path,
    pub speed_controller: SpeedController,
    pub active: bool,
    pub texture_index: usize,
    pub s_now: f32,
    pub s_target: f32,
    pub t_target: f32,
    pub kp: f32,
    pub near_miss_count: u32,
    pub collision_count: u32,
    pub is_colliding: bool,
    pub is_near_miss: bool,
    pub is_yielding: bool,
    pub intersection_entry_time: f32,
    pub warning_state: WarningState,
    pub emergency_brake_active: bool,
    pub has_passed_intersection: bool,
    pub distance_traveled: f32,
}

impl Car {
    pub fn new(id: u32, start_pos: (f32, f32), path: Path, initial_speed: f32, texture_index: usize) -> Self {
        Self {
            id,
            pos: start_pos,
            path,
            speed_controller: SpeedController::new(initial_speed),
            active: true,
            texture_index,
            s_now: 0.0,
            s_target: 150.0,
            t_target: 5.0,
            kp: 0.8,
            near_miss_count: 0,
            collision_count: 0,
            is_colliding: false,
            is_near_miss: false,
            is_yielding: false,
            intersection_entry_time: 0.0,
            warning_state: WarningState::None,
            emergency_brake_active: false,
            has_passed_intersection: false,
            distance_traveled: 0.0,
        }
    }

    // Check if car is at a white line stop point
    fn is_at_white_line(&self, target: &Waypoint) -> bool {
        let white_line_positions = [
            (400.0, 240.0, 400.0, 560.0),
            (400.0, 400.0, 800.0, 400.0),
            (400.0, 400.0, 0.0, 400.0),
            (400.0, 560.0, 400.0, 800.0),
        ];

        for line in &white_line_positions {
            if let Some((ix, iy)) = Self::line_intersection(
                self.pos.0, self.pos.1, target.x, target.y,
                line.0, line.1, line.2, line.3
            ) {
                let dx = ix - self.pos.0;
                let dy = iy - self.pos.1;
                return (dx * dx + dy * dy).sqrt() < 5.0;
            }
        }
        false
    }

    fn line_intersection(x1: f32, y1: f32, x2: f32, y2: f32,
                        x3: f32, y3: f32, x4: f32, y4: f32) -> Option<(f32, f32)> {
        let denominator = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
        if denominator.abs() < 1e-10 {
            return None;
        }

        let t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denominator;
        let u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denominator;

        if t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0 {
            Some((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
        } else {
            None
        }
    }

    pub fn update(&mut self, dt: f32) {
        if !self.active || self.path.is_complete() {
            return;
        }

        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();

            if distance < 5.0 {
                if !self.path.advance_to_next() {
                    self.active = false;
                    return;
                }
            } else {
                if self.is_at_white_line(target) {
                    self.speed_controller.v_target = 0.0;
                }

                self.speed_controller.update_with_yield(dt, self.warning_state);
                let move_distance = self.speed_controller.get_speed() * dt;

                let move_ratio = if self.speed_controller.v_target == 0.0 {
                    let target_distance = (target.x - self.pos.0).powi(2) + (target.y - self.pos.1).powi(2);
                    if move_distance.powi(2) >= target_distance {
                        self.speed_controller.v_target = 0.0;
                        1.0
                    } else {
                        move_distance / distance
                    }
                } else {
                    (move_distance / distance).min(1.0)
                };

                let distance_moved = move_ratio * distance;
                self.s_now += distance_moved;
                self.distance_traveled += distance_moved;

                self.pos.0 += dx * move_ratio;
                self.pos.1 += dy * move_ratio;
            }

            // Time-to-target controller
            let ds = (self.s_target - self.s_now).max(0.001);
            let current_speed = self.speed_controller.get_speed();
            let t_pred = ds / current_speed.max(0.001);
            let e = t_pred - self.t_target;

            let v_adjustment = -self.kp * e;
            let new_v_target = self.speed_controller.v_target + v_adjustment;
            self.speed_controller.v_target = new_v_target.max(self.speed_controller.v_min).min(self.speed_controller.v_max);

            if self.s_now >= self.s_target {
                self.s_target += 150.0;
                self.t_target += 150.0 / 150.0;
            }
        }
    }

    pub fn get_collision_hitbox(&self) -> Hitbox {
        let rotation = self.get_rotation();
        Hitbox::from_car_position(self.pos, rotation)
    }

    pub fn get_radar_hitbox(&self) -> Hitbox {
        let rotation = self.get_rotation();
        if self.is_in_intersection() {
            Hitbox::from_car_radar_intersection(self.pos, rotation)
        } else {
            Hitbox::from_car_radar(self.pos, rotation)
        }
    }

    fn get_rotation(&self) -> f32 {
        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();

            if distance > 0.0 {
                let direction = (dx / distance, dy / distance);

                if direction.0 > 0.0 && direction.1.abs() < 0.5 {
                    std::f32::consts::PI / 2.0
                } else if direction.0 < 0.0 && direction.1.abs() < 0.5 {
                    3.0 * std::f32::consts::PI / 2.0
                } else if direction.1 > 0.0 && direction.0.abs() < 0.5 {
                    0.0
                } else if direction.1 < 0.0 && direction.0.abs() < 0.5 {
                    std::f32::consts::PI
                } else {
                    dy.atan2(dx)
                }
            } else {
                0.0
            }
        } else {
            0.0
        }
    }

    pub fn distance_to_position(&self, other_pos: (f32, f32)) -> f32 {
        let dx = self.pos.0 - other_pos.0;
        let dy = self.pos.1 - other_pos.1;
        (dx * dx + dy * dy).sqrt()
    }

    pub fn is_in_intersection(&self) -> bool {
        let intersection_min_x = 260.0;
        let intersection_max_x = 540.0;
        let intersection_min_y = 288.0;
        let intersection_max_y = 560.0;

        self.pos.0 >= intersection_min_x &&
        self.pos.0 <= intersection_max_x &&
        self.pos.1 >= intersection_min_y &&
        self.pos.1 <= intersection_max_y
    }

    pub fn check_collision(car1: &Car, car2: &Car) -> CollisionStatus {
        if car1.id == car2.id {
            return CollisionStatus::None;
        }

        if !car1.active || !car2.active {
            return CollisionStatus::None;
        }

        let car1_hitbox = car1.get_collision_hitbox();
        let car2_hitbox = car2.get_collision_hitbox();

        if car1_hitbox.sat_intersect(&car2_hitbox) {
            return CollisionStatus::Collision;
        }

        let dx = car1.pos.0 - car2.pos.0;
        let dy = car1.pos.1 - car2.pos.1;
        let distance = (dx * dx + dy * dy).sqrt();

        if distance < NEAR_MISS_RADIUS {
            CollisionStatus::NearMiss
        } else {
            CollisionStatus::None
        }
    }
}
