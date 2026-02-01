use crate::types::{Vehicle, SpeedLevel, Direction, Route};
use crate::physics::PhysicsEngine;

pub struct CarController {
    min_safe_distance: f32,
    intersection_bounds: (f32, f32, f32, f32), // x, y, width, height
}

impl CarController {
    pub fn new() -> Self {
        CarController {
            min_safe_distance: 60.0, // Base safe distance in units
            intersection_bounds: (350.0, 350.0, 100.0, 100.0),
        }
    }

    pub fn update_velocity(&self, vehicle: &mut Vehicle, nearby_vehicles: &[&Vehicle]) {
        // Minimum moving speed: avoid unnecessarily creeping at very low speeds
        const MIN_MOVING_SPEED: f32 = 30.0;
        // Preserve emergency decisions: if some other system already forced a very low target,
        // don't override it here.
        let current_target = vehicle.speed_controller.target_speed;
        if current_target < 20.0 && current_target > 0.0 {
            return;
        }

        // EMERGENCY CHECK: If any vehicle is critically close AND in our path, brake hard
        for other in nearby_vehicles {
            if other.id == vehicle.id {
                continue;
            }
            let distance = PhysicsEngine::calculate_distance(vehicle.position, other.position);

            // Check if this vehicle is actually ahead of us (not behind or beside)
            let is_ahead = self.is_vehicle_ahead(vehicle, other);

            if distance < 40.0 && is_ahead {
                // Critical proximity ahead - emergency brake
                vehicle.speed_controller.set_target_speed(0.0);
                return;
            } else if distance < 40.0 {
                // Critical proximity but not ahead - slow down significantly
                vehicle.speed_controller.set_target_speed(MIN_MOVING_SPEED);
                return;
            } else if distance < 60.0 && is_ahead {
                // Very close ahead - brake hard
                vehicle.speed_controller.set_target_speed(0.0);
                return;
            } else if distance < 60.0 {
                // Very close but not directly ahead - slow down
                vehicle.speed_controller.set_target_speed(MIN_MOVING_SPEED);
                return;
            } else if distance < 80.0 && is_ahead {
                // Getting close ahead - caution
                vehicle.speed_controller.set_target_speed(MIN_MOVING_SPEED);
                return;
            }
        }

        // Calculate safe distance based on velocity (higher speed = more distance needed)
        let safe_distance = self.calculate_safe_distance(vehicle.speed_controller.get_speed());

        // Check for crossing vehicles in the intersection (perpendicular collision risk)
        if let Some((crossing_vehicle, time_to_cross)) = self.find_crossing_collision(vehicle, nearby_vehicles) {
            if time_to_cross < 1.0 {
                // Imminent collision - brake hard
                let new_speed = (crossing_vehicle.speed_controller.get_speed() * 0.3).max(5.0);
                vehicle.speed_controller.set_target_speed(new_speed);
                return; // Priority over same-lane logic
            } else if time_to_cross < 2.0 {
                // Collision likely soon - slow down significantly
                vehicle.speed_controller.set_target_speed(SpeedLevel::Slow.to_speed() * 0.5);
                return;
            }
        }

        // Find vehicles that are actually in our path (same lane or will intersect)
        // Enforce no-passing: follower never sets a target higher than the leader
        if let Some((closest_vehicle, distance)) = self.find_closest_vehicle_in_path(vehicle, nearby_vehicles) {
            let leader_speed = closest_vehicle.speed_controller.get_speed();

            // If leader is effectively stopped, we must stop and wait
            if leader_speed < 1.0 {
                vehicle.speed_controller.set_target_speed(0.0);
                return;
            }

            // Compute conservative following speeds based on distance
            if distance < safe_distance * 0.5 {
                // Very close - match or go slower than leader to avoid collision
                let new_speed = if leader_speed < MIN_MOVING_SPEED {
                    // leader is already moving very slowly; match it
                    leader_speed
                } else {
                    (leader_speed * 0.6).max(MIN_MOVING_SPEED).min(leader_speed)
                };
                vehicle.speed_controller.set_target_speed(new_speed);
            } else if distance < safe_distance {
                // Within safety distance - keep below leader speed and be cautious
                let target_speed = if leader_speed < MIN_MOVING_SPEED {
                    leader_speed
                } else {
                    (leader_speed * 0.9).min(SpeedLevel::Slow.to_speed()).max(MIN_MOVING_SPEED)
                };
                vehicle.speed_controller.set_target_speed(target_speed);
            } else if distance < safe_distance * 1.5 {
                // Approaching - aim for moderate speed but never exceed leader
                let target_speed = if leader_speed < MIN_MOVING_SPEED {
                    leader_speed
                } else {
                    (leader_speed * 0.98).min(SpeedLevel::Medium.to_speed()).max(MIN_MOVING_SPEED)
                };
                vehicle.speed_controller.set_target_speed(target_speed);
            } else {
                // Far from leader: ensure we still don't attempt to overtake by limiting
                let current_target = vehicle.speed_controller.target_speed;
                let limited = current_target.min(leader_speed);
                vehicle.speed_controller.set_target_speed(limited);
            }
            // Prevent further logic from overriding this leader-following decision
            return;
        }

        // If no nearby vehicle or crossing collision required action, set a reasonable cruising speed.
        // If we're near the intersection, be conservative and use Medium; otherwise prefer Fast.
        if !self.is_in_or_near_intersection(vehicle) {
            vehicle.speed_controller.set_target_speed(SpeedLevel::Fast.to_speed().min(vehicle.speed_controller.max_speed));
        } else {
            vehicle.speed_controller.set_target_speed(SpeedLevel::Medium.to_speed().min(vehicle.speed_controller.max_speed));
        }
    }

    /// Check for vehicles on a crossing path (perpendicular collision risk)
    fn find_crossing_collision<'a>(&self, vehicle: &Vehicle, nearby_vehicles: &[&'a Vehicle]) -> Option<(&'a Vehicle, f32)> {
        // Only check if we're in or near the intersection
        if !self.is_in_or_near_intersection(vehicle) {
            return None;
        }

        let mut most_urgent: Option<(&Vehicle, f32)> = None;

        for other in nearby_vehicles {
            if other.id == vehicle.id {
                continue;
            }

            // Skip same-direction vehicles (handled by is_in_path)
            if vehicle.direction == other.direction {
                continue;
            }

            // Skip if other vehicle is not in or near intersection
            if !self.is_in_or_near_intersection(other) {
                continue;
            }

            // Check if paths actually cross
            if !self.will_paths_cross(vehicle, other) {
                continue;
            }

            // Calculate time to potential collision point
            let time_to_cross = self.estimate_crossing_time(vehicle, other);

            if most_urgent.is_none() || time_to_cross < most_urgent.unwrap().1 {
                most_urgent = Some((other, time_to_cross));
            }
        }

        most_urgent
    }

    fn is_in_or_near_intersection(&self, vehicle: &Vehicle) -> bool {
        let margin = 80.0; // Check vehicles approaching intersection too
        let (ix, iy, iw, ih) = self.intersection_bounds;
        vehicle.position.x >= ix - margin && vehicle.position.x <= ix + iw + margin &&
        vehicle.position.y >= iy - margin && vehicle.position.y <= iy + ih + margin
    }

    fn will_paths_cross(&self, v1: &Vehicle, v2: &Vehicle) -> bool {
        // Opposite directions only conflict if one is turning left
        let are_opposite = matches!(
            (v1.direction, v2.direction),
            (Direction::North, Direction::South) |
            (Direction::South, Direction::North) |
            (Direction::East, Direction::West) |
            (Direction::West, Direction::East)
        );

        if are_opposite {
            return v1.route == Route::Left || v2.route == Route::Left;
        }

        // Perpendicular - only safe if both turning right
        if v1.route == Route::Right && v2.route == Route::Right {
            return false;
        }

        // All other perpendicular combinations can cross
        true
    }

    fn estimate_crossing_time(&self, v1: &Vehicle, v2: &Vehicle) -> f32 {
        // Estimate when both vehicles will be at the intersection center
        let intersection_center = (400.0, 400.0);

        let dist1 = ((v1.position.x - intersection_center.0).powi(2) +
                     (v1.position.y - intersection_center.1).powi(2)).sqrt();
        let dist2 = ((v2.position.x - intersection_center.0).powi(2) +
                     (v2.position.y - intersection_center.1).powi(2)).sqrt();

        let speed1 = v1.speed_controller.get_speed().max(1.0);
        let speed2 = v2.speed_controller.get_speed().max(1.0);

        let time1 = dist1 / speed1;
        let time2 = dist2 / speed2;

        // Calculate when they'll both be in the intersection zone
        // Account for the time it takes to traverse the intersection (100 units wide)
        let traverse_time1 = 100.0 / speed1;
        let traverse_time2 = 100.0 / speed2;

        // Check if their time windows in the intersection overlap
        // v1 is in intersection from time1 to time1 + traverse_time1
        // v2 is in intersection from time2 to time2 + traverse_time2
        let v1_enters = time1;
        let v1_exits = time1 + traverse_time1;
        let v2_enters = time2;
        let v2_exits = time2 + traverse_time2;

        // Check for overlap: they overlap if one enters before the other exits
        let overlap = v1_enters < v2_exits && v2_enters < v1_exits;

        if overlap {
            // Their times in intersection overlap - return the sooner arrival as urgency
            time1.min(time2)
        } else {
            // No overlap expected - but still return a value based on how close they'll be
            let time_diff = (time1 - time2).abs();
            if time_diff < 3.0 {
                // Close enough to warrant caution
                time1.min(time2) + time_diff
            } else {
                // Safely separated in time
                f32::MAX
            }
        }
    }

    fn calculate_safe_distance(&self, velocity: f32) -> f32 {
        // Safety distance increases with velocity
        // At 50 speed: 60 + 25 = 85 units
        // At 100 speed: 60 + 50 = 110 units
        // At 150 speed: 60 + 75 = 135 units
        self.min_safe_distance + velocity * 0.5
    }

    fn find_closest_vehicle_in_path<'a>(&self, vehicle: &Vehicle, nearby_vehicles: &[&'a Vehicle]) -> Option<(&'a Vehicle, f32)> {
        let mut closest: Option<(&Vehicle, f32)> = None;

        for other in nearby_vehicles {
            if other.id == vehicle.id {
                continue;
            }

            // Check if the other vehicle is actually in our path
            if !self.is_in_path(vehicle, other) {
                continue;
            }

            let distance = self.distance_to_vehicle(vehicle, other);

            if closest.is_none() || distance < closest.unwrap().1 {
                closest = Some((other, distance));
            }
        }

        closest
    }

    /// Check if another vehicle is in our path (could cause collision)
    /// Uses actual movement direction from waypoint, not spawn direction
    fn is_in_path(&self, vehicle: &Vehicle, other: &Vehicle) -> bool {
        // Get actual movement direction from current waypoint
        let waypoint = match vehicle.path.get_current_waypoint() {
            Some(wp) => wp,
            None => return false, // No waypoint, not in path
        };

        let dx = waypoint.x - vehicle.position.x;
        let dy = waypoint.y - vehicle.position.y;

        // Determine primary movement axis
        let moving_horizontally = dx.abs() > dy.abs();

        let (is_ahead, lateral_distance) = if moving_horizontally {
            // Moving primarily in X direction
            let is_ahead = if dx > 0.0 {
                // Moving right (+X), other must be to our right
                other.position.x > vehicle.position.x
            } else {
                // Moving left (-X), other must be to our left
                other.position.x < vehicle.position.x
            };
            let lateral = (other.position.y - vehicle.position.y).abs();
            (is_ahead, lateral)
        } else {
            // Moving primarily in Y direction
            let is_ahead = if dy > 0.0 {
                // Moving down (+Y), other must be below us
                other.position.y > vehicle.position.y
            } else {
                // Moving up (-Y), other must be above us
                other.position.y < vehicle.position.y
            };
            let lateral = (other.position.x - vehicle.position.x).abs();
            (is_ahead, lateral)
        };

        // Vehicle is in our path if:
        // 1. It's ahead of us in our direction of travel
        // 2. It's within our lane width (lateral distance < 25 units)
        // Lanes are at -30, 20, 70 offsets
        is_ahead && lateral_distance < 25.0
    }

    fn distance_to_vehicle(&self, vehicle: &Vehicle, other: &Vehicle) -> f32 {
        PhysicsEngine::calculate_distance(vehicle.position, other.position)
    }

    /// Check if another vehicle is ahead of us in our direction of travel
    fn is_vehicle_ahead(&self, vehicle: &Vehicle, other: &Vehicle) -> bool {
        // Get our direction of travel from waypoint
        let waypoint = match vehicle.path.get_current_waypoint() {
            Some(wp) => wp,
            None => return false,
        };

        let dx = waypoint.x - vehicle.position.x;
        let dy = waypoint.y - vehicle.position.y;

        // Vector to other vehicle
        let to_other_x = other.position.x - vehicle.position.x;
        let to_other_y = other.position.y - vehicle.position.y;

        // Dot product: positive means other is in front of us
        let dot = dx * to_other_x + dy * to_other_y;

        // Also check if within a cone in front of us (not just on the side)
        // Cross product magnitude for perpendicular distance
        let dir_len = (dx * dx + dy * dy).sqrt();
        if dir_len < 0.1 {
            return false; // We're at the waypoint
        }

        // Normalize direction
        let dir_x = dx / dir_len;
        let dir_y = dy / dir_len;

        // Project other onto our direction
        let proj = to_other_x * dir_x + to_other_y * dir_y;

        // Perpendicular distance (how far off to the side)
        let perp_dist = ((to_other_x - proj * dir_x).powi(2) +
                         (to_other_y - proj * dir_y).powi(2)).sqrt();

        // Vehicle is "ahead" if:
        // 1. It's in front of us (positive dot product / projection)
        // 2. It's within a reasonable lateral distance (same lane or crossing our path)
        dot > 0.0 && proj > 0.0 && perp_dist < 50.0
    }
}