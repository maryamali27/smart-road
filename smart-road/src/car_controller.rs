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
        // EMERGENCY CHECK: If any vehicle is critically close, brake hard regardless of direction
        for other in nearby_vehicles {
            if other.id == vehicle.id {
                continue;
            }
            let distance = PhysicsEngine::calculate_distance(vehicle.position, other.position);
            if distance < 40.0 {
                // Critical proximity - emergency brake
                vehicle.speed_controller.set_target_speed(5.0);
                return;
            } else if distance < 60.0 {
                // Very close - brake significantly
                vehicle.speed_controller.set_target_speed(15.0);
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
        if let Some((closest_vehicle, distance)) = self.find_closest_vehicle_in_path(vehicle, nearby_vehicles) {
            if distance < safe_distance * 0.5 {
                // Very close - brake hard but maintain minimum creep speed to avoid deadlock
                let leader_speed = closest_vehicle.speed_controller.get_speed();
                let new_speed = (leader_speed * 0.5).max(10.0); // Minimum 10 to keep moving
                vehicle.speed_controller.set_target_speed(new_speed);
            } else if distance < safe_distance {
                // Within safety distance - match speed or slow down, but keep moving
                let target_speed = closest_vehicle.speed_controller.get_speed().min(SpeedLevel::Slow.to_speed()).max(15.0);
                vehicle.speed_controller.set_target_speed(target_speed);
            } else if distance < safe_distance * 1.5 {
                // Approaching - slow down gradually
                vehicle.speed_controller.set_target_speed(SpeedLevel::Medium.to_speed());
            }
            // If farther than 1.5x safe distance, don't change speed (let other logic handle it)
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

        // If they'll arrive at similar times, collision is likely
        // Return the minimum of the two times as urgency measure
        let time_diff = (time1 - time2).abs();

        if time_diff < 1.5 {
            // They'll be at center around the same time - urgent!
            time1.min(time2)
        } else {
            // One will clear before the other arrives
            f32::MAX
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
        // 2. It's within our lane width (lateral distance < lane width)
        // Lane width is about 60 units (30 offset between lanes), use 40 for tighter tolerance
        is_ahead && lateral_distance < 40.0
    }

    fn distance_to_vehicle(&self, vehicle: &Vehicle, other: &Vehicle) -> f32 {
        PhysicsEngine::calculate_distance(vehicle.position, other.position)
    }
}