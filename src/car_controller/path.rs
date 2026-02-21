use super::Carcontroller;
use crate::car::Car;

impl<'a> Carcontroller<'a> {
    // Calculate separation between two cars (returns signed distance)
    // Positive = car2 is ahead of car1, Negative = car2 is behind
    pub(crate) fn calculate_car_separation(&self, car1: &Car, car2: &Car) -> f32 {
        let dx = car2.pos.0 - car1.pos.0;
        let dy = car2.pos.1 - car1.pos.1;
        let distance = (dx * dx + dy * dy).sqrt();

        if let Some(target1) = car1.path.get_current_target() {
            let dx1 = target1.x - car1.pos.0;
            let dy1 = target1.y - car1.pos.1;
            let dist1 = (dx1 * dx1 + dy1 * dy1).sqrt();

            if dist1 > 0.0 {
                let direction1 = (dx1 / dist1, dy1 / dist1);
                let to_car2 = (dx / distance, dy / distance);
                let dot_product = direction1.0 * to_car2.0 + direction1.1 * to_car2.1;
                distance * dot_product
            } else {
                distance
            }
        } else {
            distance
        }
    }
}
