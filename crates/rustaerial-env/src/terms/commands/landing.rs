use rustaerial_math::{Real, Vec3};

use super::{Place, vector};
use crate::registry::Command;
use crate::terms::write;
use crate::{Draw, EnvError, Field, Settings, Setup, View};

/// The place where the vehicle should stand: that of the origin of its body then.
///
/// It stands if it touches the ground or a thing on it, is slow, does not turn, is upright,
/// and is near that place. All must hold at the end of an action.
pub(super) struct Landing<T> {
    place: Place<T>,
    radius: T,
    most_speed: T,
    most_turn_rate: T,
    /// The cosine of the largest tilt.
    least_up: T,
    hold: T,
    action_time: T,
}

impl<T: Real> Landing<T> {
    pub fn new(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let place = Place::read(settings, [0.0, 0.0, 0.0])?;
        let mut positive = |name, default| settings.positive(name, default).map(T::from_f64);
        let radius = positive("radius", 0.5)?;
        let most_speed = positive("most_speed", 0.1)?;
        let most_turn_rate = positive("most_turn_rate", 0.2)?;
        let hold = positive("hold", 0.5)?;
        let tilt = settings.within("most_tilt", 0.2, [0.0, 3.0])?;
        let action_time = T::from_f64(setup.action_time);
        let least_up = T::from_f64(tilt.cos());
        Ok(Self { place, radius, most_speed, most_turn_rate, least_up, hold, action_time })
    }

    fn stands(&self, view: &View<'_, T>, target: Vec3<T>) -> bool {
        let touch = view.touch();
        touch.world
            && touch.is_now
            && view.velocity().norm() <= self.most_speed
            && view.turn_rate().norm() <= self.most_turn_rate
            && view.up().z >= self.least_up
            && (view.position() - target).norm() <= self.radius
    }
}

impl<T: Real> Command<T> for Landing<T> {
    fn fields(&self) -> Vec<Field> {
        let rest = [Field::new("standing", "s"), Field::new("landed", "1")];
        vector("", "", "m").into_iter().chain(rest).collect()
    }

    fn start(&self, view: &View<'_, T>, _: &mut Draw, values: &mut [T]) {
        write(self.place.of(view), &mut values[..3]);
    }

    fn update(&self, view: &View<'_, T>, _: &mut Draw, values: &mut [T]) {
        let target = Vec3::new(values[0], values[1], values[2]);
        values[3] = if self.stands(view, target) { values[3] + self.action_time } else { T::ZERO };
        // Half an action, so that rounding of the sum does not matter.
        let is_long = values[3] > self.hold - self.action_time * T::HALF;
        values[4] = if is_long { T::ONE } else { T::ZERO };
    }
}
