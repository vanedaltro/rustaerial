use rustaerial_math::{Real, Vec3};

use super::{Place, beside, spread, vector};
use crate::registry::Command;
use crate::terms::write;
use crate::{Distribution, Draw, EnvError, Field, Settings, Setup, View};

/// A level grid with a place for each vehicle, row after row. In every episode it points
/// another way and moves straight on.
pub(super) struct Formation<T> {
    /// The middle of the grid at the start.
    middle: Place<T>,
    spread: [T; 3],
    /// How far each vehicle is from the middle if the grid points to +x.
    places: Vec<Vec3<T>>,
    heading: Distribution,
    speed: Distribution,
    action_time: f64,
}

impl<T: Real> Formation<T> {
    pub fn new(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let middle = Place::read(settings, [0.0, 0.0, 1.0])?;
        let spread = spread(settings)?;
        let count = u32::try_from(setup.vehicles.len()).unwrap_or(u32::MAX);
        let nearly_square = f64::from(count).sqrt().ceil();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "at most 16")]
        let columns = settings.whole("columns", nearly_square as u32, [1, count])?;
        let spacing = settings.positive("spacing", 1.0)?;
        let half_turn = std::f64::consts::PI;
        let heading = Distribution::read(settings, "heading", 0.0, [-half_turn, half_turn])?;
        let speed = Distribution::read(settings, "speed", 0.0, [0.0, 1e6])?;
        let from_middle = |number: u32, count: u32| {
            T::from_f64((f64::from(number) - f64::from(count - 1) / 2.0) * spacing)
        };
        let rows = count.div_ceil(columns);
        let place = |agent: u32| {
            let (row, column) = (agent / columns, agent % columns);
            // The first row flies ahead.
            Vec3::new(-from_middle(row, rows), from_middle(column, columns), T::ZERO)
        };
        let places = (0..count).map(place).collect();
        Ok(Self { middle, spread, places, heading, speed, action_time: setup.action_time })
    }

    fn write(&self, view: &View<'_, T>, draw: &Draw, values: &mut [T]) {
        // The same numbers for all vehicles and for all moments of an episode.
        let mut draw = draw.for_vehicle(0).for_action(0);
        // Seen from the first vehicle, if the place is meant from a start.
        let middle = beside(self.middle.of(&view.of(0)), self.spread, &mut draw);
        let (sin, cos) = self.heading.draw::<T>(&mut draw).sin_cos();
        let velocity = Vec3::new(cos, sin, T::ZERO) * self.speed.draw::<T>(&mut draw);
        let time = T::from_f64(f64::from(view.actions_made) * self.action_time);
        let own = self.places[view.agent];
        let turned = Vec3::new(cos * own.x - sin * own.y, sin * own.x + cos * own.y, T::ZERO);
        write(middle + turned + velocity * time, &mut values[..3]);
        write(velocity, &mut values[3..]);
    }
}

impl<T: Real> Command<T> for Formation<T> {
    fn fields(&self) -> Vec<Field> {
        vector("", "", "m").into_iter().chain(vector("velocity_", "", "m/s")).collect()
    }

    fn start(&self, view: &View<'_, T>, draw: &mut Draw, values: &mut [T]) {
        self.write(view, draw, values);
    }

    fn update(&self, view: &View<'_, T>, draw: &mut Draw, values: &mut [T]) {
        self.write(view, draw, values);
    }
}
