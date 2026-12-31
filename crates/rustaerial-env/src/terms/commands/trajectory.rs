use rustaerial_math::{Real, Vec3};

use super::{Place, vector};
use crate::registry::Command;
use crate::terms::write;
use crate::{Distribution, Draw, EnvError, Field, Settings, Setup, View};

/// The most points ahead that a policy can see.
const MOST_AHEAD: u32 = 32;

/// A point that moves along a level curve. The curve begins at the given place with a random
/// phase, so that every part of it comes first in some episodes.
///
/// The figure eight is the lemniscate of Gerono: `x = r sin(a)`, `y = r sin(a) cos(a)`.
pub(super) struct Trajectory<T> {
    place: Place<T>,
    is_eight: bool,
    radius: Distribution,
    speed: Distribution,
    ahead: u32,
    /// The time between two points ahead.
    spacing: f64,
    action_time: f64,
}

/// What was drawn for an episode.
struct Course<T> {
    radius: T,
    phase: f64,
    /// In rad/s, negative the other way round.
    turning: f64,
}

impl<T: Real> Trajectory<T> {
    pub fn new(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let place = Place::read(settings, [0.0, 0.0, 1.0])?;
        let shapes = ["figure_eight", "circle"];
        let is_eight = settings.choice("shape", Some("figure_eight"), &shapes)? == 0;
        let radius = Distribution::read(settings, "radius", [1.0, 2.0], [0.01, 1e6])?;
        let speed = Distribution::read(settings, "speed", [0.5, 2.0], [0.0, 1e6])?;
        let ahead = settings.whole("ahead", 5, [0, MOST_AHEAD])?;
        let spacing = settings.positive("spacing", 0.1)?;
        let action_time = setup.action_time;
        Ok(Self { place, is_eight, radius, speed, ahead, spacing, action_time })
    }

    /// The same for all moments of an episode.
    fn course(&self, draw: &Draw) -> Course<T> {
        let mut draw = draw.for_action(0);
        let radius: f64 = self.radius.draw(&mut draw);
        let speed: f64 = self.speed.draw(&mut draw);
        let phase = std::f64::consts::TAU * draw.uniform([0.0, 1.0]);
        let sign = if draw.uniform([0.0, 1.0]) < 0.5 { -1.0 } else { 1.0 };
        // `speed` is the greatest on the curve, which the eight has in its middle.
        let turning = sign * speed / if self.is_eight { radius * 2.0_f64.sqrt() } else { radius };
        Course { radius: T::from_f64(radius), phase, turning }
    }

    /// Where the point is from the middle of the curve, and its velocity.
    fn at(&self, course: &Course<T>, time: f64) -> (Vec3<T>, Vec3<T>) {
        // Whole turns would only cost digits.
        let angle = (course.phase + course.turning * time) % std::f64::consts::TAU;
        let (sin, cos) = T::from_f64(angle).sin_cos();
        let (place, change) = if self.is_eight {
            ((sin, sin * cos), (cos, cos * cos - sin * sin))
        } else {
            ((cos, sin), (-sin, cos))
        };
        let vector = |(x, y): (T, T), size: T| Vec3::new(x * size, y * size, T::ZERO);
        let speed = course.radius * T::from_f64(course.turning);
        (vector(place, course.radius), vector(change, speed))
    }

    fn write(&self, view: &View<'_, T>, draw: &Draw, values: &mut [T]) {
        let course = self.course(draw);
        let time = f64::from(view.actions_made) * self.action_time;
        let start = self.place.of(view) - self.at(&course, 0.0).0;
        let (position, velocity) = self.at(&course, time);
        write(start + position, &mut values[..3]);
        write(velocity, &mut values[3..6]);
        for (number, values) in (1..=self.ahead).zip(values[6..].chunks_mut(3)) {
            let time = time + f64::from(number) * self.spacing;
            write(start + self.at(&course, time).0, values);
        }
    }
}

impl<T: Real> Command<T> for Trajectory<T> {
    fn fields(&self) -> Vec<Field> {
        let ahead = (1..=self.ahead).flat_map(|number| vector("", &number.to_string(), "m"));
        vector("", "", "m").into_iter().chain(vector("velocity_", "", "m/s")).chain(ahead).collect()
    }

    fn start(&self, view: &View<'_, T>, draw: &mut Draw, values: &mut [T]) {
        self.write(view, draw, values);
    }

    fn update(&self, view: &View<'_, T>, draw: &mut Draw, values: &mut [T]) {
        self.write(view, draw, values);
    }
}
