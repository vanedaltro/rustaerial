//! The air at a place and a moment. Everything that air acts on asks here.
//!
//! [`rustaerial_model::air`] has the numbers, and explains what a copy keeps. Each topic has its
//! own file here and there.

pub(crate) mod atmosphere;
mod downburst;
mod field;
mod filter;
mod gust;
mod shear;
mod strength;
mod turbulence;

use rustaerial_math::{Real, Vec3};
use rustaerial_model::StageInput;
use rustaerial_model::air::AirValue;

use crate::Air;
use crate::fluid::Fluid;

/// What the air is like at one place and moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LocalAir<T> {
    /// The velocity of the air with all wind, in world axes.
    pub velocity: Vec3<T>,
    /// How fast turbulence turns the air around the vehicle, in rad/s and the axes of the body.
    /// The velocity has its part of it already.
    pub turning: Vec3<T>,
    /// Temperature, pressure, density and what follows from them at the altitude of the place,
    /// as aircraft and barometers know them.
    pub air: Air<T>,
    /// The density for rotors and drag areas: that of `air` if the model has an
    /// [atmosphere](rustaerial_model::air::AtmosphereSpec), and otherwise the one of the options.
    pub rotor_density: T,
}

/// The air at a `position` in the world, for something on this body. The body matters because
/// each vehicle has turbulence of its own; 0, the world, has none.
///
/// The moment is the time of the state, which can lie within a step.
#[must_use]
pub fn air_at<T: Real>(input: &StageInput<'_, T>, body: usize, position: Vec3<T>) -> LocalAir<T> {
    let (velocity, density) = around(input, body, position);
    LocalAir {
        velocity,
        turning: Flow::new(input).turning(body),
        air: air_around(input, position),
        rotor_density: input.model.options().air_density * density,
    }
}

/// The air around a copy at one moment, for several places.
///
/// Uniform wind is the usual case. It is added up once, and the result is that of
/// [`State::wind`](rustaerial_model::State::wind) to the last bit.
#[derive(Clone, Copy)]
pub(crate) struct Flow<'a, T> {
    input: &'a StageInput<'a, T>,
    /// The steady wind at the reference height.
    steady: Vec3<T>,
    /// The factor of the copy for the density.
    density: T,
    is_uniform: bool,
    /// Whether the density follows the altitude.
    is_followed: bool,
    /// Neither the wind nor the density depends on the place.
    is_usual: bool,
}

/// A place where a part of the air tells its wind.
#[derive(Clone, Copy)]
pub(crate) struct Spot<'a, T> {
    /// The copy and the moment.
    pub input: &'a StageInput<'a, T>,
    /// The body that is there.
    pub body: usize,
    /// In the world.
    pub position: Vec3<T>,
}

impl<'a, T: Real> Flow<'a, T> {
    #[inline]
    pub fn new(input: &'a StageInput<'a, T>) -> Self {
        let air = input.model.air();
        Self {
            input,
            steady: input.state.wind(input.model),
            density: input.state.variation.density,
            is_uniform: air.is_uniform(),
            is_followed: air.atmosphere.is_followed,
            is_usual: air.is_uniform() && !air.atmosphere.is_followed,
        }
    }

    /// The velocity of the air in world axes at a point of a body, in the axes of the body.
    #[inline]
    pub fn velocity(&self, body: usize, point: Vec3<T>) -> Vec3<T> {
        if self.is_uniform {
            return self.steady;
        }
        velocity_at(self.input, body, self.input.bodies[body].pose.point_to_parent(point))
    }

    /// How fast turbulence turns the air around the vehicle of a body, in the axes of the body.
    #[inline]
    pub fn turning(&self, body: usize) -> Vec3<T> {
        match &self.input.model.air().turbulence {
            Some(turbulence) => turbulence::turning(turbulence, self.input, body),
            None => Vec3::ZERO,
        }
    }

    /// The same for a wing with this middle and span, which is also turned by wind that differs
    /// along it, see [`shear`].
    #[inline]
    pub fn turning_along(&self, body: usize, middle: impl FnOnce() -> Vec3<T>, span: T) -> Vec3<T> {
        if self.is_uniform {
            return Vec3::ZERO;
        }
        let turning = self.turning(body);
        if self.input.model.air().is_level() {
            return turning;
        }
        turning + shear::turning(self.input, body, middle(), span)
    }

    /// The velocity of the air as [`velocity`](Self::velocity) gives it, and the density as a
    /// share of the one in the options, with the factor of the copy. One question for both is
    /// faster where there are many rotors.
    #[inline]
    pub fn around(&self, body: usize, point: Vec3<T>) -> (Vec3<T>, T) {
        if self.is_usual {
            return (self.steady, self.density);
        }
        let position = self.input.bodies[body].pose.point_to_parent(point);
        around(self.input, body, position)
    }

    /// Density and viscosity for the simple fluid forces at a point of a body.
    #[inline]
    pub fn fluid(&self, body: usize, point: Vec3<T>) -> Fluid<T> {
        let options = self.input.model.options();
        let density = options.density * self.density;
        let fluid = Fluid { density, viscosity: options.viscosity };
        if !self.is_followed {
            return fluid;
        }
        // Zero turns a part of these forces off, and stays zero.
        let air = air_around(self.input, self.input.bodies[body].pose.point_to_parent(point));
        let follow = |own: T, air: T| if own > T::ZERO { air } else { own };
        Fluid {
            density: follow(fluid.density, air.density),
            viscosity: follow(fluid.viscosity, air.viscosity),
        }
    }
}

// These are apart, and do not borrow the flow, so that the usual case stays in registers.

/// The velocity of the air at a position in the world, with everything that is not uniform.
#[inline(never)]
fn velocity_at<T: Real>(input: &StageInput<'_, T>, body: usize, position: Vec3<T>) -> Vec3<T> {
    let velocity = without_turbulence(input, body, position);
    match &input.model.air().turbulence {
        Some(turbulence) => {
            velocity + turbulence::velocity(turbulence, &Spot { input, body, position })
        }
        None => velocity,
    }
}

/// The same without turbulence, whose own filters need that.
fn without_turbulence<T: Real>(
    input: &StageInput<'_, T>,
    body: usize,
    position: Vec3<T>,
) -> Vec3<T> {
    let mut velocity = without_gusts(input, body, position);
    for gust in &input.model.air().gusts {
        velocity += gust::velocity(gust, &Spot { input, body, position });
    }
    velocity
}

/// The same without gusts, for those that start along the flow.
fn without_gusts<T: Real>(input: &StageInput<'_, T>, body: usize, position: Vec3<T>) -> Vec3<T> {
    let air = input.model.air();
    let spot = Spot { input, body, position };
    let mut velocity = input.state.wind(input.model) * air.share_of_wind(position.z);
    for downburst in &air.downbursts {
        velocity += downburst::velocity(downburst, &spot);
    }
    for field in &air.fields {
        velocity += field::velocity(field, &spot);
    }
    velocity
}

#[inline(never)]
fn air_around<T: Real>(input: &StageInput<'_, T>, position: Vec3<T>) -> Air<T> {
    atmosphere::air(input, position)
}

/// The velocity at a position in the world, and the density as a share of the one in the options.
#[cold]
#[inline(never)]
fn around<T: Real>(input: &StageInput<'_, T>, body: usize, position: Vec3<T>) -> (Vec3<T>, T) {
    let flow = Flow::new(input);
    let velocity = if flow.is_uniform { flow.steady } else { velocity_at(input, body, position) };
    let share = if flow.is_followed {
        air_around(input, position).density / input.model.options().air_density
    } else {
        flow.density
    };
    (velocity, share)
}

/// Moves what the copy keeps of the air on by a step, see
/// [`ForceStage::advance_air`](rustaerial_model::ForceStage::advance_air).
pub(crate) fn advance<T: Real>(input: &StageInput<'_, T>, step: T, next: &mut [T]) {
    let air = input.model.air();
    if let Some(turbulence) = &air.turbulence {
        turbulence::advance(turbulence, input, step, next);
    }
    for gust in &air.gusts {
        gust::advance(gust, input, step, next);
    }
}

/// A value with a name of JSBSim, for this body.
pub(crate) fn value<T: Real>(input: &StageInput<'_, T>, body: usize, value: AirValue) -> T {
    match value {
        AirValue::Weather(value) => atmosphere::value(input, body, value),
        AirValue::Turbulence(value) => turbulence::value(input, body, value),
        AirValue::Gust(value) => gust::value(input, body, value),
    }
}

#[cfg(test)]
mod tests;
