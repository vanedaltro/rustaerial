use rustaerial_math::{Mat3, Real, SpatialForce, SpatialInertia, SpatialMatrix, Vec3};
use rustaerial_model::{
    BodyMotion, ForceStage, Forces, JointKind, Model, Motor, Rotor, RotorDrive, RotorState,
    RotorsMut, StageInput,
};

use crate::air::Flow;
use crate::drivetrain::{Demand, Electric, follow, share_voltage};
use crate::propeller::Air;

/// How many rotors of a battery are prepared once in a step, on the stack. If there
/// are more, those are prepared again for each voltage that is tried.
const PREPARED: usize = 8;

/// Propellers, motors and batteries, for
/// [`StageKind::Propulsion`](rustaerial_model::StageKind::Propulsion). Without it,
/// the rotors of a model stand still and push nothing.
///
/// # What a rotor does to its body
///
/// With the axis `a` in the direction of the thrust, and `s` = 1 for a rotor that
/// turns counterclockwise, seen from where the thrust points to, and -1 otherwise:
///
/// ```text
/// force  = thrust a
/// torque = -s (torque of the air + inertia * change of speed) a
///          - turning rate of the body x (s inertia speed a)
/// ```
///
/// The second part of the first torque belongs to spinning up, the last torque is the
/// gyroscopic one. Together they are what the body loses to the turning momentum of
/// the rotor. So a clockwise rotor turns its body counterclockwise.
///
/// The inertia of the body has to include the rotor as if it stood still. That the
/// rotor resists when the body speeds up about its axis is part of that; how this
/// changes the speed of the rotor is left out. It would be about the inertia of the
/// rotor divided by that of the body, and nothing at a constant turning rate.
///
/// The density of the air is the
/// [`air_density`](rustaerial_model::Options::air_density) of the model, or that at the altitude
/// of the rotor if the model has an [atmosphere](rustaerial_model::air::AtmosphereSpec). Each
/// rotor feels the wind at its own centre. The [`Variation`](rustaerial_model::Variation) of a
/// copy changes both, and its rotors, motors and batteries.
#[derive(Clone, Debug, PartialEq)]
pub struct Propulsion {
    /// The rotors with motors, those of each battery together.
    electric: Vec<usize>,
    /// How many each battery has.
    counts: Vec<usize>,
    /// For each rotor, whether the implicit integrator treats gyroscopic torques on
    /// its body as implicit.
    is_implicit: Vec<bool>,
}

impl Propulsion {
    /// Prepares the rotors of a model. `None` if it has none.
    #[must_use]
    pub fn new<T: Real>(model: &Model<T>) -> Option<Self> {
        if model.rotors().is_empty() {
            return None;
        }
        let mut electric: Vec<(usize, usize)> = Vec::new();
        let mut counts = vec![0; model.batteries().len()];
        for (number, rotor) in model.rotors().iter().enumerate() {
            if let RotorDrive::Motor { battery, .. } = rotor.drive {
                electric.push((battery, number));
                counts[battery] += 1;
            }
        }
        electric.sort_unstable();
        let is_implicit = model.rotors().iter().map(|rotor| is_standalone(model, rotor.body));
        Some(Self {
            is_implicit: is_implicit.collect(),
            electric: electric.into_iter().map(|(_, rotor)| rotor).collect(),
            counts,
        })
    }
}

/// Whether a body is a free body, or fixed to one, that nothing else is jointed to.
fn is_standalone<T: Real>(model: &Model<T>, body: usize) -> bool {
    // The body whose joints move this one.
    let mover = |mut body: usize| {
        while body != 0 && model.bodies()[body].joints.is_empty() {
            body = model.bodies()[body].parent;
        }
        body
    };
    let own = mover(body);
    let is_free =
        model.joints().iter().any(|joint| joint.body == own && joint.kind == JointKind::Free);
    let has_parts = model
        .bodies()
        .iter()
        .any(|other| !other.joints.is_empty() && other.parent != 0 && mover(other.parent) == own);
    is_free && !has_parts
}

/// How fast a rotor moves through the air along its axis.
#[inline]
fn airspeed<T: Real>(rotor: &Rotor<T>, bodies: &[BodyMotion<T>], wind: Vec3<T>) -> T {
    bodies[rotor.body].air_velocity(rotor.position, wind).dot(rotor.axis)
}

/// The share of a rotor that works.
#[inline]
fn share<T: Real>(state: &RotorState<T>) -> T {
    let share = state.effectiveness;
    let share = T::ONE.select_less(share, T::ONE, share);
    share.select_less(T::ZERO, T::ZERO, share)
}

/// What a rotor does to its body at one moment, in the axes of the body. [`Propulsion`] has
/// the formulas.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotorLoad<T> {
    /// The force at the centre of the rotor, along its axis.
    pub thrust: T,
    /// The torque against its turning and speeding up, along its axis.
    pub reaction: Vec3<T>,
    /// The torque because its axis turns with the body.
    pub gyroscopic: Vec3<T>,
}

impl<T: Real> RotorLoad<T> {
    /// `rate` is how fast the body turns.
    #[inline]
    fn new(
        rotor: &Rotor<T>,
        state: &RotorState<T>,
        acceleration: T,
        air: &Air<'_, T>,
        rate: Vec3<T>,
    ) -> Self {
        let share = share(state);
        let along = rotor.axis * (rotor.spin * share);
        let torque = air.torque(state.speed) + rotor.inertia * acceleration;
        Self {
            thrust: air.thrust(state.speed) * share,
            reaction: -along * torque,
            gyroscopic: (along * (rotor.inertia * state.speed)).cross(rate),
        }
    }
}

/// What each rotor does by itself, in their order, for programs that show it.
pub fn rotor_loads<'a, T: Real>(
    input: &'a StageInput<'_, T>,
) -> impl Iterator<Item = RotorLoad<T>> + 'a {
    turning(input).map(|turning| turning.load)
}

/// A rotor of a copy.
struct Turning<'a, T> {
    rotor: &'a Rotor<T>,
    state: &'a RotorState<T>,
    acceleration: T,
    air: Air<'a, T>,
    /// How fast its body turns.
    rate: Vec3<T>,
    load: RotorLoad<T>,
}

/// Notes a step that ends where the curves of the rotor have no points.
#[inline]
fn count_outside<T: Real>(air: &Air<'_, T>, state: &mut RotorState<T>) {
    if air.is_outside(state.speed) {
        state.steps_outside += T::ONE;
    }
}

/// The air at a rotor.
#[expect(clippy::inline_always, reason = "a call for each rotor costs 2 % of a step")]
#[inline(always)]
fn air<'a, T: Real>(input: &StageInput<'a, T>, flow: &Flow<'_, T>, number: usize) -> Air<'a, T> {
    let rotor = &input.model.rotors()[number];
    let (wind, density) = flow.around(rotor.body, rotor.position);
    let airspeed = airspeed(rotor, input.bodies, wind);
    Air::new(input.model, rotor, airspeed, density, &input.state.variation.rotors[number])
}

impl<'a, T: Real> Turning<'a, T> {
    #[inline]
    fn new(input: &'a StageInput<'_, T>, flow: &Flow<'_, T>, number: usize) -> Self {
        let (rotor, state) = (&input.model.rotors()[number], &input.state.rotors[number]);
        let air = air(input, flow, number);
        let rate = input.bodies[rotor.body].velocity.angular;
        let acceleration = input.rotor_accelerations[number];
        let load = RotorLoad::new(rotor, state, acceleration, &air, rate);
        Self { rotor, state, acceleration, air, rate, load }
    }
}

/// All rotors, in their order.
fn turning<'a, T: Real>(input: &'a StageInput<'_, T>) -> impl Iterator<Item = Turning<'a, T>> + 'a {
    let flow = Flow::new(input);
    (0..input.model.rotors().len()).map(move |number| Turning::new(input, &flow, number))
}

impl<T: Real> ForceStage<T> for Propulsion {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let wants_damping = forces.wants_damping();
        let timestep = input.model.options().timestep;
        for (turning, is_implicit) in turning(input).zip(&self.is_implicit) {
            let Turning { rotor, state, acceleration, air, rate, load } = turning;
            let body = &mut forces.bodies_mut()[rotor.body];
            let push = SpatialForce::at_point(rotor.axis, rotor.position);
            body.force += push * load.thrust;
            body.add_torque(load.reaction);
            body.add_torque(load.gyroscopic);
            if wants_damping {
                let share = share(state);
                let along = rotor.axis * (rotor.spin * share);
                let momentum = along * (rotor.inertia * state.speed);
                if *is_implicit {
                    // Then it is the torque at the end of the step, where the rotor has
                    // another speed. The damping takes care of the other rate.
                    let change = along * (rotor.inertia * acceleration * timestep);
                    body.add_torque(change.cross(rate));
                }
                // That of the torque of the air is left out, since it is much smaller.
                let damping = air.thrust_damping(state.speed, rotor.diameter) * share;
                body.damping += (SpatialInertia::outer(push) * damping).into();
                body.damping += SpatialMatrix {
                    angular_to_torque: -Mat3::skew(momentum),
                    ..SpatialMatrix::ZERO
                };
            }
        }
    }

    fn advance_rotors(
        &self,
        input: &StageInput<'_, T>,
        step: T,
        commands: &[T],
        next: &mut RotorsMut<'_, T>,
    ) {
        let (model, now) = (input.model, &input.state.rotors);
        let (variation, flow) = (&input.state.variation, Flow::new(input));
        // Where a comparison would hide a value that is not a number.
        let is_valid = |number: usize, air: &Air<'_, T>| {
            commands[number].is_finite() && now[number].speed.is_finite() && air.is_finite()
        };
        for (number, rotor) in model.rotors().iter().enumerate() {
            if let RotorDrive::Lag(time) = rotor.drive {
                let air = air(input, &flow, number);
                let time = time * variation.rotors[number].resistance;
                let speed = match Demand::new(rotor, commands[number], &air) {
                    Demand::Speed(target) => follow(now[number].speed, target, time, step),
                    // Refused when the model is built.
                    Demand::Share(_) => T::ZERO,
                };
                let is_valid = is_valid(number, &air);
                let next = &mut next.rotors[number];
                next.speed = if is_valid { speed } else { T::from_f64(f64::NAN) };
                count_outside(&air, next);
            }
        }
        // `None` if a value is not finite.
        let prepare = |number: usize| {
            let rotor = &model.rotors()[number];
            let RotorDrive::Motor { motor, .. } = rotor.drive else { return None };
            let (air, speed) = (air(input, &flow, number), now[number].speed);
            let factors = &variation.rotors[number];
            let motor = Motor {
                speed_constant: motor.speed_constant * factors.speed_constant,
                resistance: motor.resistance * factors.resistance,
                ..motor
            };
            is_valid(number, &air).then(|| Electric {
                air,
                motor,
                emf: T::ONE / motor.speed_constant,
                demand: Demand::new(rotor, commands[number], &air),
                speed: speed.select_less(T::ZERO, T::ZERO, speed),
                inertia: rotor.inertia / step,
            })
        };
        let mut waiting = &self.electric[..];
        let batteries = model.batteries().iter().zip(next.batteries.iter_mut());
        let batteries = batteries.zip(&variation.batteries);
        for (((battery, state), factors), count) in batteries.zip(&self.counts) {
            let (own, others) = waiting.split_at(*count);
            waiting = others;
            let mut prepared = [None; PREPARED];
            for (slot, &number) in prepared.iter_mut().zip(own) {
                *slot = prepare(number);
            }
            share_voltage(&factors.of(battery), state, |voltage| {
                let (mut current, mut slope) = (T::ZERO, T::ZERO);
                for (at, &number) in own.iter().enumerate() {
                    let electric = prepared.get(at).copied().unwrap_or_else(|| prepare(number));
                    let Some(electric) = electric else {
                        next.rotors[number].speed = T::from_f64(f64::NAN);
                        continue;
                    };
                    let draw = electric.draw(voltage);
                    next.rotors[number].speed = draw.speed;
                    let share = share(&now[number]);
                    current += share * draw.current;
                    slope += share * draw.current_slope;
                }
                (current, slope)
            });
            state.take(state.current * step);
            for (at, &number) in own.iter().enumerate() {
                let electric = prepared.get(at).copied().unwrap_or_else(|| prepare(number));
                if let Some(electric) = electric {
                    count_outside(&electric.air, &mut next.rotors[number]);
                }
            }
        }
    }
}
