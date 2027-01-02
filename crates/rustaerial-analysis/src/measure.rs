//! Numbers that follow from a state.

use rustaerial_flight::{air_at, rotor_loads};
use rustaerial_math::{Real, Vec3};
use rustaerial_model::aircraft::{AircraftSpec, View};
use rustaerial_model::{Range, RotorDrive, StageInput, State};

use crate::evaluate::{Evaluator, mass_and_center};

/// A number that follows from a state and its accelerations, in SI units and radians. All velocities
/// are those of the centre of mass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Measure {
    /// The height of the centre of mass.
    Height,
    /// The bank of the vehicle, positive to the right.
    Roll,
    /// The angle of its nose above the horizon.
    Pitch,
    /// The direction of its nose, from x to the left.
    Heading,
    /// The angle of attack to the air.
    AngleOfAttack,
    /// The sideslip, positive if the air comes from the right.
    Sideslip,
    /// The speed through the air.
    Airspeed,
    /// The speed above the ground, with its vertical part.
    GroundSpeed,
    /// How fast the height grows.
    ClimbRate,
    /// A part of the velocity against the ground, in the axes of the body: 0 forward, 1 left, 2
    /// up.
    Velocity(usize),
    /// How fast the body turns about one of its axes, by the right-hand rule.
    Rate(usize),
    /// What the vehicle carries along its z axis in multiples of its weight: 1 in level flight.
    LoadFactor,
    /// The power that all rotors and engines take: that of the batteries, for rotors without a
    /// motor what the air takes from them, and what engines of aircraft give to their shafts.
    Power,
    /// A value of an aircraft, in the unit of its name.
    Property {
        /// The number of the aircraft.
        aircraft: usize,
        /// The value.
        view: View,
    },
}

impl Measure {
    /// The value of an aircraft with this name. `None` if there is none.
    #[must_use]
    pub fn property(aircraft: usize, spec: &AircraftSpec, name: &str) -> Option<Self> {
        let view = spec.properties.look_up(name, &spec.ground.contacts)?;
        Some(Self::Property { aircraft, view })
    }
}

impl<T: Real> Evaluator<T> {
    /// A number that follows from `state`, for which [`accelerations`](Self::accelerations) or
    /// [`settle`](Self::settle) was called last. `body` is the vehicle. NaN if there is no such
    /// thing.
    #[must_use]
    pub fn measure(&self, state: &State<T>, body: usize, measure: &Measure) -> T {
        let nothing = T::from_f64(f64::NAN);
        let model = &**self.model();
        let bodies = self.workspace().bodies();
        let (Some(motion), true) = (bodies.get(body), body > 0) else { return nothing };
        let input = StageInput {
            model,
            state,
            bodies,
            rotor_accelerations: self.workspace().rotor_accelerations(),
        };
        let attitude = motion.pose.rotation;
        let axis = |number: usize| match number {
            0 => attitude * Vec3::new(T::ONE, T::ZERO, T::ZERO),
            1 => attitude * Vec3::new(T::ZERO, T::ONE, T::ZERO),
            _ => attitude * Vec3::new(T::ZERO, T::ZERO, T::ONE),
        };
        let center = || {
            let (_, offset) = mass_and_center(model, state, bodies, body);
            let rate = attitude * motion.velocity.angular;
            let velocity = attitude * motion.velocity.linear + rate.cross(offset);
            (motion.pose.position + offset, velocity, offset, rate)
        };
        let along = |vector: Vec3<T>| [0, 1, 2].map(|number| vector.dot(axis(number)));
        let through_air = || {
            let (position, velocity, ..) = center();
            velocity - air_at(&input, body, position).velocity
        };
        match *measure {
            Measure::Height => center().0.z,
            Measure::Roll => axis(1).z.atan2(axis(2).z),
            Measure::Pitch => {
                let nose = axis(0);
                nose.z.atan2((nose.x * nose.x + nose.y * nose.y).sqrt())
            }
            Measure::Heading => axis(0).y.atan2(axis(0).x),
            Measure::AngleOfAttack => {
                let [forward, _, up] = along(through_air());
                (-up).atan2(forward)
            }
            Measure::Sideslip => {
                let [forward, left, up] = along(through_air());
                (-left).atan2((forward * forward + up * up).sqrt())
            }
            Measure::Airspeed => through_air().norm(),
            Measure::GroundSpeed => center().1.norm(),
            Measure::ClimbRate => center().1.z,
            Measure::Velocity(number) if number < 3 => along(center().1)[number],
            Measure::Rate(number) if number < 3 => motion.velocity.angular.to_array()[number],
            Measure::Velocity(_) | Measure::Rate(_) => nothing,
            Measure::LoadFactor => {
                let gravity = model.options().gravity;
                let (.., offset, rate) = center();
                let [linear, angular] = self.root_acceleration(body);
                let turning = (attitude * angular).cross(offset) + rate.cross(rate.cross(offset));
                (linear + turning - gravity).dot(axis(2)) / gravity.norm()
            }
            Measure::Power => {
                let battery = |sum: T, now: &rustaerial_model::BatteryState<T>| {
                    sum + now.voltage * now.current
                };
                let mut power = state.batteries.iter().fold(T::ZERO, battery);
                let rotors = model.rotors().iter().zip(&state.rotors).zip(rotor_loads(&input));
                for (((rotor, now), load), acceleration) in rotors.zip(input.rotor_accelerations) {
                    if matches!(rotor.drive, RotorDrive::Lag(_)) {
                        // The reaction also has the torque that speeds the rotor up, which the air
                        // does not take.
                        let share =
                            Range { lower: T::ZERO, upper: T::ONE }.clamp(now.effectiveness);
                        let speeding_up = rotor.inertia * *acceleration * share;
                        let torque = -load.reaction.dot(rotor.axis) * rotor.spin - speeding_up;
                        power += torque.abs() * now.speed;
                    }
                }
                let engines = self.workspace().aircraft().iter().flat_map(|work| &work.engines);
                engines.fold(power, |sum, engine| sum + engine.power)
            }
            Measure::Property { aircraft, view } => {
                self.property(&input, aircraft, &view).unwrap_or(nothing)
            }
        }
    }
}
