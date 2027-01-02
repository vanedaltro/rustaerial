//! Where and how vehicles begin.

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::State;

use super::draw_vector;
use crate::registry::{Entry, Randomise};
use crate::settings::Value;
use crate::{Distribution, Draw, EnvError, Settings, Setup, Vehicle};

pub(super) fn list<T: Real>() -> Vec<Entry<T, dyn Randomise<T>>> {
    vec![
        Entry {
            name: "start_position",
            summary: "Moves each vehicle from its place in the model by up to `spread` along each \
                      axis",
            make: |settings, _| {
                let spread = settings.numbers("spread", [0.5, 0.5, 0.5])?;
                if spread.iter().any(|spread| *spread < 0.0) {
                    return Err(settings.error("'spread' must not be negative"));
                }
                Ok(Box::new(StartPosition(spread.map(T::from_f64))))
            },
        },
        Entry {
            name: "start_place",
            summary: "Puts each vehicle at one of `places`, all equally likely",
            make: |settings, _| Ok(Box::new(StartPlace::new(settings)?)),
        },
        Entry {
            name: "start_attitude",
            summary: "Tilts each vehicle by an angle in rad in any direction, and turns it about \
                      the vertical",
            make: |settings, _| {
                let half = std::f64::consts::PI;
                let tilt = Distribution::read(settings, "tilt", [0.0, 0.2], [-half, half])?;
                let heading =
                    Distribution::read(settings, "heading", 0.0, [-2.0 * half, 2.0 * half])?;
                Ok(Box::new(StartAttitude { tilt, heading }))
            },
        },
        Entry {
            name: "start_motion",
            summary: "The velocity in m/s and the turn rate in rad/s along each axis with which \
                      an episode begins",
            make: |settings, _| {
                let any = [f64::NEG_INFINITY, f64::INFINITY];
                let velocity = Distribution::read(settings, "velocity", [-0.5, 0.5], any)?;
                let turn_rate = Distribution::read(settings, "turn_rate", [-0.5, 0.5], any)?;
                Ok(Box::new(StartMotion { velocity, turn_rate }))
            },
        },
        Entry {
            name: "start_speed",
            summary: "The speed in m/s with which each vehicle begins to where its nose points, \
                      for aircraft that need air over their wings. It comes on top of other motion",
            make: |settings, _| {
                let any = [f64::NEG_INFINITY, f64::INFINITY];
                Ok(Box::new(StartSpeed(Distribution::read(settings, "speed", 10.0, any)?)))
            },
        },
    ]
}

fn attitude<T: Real>(vehicle: &Vehicle, state: &State<T>) -> Quat<T> {
    let q = &state.positions[vehicle.positions + 3..][..4];
    Quat::new(q[0], q[1], q[2], q[3])
}

/// Turns a vehicle about world axes.
pub(super) fn turn<T: Real>(vehicle: &Vehicle, state: &mut State<T>, turn: Quat<T>) {
    let q = (turn * attitude(vehicle, state)).normalized();
    state.positions[vehicle.positions + 3..][..4].copy_from_slice(&[q.w, q.x, q.y, q.z]);
}

/// A turn to the left seen from above.
pub(super) fn heading<T: Real>(angle: T) -> Quat<T> {
    Quat::from_axis_angle(Vec3::new(T::ZERO, T::ZERO, T::ONE), angle)
}

struct StartPosition<T>([T; 3]);

impl<T: Real> Randomise<T> for StartPosition<T> {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            let mut draw = draw.for_vehicle(agent);
            let place = &mut state.positions[vehicle.positions..][..3];
            for (value, spread) in place.iter_mut().zip(self.0) {
                *value += draw.uniform([-spread, spread]);
            }
        }
    }
}

/// The place, and the heading.
struct StartPlace<T>(Vec<([T; 3], T)>);

impl<T: Real> StartPlace<T> {
    fn new(settings: &mut Settings) -> Result<Self, EnvError> {
        let given = settings.value("places", None)?;
        let read = |value: &Value| {
            let Value::List(numbers) = value else { return None };
            let [Value::Number(x), Value::Number(y), Value::Number(z), Value::Number(degrees)] =
                numbers[..]
            else {
                return None;
            };
            let n = T::from_f64;
            Some(([n(x), n(y), n(z)], n(degrees.to_radians())))
        };
        let places = match &given {
            Value::List(list) if !list.is_empty() => list.iter().map(read).collect(),
            _ => None,
        };
        places.map(Self).ok_or_else(|| {
            let wanted = "a list with [x, y, z, heading in degrees] for every place";
            settings.wrong("places", wanted, &given, None)
        })
    }
}

impl<T: Real> Randomise<T> for StartPlace<T> {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            let (place, angle) = self.0[choose(&mut draw.for_vehicle(agent), self.0.len())];
            state.positions[vehicle.positions..][..3].copy_from_slice(&place);
            turn(vehicle, state, heading(angle));
        }
    }
}

/// One of so many, all equally likely.
pub(super) fn choose(draw: &mut Draw, count: usize) -> usize {
    #[allow(clippy::cast_precision_loss, reason = "there are few")]
    let place = draw.uniform([0.0, count as f64]);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "not negative")]
    let place = place as usize;
    place.min(count - 1)
}

struct StartAttitude {
    tilt: Distribution,
    heading: Distribution,
}

impl<T: Real> Randomise<T> for StartAttitude {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            let mut draw = draw.for_vehicle(agent);
            let tilt = self.tilt.draw(&mut draw);
            let angle: T = self.heading.draw(&mut draw);
            let (y, x) = draw.uniform([-T::PI, T::PI]).sin_cos();
            turn(vehicle, state, heading(angle));
            turn(vehicle, state, Quat::from_axis_angle(Vec3::new(x, y, T::ZERO), tilt));
        }
    }
}

struct StartMotion {
    velocity: Distribution,
    turn_rate: Distribution,
}

impl<T: Real> Randomise<T> for StartMotion {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            let mut draw = draw.for_vehicle(agent);
            let velocity = draw_vector(&self.velocity, &mut draw).to_array();
            let turn_rate = draw_vector(&self.turn_rate, &mut draw).to_array();
            let place = &mut state.velocities[vehicle.velocities..][..6];
            place[..3].copy_from_slice(&velocity);
            place[3..].copy_from_slice(&turn_rate);
        }
    }
}

struct StartSpeed(Distribution);

impl<T: Real> Randomise<T> for StartSpeed {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, vehicle) in setup.vehicles.iter().enumerate() {
            let speed: T = self.0.draw(&mut draw.for_vehicle(agent));
            let forward = attitude(vehicle, state).rotate(Vec3::new(speed, T::ZERO, T::ZERO));
            let velocity = &mut state.velocities[vehicle.velocities..][..3];
            for (own, more) in velocity.iter_mut().zip(forward.to_array()) {
                *own += more;
            }
        }
    }
}
