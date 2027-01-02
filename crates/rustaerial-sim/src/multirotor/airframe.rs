//! What a controller has to know about a vehicle: its mass, its inertia, and what each rotor
//! does to it. All of it follows from the model.

use rustaerial_dynamics::{Workspace, settle_rotors};
use rustaerial_flight::propeller_load;
use rustaerial_math::{Frame, Mat3, Real, SymMat3, Vec3};
use rustaerial_model::{
    Actuator, Dynamics, MassProperties, Model, Rotor, RotorCommand, RotorDrive, Stages, State,
    Target,
};

use super::loops::MOST_ROTORS;
use super::{Vehicle, lag};

/// A vehicle that rotors carry, as a controller sees it. Axes are those of its body, and the
/// joints that hang on it are where the model has them at the start.
#[derive(Clone, Debug)]
pub struct Airframe<T> {
    /// In kg, with all that hangs on it.
    pub mass: T,
    /// About the centre of mass.
    pub inertia: SymMat3<T>,
    /// Its inverse.
    pub inverse: SymMat3<T>,
    /// What carries it.
    pub rotors: Vec<Lifter<T>>,
    /// The most thrust along z that keeps all rotors within their limits.
    pub most_thrust: T,
    /// The most torque about z while the rotors carry the vehicle.
    pub most_yaw_torque: T,
    /// Rotors that gain speed turn the vehicle too, against their spin. In a slow change this
    /// adds to the torque of the air as if its rate of change counted for this many seconds.
    /// Below zero, it works against the torque at first: that is so where rotors are tilted and
    /// their thrust turns the vehicle against the torque of the air.
    pub yaw_lead: T,
    /// How long the rotors take for 63 % of a small change of thrust, in seconds.
    pub lag: T,
    /// In N, without the rounding of `T`.
    pub(super) weight: f64,
}

/// With a [`yaw_lead`](Airframe::yaw_lead) below zero, a turn about z takes several times as long
/// as that. If it is more seconds than this, nobody can fly with it.
const LONGEST_AGAINST: f64 = 3.0;

/// What the rotors can give of what was asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Given<T> {
    /// The thrust along z.
    pub thrust: T,
    /// The part of the torque about x and y, from 0 to 1.
    pub tilt: T,
    /// The part of the torque about z.
    pub yaw: T,
}

/// A rotor, or an actuator that pushes the body at a place.
#[derive(Clone, Copy, Debug)]
pub struct Lifter<T> {
    /// Its place among the actuators of the vehicle.
    pub slot: usize,
    /// The thrust for each newton of the whole along z.
    pub lift: T,
    /// The thrust for each newton metre about x, y and z.
    pub turn: Vec3<T>,
    /// The most thrust that it can give. The least is zero.
    pub most: T,
    /// The part of its thrust along z.
    pub up: T,
    /// The turning acceleration for each newton.
    pub acceleration: Vec3<T>,
    /// What it turns with about z, in N m s, while it gives one newton. The vehicle gets the
    /// opposite of every change of this. It grows with the square root of the thrust.
    pub momentum: T,
    /// How fast a motor lets it slow down: the square root of its thrust becomes this many
    /// times smaller, plus one, in each second and for each root of a newton. Speed controllers
    /// do not brake, so only the air does; the little friction of the motor is left out. `None` if it follows every command.
    coasting: Option<T>,
    /// Its number among the rotors of the model, and its speed for one newton. `None` if it
    /// is no rotor.
    pub rotor: Option<(usize, T)>,
    law: Law<T>,
}

/// How the control value follows from the thrust.
#[derive(Clone, Copy, Debug)]
struct Law<T> {
    meaning: Meaning<T>,
    /// The force of the actuator for a control value of zero and for each unit.
    bias: T,
    gain: T,
}

#[derive(Clone, Copy, Debug)]
enum Meaning<T> {
    /// The thrust for each unit of force.
    Thrust(T),
    /// The speed in rad/s of one newton.
    Speed(T),
    /// The same, and the share of the voltage that this takes: `friction` at rest, and then
    /// for each rad/s and each newton.
    Throttle { speed: T, friction: T, per_speed: T, per_newton: T },
}

impl<T: Real> Lifter<T> {
    /// The thrust that it gives now in still air: by the speed of the rotor, which real
    /// controllers know too, or by its control value.
    #[inline]
    pub fn thrust(&self, state: &State<T>, vehicle: &Vehicle) -> T {
        if let Some((rotor, speed)) = self.rotor {
            let part = state.rotors[rotor].speed / speed;
            return part * part;
        }
        let force = self.law.gain * state.controls[vehicle.controls[self.slot]] + self.law.bias;
        match self.law.meaning {
            Meaning::Thrust(gear) => force * gear,
            Meaning::Speed(_) | Meaning::Throttle { .. } => T::ZERO,
        }
    }

    /// The least thrust that it can have after this time, if it gives `thrust` now.
    #[inline]
    pub fn least(&self, thrust: T, time: T) -> T {
        // The torque of the air grows with the square of the speed `w`, so `1 / w` grows evenly.
        self.coasting.map_or(T::ZERO, |rate| {
            let part = T::ONE + rate * time * thrust.sqrt();
            thrust / (part * part)
        })
    }

    /// The control value for this thrust in still air.
    #[inline]
    pub fn control(&self, thrust: T) -> T {
        let force = match self.law.meaning {
            Meaning::Thrust(gear) => thrust / gear,
            Meaning::Speed(speed) => speed * thrust.sqrt(),
            Meaning::Throttle { speed, friction, per_speed, per_newton } => {
                if thrust > T::ZERO {
                    friction + per_speed * speed * thrust.sqrt() + per_newton * thrust
                } else {
                    T::ZERO
                }
            }
        };
        (force - self.law.bias) / self.law.gain
    }
}

/// What a rotor does, before it is known how they share the work.
struct Effect {
    slot: usize,
    axis: Vec3<f64>,
    /// About the centre of mass, for one newton.
    torque: Vec3<f64>,
    most: f64,
    law: Law<f64>,
    /// If it is a rotor.
    spinning: Option<Spinning>,
}

struct Spinning {
    /// Its number.
    rotor: usize,
    /// Its speed for one newton.
    speed: f64,
    /// Its turning momentum at that speed, positive if it turns counterclockwise about its axis.
    momentum: f64,
    /// See [`Lifter::coasting`].
    coasting: Option<f64>,
}

impl<T: Real> Airframe<T> {
    /// Finds out about a vehicle of a model. With a `state`, about the vehicle as that copy
    /// has it: with its masses, motors and air.
    ///
    /// # Errors
    ///
    /// When its rotors cannot carry and turn it, or a controller cannot use them.
    pub fn new(
        model: &Model<T>,
        stages: &Stages<T>,
        vehicle: &Vehicle,
        state: Option<&State<T>>,
    ) -> Result<Self, String> {
        let nominal = State::new(model);
        let state = state.unwrap_or(&nominal);
        let limits = most_thrusts(model, stages, state)?;
        let mut frame = Self::describe(model, vehicle, state, &limits)?;
        if frame.most_thrust.to_f64() > frame.weight {
            let one = [(vehicle, &frame)];
            let lags = lag::measure(model, stages, &one, state, &|| Ok(()));
            frame.lag = lags.map_err(|(_, problem)| problem)?[0];
        }
        Ok(frame)
    }

    /// The same without the [`lag`](Self::lag), which is zero. `limits` are the
    /// [`most_thrusts`] of all rotors of the model.
    pub(super) fn describe(
        model: &Model<T>,
        vehicle: &Vehicle,
        state: &State<T>,
        limits: &[f64],
    ) -> Result<Self, String> {
        let frames = frames(model, vehicle);
        let (mass, center, inertia) = whole_mass(&state.masses, vehicle, &frames);
        let mut effects = Vec::new();
        for (slot, &number) in vehicle.actuators.iter().enumerate() {
            let rotor = model.rotors().iter().position(|rotor| rotor.actuator == number);
            let effect = match rotor {
                Some(rotor) => Some(rotor_effect(model, state, rotor, limits[rotor])?),
                None => site_effect(model, number)?,
            };
            if let Some((body, axis, position, own_torque, most, law)) = effect {
                let frame = &frames[body - vehicle.bodies.start];
                let axis = frame.rotation * axis;
                let arm = frame.point_to_parent(position) - center;
                let torque = arm.cross(axis) + frame.rotation * own_torque;
                let spinning = rotor.map(|number| {
                    let rotor = &model.rotors()[number];
                    let speed = speed_of_one(model, state, number);
                    let turning = rotor.inertia.to_f64() * speed;
                    let is_motor = matches!(rotor.drive, RotorDrive::Motor { .. });
                    Spinning {
                        rotor: number,
                        speed,
                        momentum: rotor.spin.to_f64() * turning,
                        coasting: (is_motor && turning > 0.0).then(|| own_torque.norm() / turning),
                    }
                });
                effects.push(Effect { slot, axis, torque, most, law, spinning });
            }
        }
        let shares = share(&effects, &inertia)?;
        let inverse = inertia.to_mat3().inverse().symmetric_part();
        let gravity = model.options().gravity.cast::<f64>().norm();
        let weight = mass * gravity;
        let ratio = |(effect, share): (&Effect, &[f64; 4])| effect.most / share[0];
        let most_thrust = effects.iter().zip(&shares).map(ratio).fold(f64::INFINITY, f64::min);
        let room = |(effect, share): (&Effect, &[f64; 4])| {
            let hover = share[0] * weight;
            hover.min(effect.most - hover).max(0.0) / share[3].abs()
        };
        let most_yaw_torque = effects.iter().zip(&shares).map(room).fold(f64::INFINITY, f64::min);
        // While the thrust `f` of a rotor changes, its speed `s * sqrt(f)` does by
        // `s / (2 * sqrt(f))` for each newton.
        let lead = |(effect, share): (&Effect, &[f64; 4])| {
            effect.spinning.as_ref().map_or(0.0, |spinning| {
                let size =
                    spinning.momentum.abs() / (2.0 * (share[0] * weight).sqrt()) * share[3].abs();
                // The air turns the vehicle against the spin, and so does a rotor that gains
                // speed. If more thrust turns it with the spin, both are against each other.
                if spinning.momentum * share[3] > 0.0 { -size } else { size }
            })
        };
        let yaw_lead = effects.iter().zip(&shares).map(lead).sum::<f64>();
        let n = T::from_f64;
        let rotors = effects.iter().zip(&shares).map(|(effect, [lift, x, y, z])| Lifter {
            slot: effect.slot,
            lift: n(*lift),
            turn: Vec3::new(n(*x), n(*y), n(*z)),
            most: n(effect.most),
            up: n(effect.axis.z),
            acceleration: (inverse * effect.torque).cast(),
            momentum: n(effect.spinning.as_ref().map_or(0.0, |it| it.momentum * effect.axis.z)),
            coasting: effect.spinning.as_ref().and_then(|it| it.coasting).map(n),
            rotor: effect.spinning.as_ref().map(|it| (it.rotor, n(it.speed))),
            law: effect.law.cast(),
        });
        Ok(Self {
            mass: n(mass),
            inertia: cast(inertia),
            inverse: cast(inverse),
            rotors: rotors.collect(),
            most_thrust: n(most_thrust),
            most_yaw_torque: n(most_yaw_torque),
            yaw_lead: n(yaw_lead),
            lag: T::ZERO,
            weight,
        })
    }

    /// The same as the model has it, if the controllers can fly it.
    ///
    /// # Errors
    ///
    /// Says why they cannot.
    pub fn flyable(
        model: &Model<T>,
        stages: &Stages<T>,
        vehicle: &Vehicle,
    ) -> Result<Self, String> {
        Self::new(model, stages, vehicle, None)?.if_flyable()
    }

    /// Itself, if the controllers can fly it.
    pub(super) fn if_flyable(self) -> Result<Self, String> {
        let (weight, lift) = (self.weight, self.most_thrust.to_f64());
        if lift <= weight {
            return Err(format!("its rotors lift {lift:.4} N, but it weighs {weight:.4} N"));
        }
        if self.yaw_lead.to_f64() < -LONGEST_AGAINST {
            return Err(
                "its rotors are tilted so that their thrust turns it about z nearly as much \
                        as the air turns it back, so they can hardly turn it at all; tilt them \
                        more, less or the other way"
                    .into(),
            );
        }
        self.with_few_rotors()
    }

    /// Itself, if it has no more rotors than controllers have room for.
    pub(super) fn with_few_rotors(self) -> Result<Self, String> {
        if self.rotors.len() > MOST_ROTORS {
            return Err(format!("it has more than {MOST_ROTORS} rotors"));
        }
        Ok(self)
    }

    /// Shares a thrust along z and a torque among the rotors: writes the thrust of each into
    /// `thrusts`. Returns what they can give of it. If that is not all:
    ///
    /// 1. The torque about x and y comes first. It is only reduced, in proportion, if no
    ///    thrust at all leaves room for it.
    /// 2. The thrust becomes the nearest one that leaves room for that torque.
    /// 3. The torque about z gets what is left.
    ///
    /// So a vehicle rather sinks or turns about its own axis than falls over.
    pub fn mix(&self, thrust: T, torque: Vec3<T>, thrusts: &mut [T]) -> Given<T> {
        let tilt = |rotor: &Lifter<T>| rotor.turn.x * torque.x + rotor.turn.y * torque.y;
        let min = |a: T, b: T| a.select_less(b, a, b);
        let max = |a: T, b: T| a.select_less(b, b, a);
        let range = |part: T| {
            let start = (T::ZERO, T::ONE / T::ZERO);
            self.rotors.iter().fold(start, |(low, high), rotor| {
                let tilt = tilt(rotor) * part;
                let (least, most) = (-tilt / rotor.lift, (rotor.most - tilt) / rotor.lift);
                (max(low, least), min(high, most))
            })
        };
        let mut part = T::ONE;
        let (mut low, mut high) = range(part);
        if low > high {
            // The largest part for which the lowest thrust of every rotor is below the
            // highest of every other.
            for a in &self.rotors {
                for b in &self.rotors {
                    let growth = tilt(b) / b.lift - tilt(a) / a.lift;
                    if growth > T::ZERO {
                        part = min(part, b.most / b.lift / growth);
                    }
                }
            }
            (low, high) = range(part);
        }
        let shared = max(low, min(high, thrust));
        let mut yaw = T::ONE;
        for (rotor, own) in self.rotors.iter().zip(thrusts.iter_mut()) {
            *own = rotor.lift * shared + tilt(rotor) * part;
            let wanted = rotor.turn.z * torque.z;
            if wanted > T::ZERO {
                yaw = min(yaw, (rotor.most - *own) / wanted);
            } else if wanted < T::ZERO {
                yaw = min(yaw, *own / -wanted);
            }
        }
        let yaw = max(yaw, T::ZERO);
        for (rotor, own) in self.rotors.iter().zip(thrusts.iter_mut()) {
            // Rounding must not leave the limits.
            *own = max(T::ZERO, min(rotor.most, *own + rotor.turn.z * torque.z * yaw));
        }
        Given { thrust: shared, tilt: part, yaw }
    }

    /// Corrects what [`mix`](Self::mix) gave for rotors that lose their thrust too slowly:
    /// `least` is what each has at least. Where they would turn the vehicle about x or y more than
    /// was asked for, or the other way, the others gain what stops that, and the vehicle climbs a
    /// little instead. Where they only turn it less, nothing changes: it takes a moment longer.
    pub fn balance(&self, least: &[T], thrusts: &mut [T]) {
        /// Each round halves the error of a quadrotor.
        const ROUNDS: usize = 6;
        let with = |rotor: &Lifter<T>, least: T, thrust: T, torque: Vec3<T>| {
            let thrust = thrust + rotor.turn.x * torque.x + rotor.turn.y * torque.y;
            let thrust = thrust.select_less(least, least, thrust);
            rotor.most.select_less(thrust, rotor.most, thrust)
        };
        // How far a value is beyond the range from zero to `wanted`.
        let beyond = |value: T, wanted: T| {
            let (low, high) = (
                wanted.select_less(T::ZERO, wanted, T::ZERO),
                wanted.select_less(T::ZERO, T::ZERO, wanted),
            );
            let above = high.select_less(value, value - high, T::ZERO);
            value.select_less(low, value - low, above)
        };
        let turned =
            |sum: Vec3<T>, (rotor, thrust): (&Lifter<T>, T)| sum + rotor.acceleration * thrust;
        let wanted = self.rotors.iter().zip(thrusts.iter().copied()).fold(Vec3::ZERO, turned);
        let mut correction = Vec3::ZERO;
        for _ in 0..ROUNDS {
            let rotors = self.rotors.iter().zip(least).zip(&*thrusts);
            let found = rotors
                .map(|((rotor, least), thrust)| (rotor, with(rotor, *least, *thrust, correction)))
                .fold(Vec3::ZERO, turned);
            let error = Vec3::new(beyond(found.x, wanted.x), beyond(found.y, wanted.y), T::ZERO);
            correction += self.inertia * -error;
        }
        for ((rotor, least), thrust) in self.rotors.iter().zip(least).zip(thrusts) {
            *thrust = with(rotor, *least, *thrust, correction);
        }
    }
}

impl Law<f64> {
    fn cast<T: Real>(self) -> Law<T> {
        let n = T::from_f64;
        let meaning = match self.meaning {
            Meaning::Thrust(gear) => Meaning::Thrust(n(gear)),
            Meaning::Speed(speed) => Meaning::Speed(n(speed)),
            Meaning::Throttle { speed, friction, per_speed, per_newton } => Meaning::Throttle {
                speed: n(speed),
                friction: n(friction),
                per_speed: n(per_speed),
                per_newton: n(per_newton),
            },
        };
        Law { meaning, bias: n(self.bias), gain: n(self.gain) }
    }
}

fn cast<T: Real>(tensor: SymMat3<f64>) -> SymMat3<T> {
    let rows = tensor.to_mat3();
    Mat3::from_rows(rows.x.cast(), rows.y.cast(), rows.z.cast()).symmetric_part()
}

/// Where each body of a vehicle is in the axes of its first, with all joints at rest.
fn frames<T: Real>(model: &Model<T>, vehicle: &Vehicle) -> Vec<Frame<f64>> {
    let mut frames = vec![Frame::IDENTITY];
    for body in vehicle.bodies.clone().skip(1) {
        let own = &model.bodies()[body];
        let parent = frames[own.parent - vehicle.bodies.start];
        let turned = Frame::new(own.attitude.cast(), Vec3::ZERO).rotation;
        frames.push(Frame {
            rotation: parent.rotation * turned,
            position: parent.point_to_parent(own.position.cast()),
        });
    }
    frames
}

/// The mass, the centre and the inertia about it.
fn whole_mass<T: Real>(
    masses: &[MassProperties<T>],
    vehicle: &Vehicle,
    frames: &[Frame<f64>],
) -> (f64, Vec3<f64>, SymMat3<f64>) {
    let parts = masses[vehicle.bodies.clone()].iter().map(MassProperties::cast::<f64>).zip(frames);
    let (mut mass, mut moment) = (0.0, Vec3::ZERO);
    for (part, frame) in parts.clone() {
        mass += part.mass;
        moment += frame.point_to_parent(part.center) * part.mass;
    }
    let center = if mass > 0.0 { moment * (1.0 / mass) } else { Vec3::ZERO };
    let mut inertia = SymMat3::ZERO;
    for (part, frame) in parts {
        let arm = frame.point_to_parent(part.center) - center;
        inertia += part.tensor().rotated(frame.rotation);
        inertia += SymMat3::diagonal(Vec3::splat(arm.dot(arm) * part.mass));
        inertia += SymMat3::outer(arm) * -part.mass;
    }
    (mass, center, inertia)
}

/// The thrust of every rotor of the model with the largest control values, in still air. All
/// at once, because they share the voltage of a battery.
pub(super) fn most_thrusts<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
) -> Result<Vec<f64>, String> {
    let model = &*model.in_still_air();
    let mut full = State {
        variation: state.variation.clone(),
        batteries: state.batteries.clone(),
        ..State::new(model)
    };
    full.variation.wind = Vec3::ZERO;
    for actuator in model.actuators() {
        if let (Some(range), 1) = (actuator.control_range, actuator.controls.len()) {
            full.controls[actuator.controls.start] =
                if actuator.gain[0] < T::ZERO { range.lower } else { range.upper };
        }
    }
    settle_rotors(model, stages, &mut full, &mut Workspace::new(model))
        .map_err(|error| format!("its rotors cannot turn: {error}"))?;
    let of = |(number, rotor): (usize, &Rotor<T>)| {
        let load = propeller_load(model, rotor, full.rotors[number].speed, T::ZERO);
        let variation = &full.variation;
        (load.thrust * variation.density * variation.rotors[number].thrust).to_f64()
    };
    Ok(model.rotors().iter().enumerate().map(of).collect())
}

/// The body, the direction, the place, the torque for each newton besides that of the arm,
/// the most thrust, and the law.
type Raw = (usize, Vec3<f64>, Vec3<f64>, Vec3<f64>, f64, Law<f64>);

/// The gain and the bias of an actuator that a controller can use.
fn linear<T: Real>(name: &str, actuator: &Actuator<T>) -> Result<(f64, f64), String> {
    let ([gain, a, b], [bias, c, d]) = (actuator.gain, actuator.bias);
    let is_constant = [a, b, c, d].iter().all(|number| *number == T::ZERO);
    if !is_constant || gain == T::ZERO || actuator.dynamics == Dynamics::Integrator {
        return Err(format!(
            "the force of actuator '{name}' does not follow from its control value alone"
        ));
    }
    Ok((gain.to_f64(), bias.to_f64()))
}

/// The speed at which a rotor gives one newton in still air.
fn speed_of_one<T: Real>(model: &Model<T>, state: &State<T>, number: usize) -> f64 {
    let thrust = propeller_load(model, &model.rotors()[number], T::ONE, T::ZERO).thrust;
    let factors = state.variation.density * state.variation.rotors[number].thrust;
    (1.0 / (thrust * factors).to_f64()).sqrt()
}

fn rotor_effect<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    number: usize,
    most: f64,
) -> Result<Raw, String> {
    let rotor = &model.rotors()[number];
    let actuator = &model.actuators()[rotor.actuator];
    let (gain, bias) = linear(model.actuator_name(rotor.actuator), actuator)?;
    let factors = &state.variation.rotors[number];
    // Both grow with the square of the speed.
    let load = propeller_load(model, rotor, T::ONE, T::ZERO);
    let (thrust, torque) = (load.thrust.to_f64(), load.torque.to_f64());
    if thrust <= 0.0 {
        return Err(format!("rotor '{}' has no thrust", model.rotor_name(number)));
    }
    let real = [factors.thrust, factors.torque, state.variation.density].map(Real::to_f64);
    let [thrust_factor, torque_factor, density] = real;
    let axis = rotor.axis.cast::<f64>();
    let drag = -rotor.spin.to_f64() * torque * torque_factor / (thrust * thrust_factor);
    let speed = speed_of_one(model, state, number);
    let meaning = match rotor.command {
        // What is commanded is the thrust by the model.
        RotorCommand::Thrust => Meaning::Thrust(rotor.gear.to_f64() * thrust_factor * density),
        RotorCommand::Speed => Meaning::Speed(speed),
        RotorCommand::Throttle => {
            let RotorDrive::Motor { motor, battery } = rotor.drive else {
                return Err("a rotor with a throttle has no motor".into());
            };
            let battery_now = state.variation.batteries[battery].of(&model.batteries()[battery]);
            let voltage = battery_now.open_voltage(&state.batteries[battery]).to_f64();
            let emf = 1.0 / (motor.speed_constant * factors.speed_constant).to_f64();
            let resistance = (motor.resistance * factors.resistance).to_f64();
            Meaning::Throttle {
                speed,
                friction: resistance * motor.no_load_current.to_f64() / voltage,
                per_speed: emf / voltage,
                per_newton: resistance * (torque * torque_factor)
                    / (thrust * thrust_factor)
                    / emf
                    / voltage,
            }
        }
    };
    let law = Law { meaning, bias, gain };
    Ok((rotor.body, axis, rotor.position.cast(), axis * drag, most, law))
}

/// An actuator without a rotor that pushes at a place. `None` for one that does something
/// else, such as moving an arm: controllers leave it alone.
fn site_effect<T: Real>(model: &Model<T>, number: usize) -> Result<Option<Raw>, String> {
    let actuator = &model.actuators()[number];
    let Target::Site(site) = actuator.target else { return Ok(None) };
    let gear = actuator.gear.map(Real::to_f64);
    let (push, twist) =
        (Vec3::new(gear[0], gear[1], gear[2]), Vec3::new(gear[3], gear[4], gear[5]));
    let size = push.norm();
    if size == 0.0 {
        return Ok(None);
    }
    let name = model.actuator_name(number);
    let (gain, bias) = linear(name, actuator)?;
    let range = actuator
        .control_range
        .ok_or_else(|| format!("actuator '{name}' has no limits; give it a ctrlrange"))?;
    let ends = [range.lower, range.upper].map(|end| (gain * end.to_f64() + bias) * size);
    let turned = Frame::<f64>::new(site.attitude.cast::<f64>(), Vec3::ZERO).rotation;
    let law = Law { meaning: Meaning::Thrust(size), bias, gain };
    let (axis, own) = (turned * (push * (1.0 / size)), turned * (twist * (1.0 / size)));
    Ok(Some((site.body, axis, site.frame.position.cast(), own, ends[0].max(ends[1]), law)))
}

/// How the rotors share a thrust along z and a torque about each axis so that the sum of the
/// squares of their thrusts is least: the pseudoinverse of what they do together.
fn share(effects: &[Effect], inertia: &SymMat3<f64>) -> Result<Vec<[f64; 4]>, String> {
    // Torques count by the acceleration that they give, so that all rows have similar sizes.
    let size = inertia.to_mat3();
    let scales = [1.0, 1.0 / size.x.x, 1.0 / size.y.y, 1.0 / size.z.z];
    if !scales.iter().all(|scale| scale.is_finite()) {
        return Err("it has no inertia".into());
    }
    let row = |effect: &Effect| {
        let Vec3 { x, y, z } = effect.torque;
        [effect.axis.z * scales[0], x * scales[1], y * scales[2], z * scales[3]]
    };
    let rows: Vec<[f64; 4]> = effects.iter().map(row).collect();
    let mut square = [[0.0; 8]; 4];
    for (i, line) in square.iter_mut().enumerate() {
        for (j, value) in line[..4].iter_mut().enumerate() {
            *value = rows.iter().map(|row| row[i] * row[j]).sum();
        }
        line[4 + i] = 1.0;
    }
    let inverse = invert(square).ok_or(
        "its rotors cannot turn it about every axis and lift it at the same time; without \
         a controller, each can still be told what to do",
    )?;
    let of = |row: &[f64; 4]| {
        std::array::from_fn(|j| (0..4).map(|i| row[i] * inverse[i][j]).sum::<f64>() * scales[j])
    };
    let shares: Vec<[f64; 4]> = rows.iter().map(of).collect();
    if shares.iter().any(|share| share[0] <= 1e-9) {
        return Err("not all of its rotors push up along its z axis".into());
    }
    Ok(shares)
}

/// Gauss-Jordan elimination of a matrix with the unit matrix beside it. `None` if it has no
/// inverse.
fn invert(mut lines: [[f64; 8]; 4]) -> Option<[[f64; 4]; 4]> {
    let largest = (0..4).map(|i| lines[i][i].abs()).fold(0.0, f64::max);
    for column in 0..4 {
        let size = |line: &usize| lines[*line][column].abs();
        let pivot = (column..4).max_by(|a, b| size(a).total_cmp(&size(b)))?;
        if size(&pivot) <= 1e-10 * largest {
            return None;
        }
        lines.swap(column, pivot);
        let scale = 1.0 / lines[column][column];
        lines[column] = lines[column].map(|value| value * scale);
        let own = lines[column];
        for (index, line) in lines.iter_mut().enumerate() {
            let factor = line[column];
            if index != column {
                for (value, own) in line.iter_mut().zip(own) {
                    *value -= factor * own;
                }
            }
        }
    }
    Some(lines.map(|line| [line[4], line[5], line[6], line[7]]))
}
