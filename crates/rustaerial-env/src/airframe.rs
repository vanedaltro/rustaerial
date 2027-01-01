//! What a controller has to know about a vehicle: its mass, its inertia, and what each rotor
//! does to it. All of it follows from the model.

use rustaerial_dynamics::{Workspace, settle_rotors, step};
use rustaerial_flight::propeller_load;
use rustaerial_math::{Frame, Mat3, Quat, Real, SymMat3, Vec3};
use rustaerial_model::{
    Actuator, Dynamics, MassProperties, Model, Rotor, RotorCommand, RotorDrive, Stages, State,
    Target,
};

use crate::{Setup, Vehicle};

/// A vehicle that rotors carry, as a controller sees it. Axes are those of its body, and the
/// joints that hang on it are where the model has them at the start.
#[derive(Clone, Debug)]
pub(crate) struct Airframe<T> {
    /// In kg, with all that hangs on it.
    pub mass: T,
    /// About the centre of mass.
    pub inertia: SymMat3<T>,
    pub inverse: SymMat3<T>,
    pub rotors: Vec<Lifter<T>>,
    /// The most thrust along z that keeps all rotors within their limits.
    pub most_thrust: T,
    /// The most torque about z while the rotors carry the vehicle.
    pub most_yaw_torque: T,
    /// Rotors that gain speed turn the vehicle too, against their spin. In a slow change this
    /// adds to the torque of the air as if its rate of change counted for this many seconds.
    pub yaw_lead: T,
    /// How long the rotors take for 63 % of a small change of thrust, in seconds.
    pub lag: T,
}

/// What the rotors can give of what was asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Given<T> {
    /// The thrust along z.
    pub thrust: T,
    /// The part of the torque about x and y, from 0 to 1.
    pub tilt: T,
    /// The part of the torque about z.
    pub yaw: T,
}

/// A rotor, or an actuator that pushes the body at a place.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Lifter<T> {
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
    rotor: Option<(usize, T)>,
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
    pub fn new(
        model: &Model<T>,
        stages: &Stages<T>,
        vehicle: &Vehicle,
        state: Option<&State<T>>,
    ) -> Result<Self, String> {
        let nominal = State::new(model);
        let state = state.unwrap_or(&nominal);
        let frames = frames(model, vehicle);
        let (mass, center, inertia) = whole_mass(&state.masses, vehicle, &frames);
        let limits = most_thrusts(model, stages, state)?;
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
                spinning.momentum.abs() / (2.0 * (share[0] * weight).sqrt()) * share[3].abs()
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
        let mut frame = Self {
            mass: n(mass),
            inertia: cast(inertia),
            inverse: cast(inverse),
            rotors: rotors.collect(),
            most_thrust: n(most_thrust),
            most_yaw_torque: n(most_yaw_torque),
            yaw_lead: n(yaw_lead),
            lag: T::ZERO,
        };
        if most_thrust > weight {
            frame.lag = n(frame.measure_lag(model, stages, vehicle, state, n(weight)));
        }
        Ok(frame)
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

    /// Lets the rotors hover, asks for a little more, and waits.
    fn measure_lag(
        &self,
        model: &Model<T>,
        stages: &Stages<T>,
        vehicle: &Vehicle,
        state: &State<T>,
        weight: T,
    ) -> f64 {
        /// A slower vehicle cannot be flown anyway.
        const LONGEST: f64 = 2.0;
        let mut state = State { variation: state.variation.clone(), ..State::new(model) };
        let mut workspace = Workspace::new(model);
        let room = self.most_thrust / weight - T::ONE;
        let more = T::ONE + T::from_f64(0.1).select_less(room, T::from_f64(0.1), room * T::HALF);
        let command = |state: &mut State<T>, factor: T| {
            for rotor in &self.rotors {
                let control = rotor.control(rotor.lift * weight * factor);
                state.controls[vehicle.controls[rotor.slot]] = control;
            }
        };
        let numbers: Vec<usize> = (0..model.rotors().len())
            .filter(|&number| vehicle.actuators.contains(&model.rotors()[number].actuator))
            .collect();
        // The thrust grows with the square of the speed.
        let squares = |state: &State<T>| -> f64 {
            numbers.iter().map(|&number| state.rotors[number].speed.to_f64().powi(2)).sum()
        };
        command(&mut state, more);
        if settle_rotors(model, stages, &mut state, &mut workspace).is_err() {
            return 0.0;
        }
        let end = squares(&state);
        command(&mut state, T::ONE);
        if settle_rotors(model, stages, &mut state, &mut workspace).is_err() {
            return 0.0;
        }
        let start = squares(&state);
        if end <= start {
            // Actuators without rotors push at once.
            return 0.0;
        }
        command(&mut state, more);
        let timestep = model.options().timestep.to_f64();
        let wanted = 1.0 - (-1.0_f64).exp();
        let (mut time, mut before) = (0.0, 0.0);
        while time < LONGEST {
            if step(model, stages, &mut state, &mut workspace).is_err() {
                break;
            }
            let part = (squares(&state) - start) / (end - start);
            if part >= wanted {
                return time + timestep * (wanted - before) / (part - before);
            }
            (time, before) = (time + timestep, part);
        }
        LONGEST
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
fn most_thrusts<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
) -> Result<Vec<f64>, String> {
    let mut full = State {
        variation: state.variation.clone(),
        batteries: state.batteries.clone(),
        ..State::new(model)
    };
    full.variation.wind = -model.options().wind;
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
        "its rotors cannot turn it about every axis and lift it at the same time; the action \
         'motor' needs no controller",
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

impl<T: Real> Setup<T> {
    /// The control values with which a vehicle hovers level in still air, as this copy has
    /// it: with its masses, rotors, batteries and density of the air. They are in the order
    /// of [`Vehicle::actuators`]; actuators that lift nothing get zero.
    ///
    /// This is for tests and for the start of a search, not for every step: it allocates.
    ///
    /// # Errors
    ///
    /// Says why it cannot hover.
    pub fn hover(&self, agent: usize, state: &State<T>) -> Result<Vec<T>, String> {
        let vehicle = self.vehicles.get(agent).ok_or("there is no such vehicle")?;
        let stages = rustaerial_sim::with_model_stages(&self.model, Stages::new());
        let frame = Airframe::new(&self.model, &stages, vehicle, Some(state))?;
        let weight = frame.mass * self.model.options().gravity.norm();
        if frame.most_thrust < weight {
            return Err(format!(
                "its rotors lift {} N while level, and it weighs {weight} N",
                frame.most_thrust
            ));
        }
        let mut controls = vec![T::ZERO; vehicle.actuators.len()];
        for rotor in &frame.rotors {
            controls[rotor.slot] = rotor.control(rotor.lift * weight);
        }
        Ok(controls)
    }
}

/// Turns world axes into those that point where the vehicle does, but level: only the
/// heading is left. A vehicle that points straight up or down has the heading zero.
pub(crate) fn heading<T: Real>(attitude: Quat<T>) -> T {
    let forward = attitude.rotate(Vec3::new(T::ONE, T::ZERO, T::ZERO));
    forward.y.atan2(forward.x)
}

#[cfg(test)]
mod tests {
    use rustaerial_format::Loader;
    use rustaerial_math::Random;

    use super::*;
    use crate::draw::Purpose;
    use crate::plan::compile;
    use crate::{Draw, Registry, ResetMode, Task};

    const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");

    fn compiled(model: &str, random: &str) -> crate::plan::Compiled<f64> {
        let model = if model.starts_with('<') {
            Loader::new().load_text(model, &format!("{EXAMPLES}/it.xml"))
        } else {
            Loader::new().load_file(format!("{EXAMPLES}/{model}"))
        };
        let task = format!(
            "time_limit = 1\naction = 'motor'\nobservation = ['velocity']\nintegrator = 'euler'\n\
             timestep = 0.002\n{random}"
        );
        let (task, reset) = (Task::from_toml(&task).unwrap(), ResetMode::SameStep);
        compile(&task, &model.unwrap().builder, Registry::default(), reset).unwrap()
    }

    fn frame(model: &str) -> Airframe<f64> {
        let plan = compiled(model, "").plan;
        Airframe::new(&plan.setup.model, &plan.stages, &plan.setup.vehicles[0], None).unwrap()
    }

    /// The whole thrust, and the torque.
    fn sums(frame: &Airframe<f64>, thrusts: &[f64]) -> (f64, Vec3<f64>) {
        let rotors = frame.rotors.iter().zip(thrusts);
        rotors.fold((0.0, Vec3::ZERO), |(lift, torque), (rotor, thrust)| {
            (lift + rotor.up * thrust, torque + frame.inertia * rotor.acceleration * *thrust)
        })
    }

    #[test]
    fn a_quadrotor_is_described_by_its_model() {
        let frame = frame("quadrotor.xml");
        assert!((frame.mass - 1.2).abs() < 1e-12);
        let rows = frame.inertia.to_mat3();
        assert!((rows.x.x - 0.01).abs() < 1e-12 && (rows.z.z - 0.02).abs() < 1e-12);
        // Four rotors of 8 N, less if the battery cannot turn them so fast.
        assert!((frame.most_thrust - 32.0).abs() < 0.1, "{}", frame.most_thrust);
        for rotor in &frame.rotors {
            assert!((rotor.lift - 0.25).abs() < 1e-9);
            // 1 N m about x is 1 / (4 * 0.15 m) more or less for each.
            assert!((rotor.turn.x.abs() - 1.0 / 0.6).abs() < 1e-9);
        }
        // The torque of the air for each newton is D cp / (2 pi ct).
        let ratio = 0.24 * 0.045 / (std::f64::consts::TAU * 0.11);
        assert!((frame.rotors[0].turn.z.abs() - 0.25 / ratio).abs() < 1e-6);
        // Hovering takes 2.94 N of each, which are also the most that can be taken away.
        assert!((frame.most_yaw_torque - 1.2 * 9.81 * ratio).abs() < 1e-6);
    }

    #[test]
    fn what_is_possible_is_given_exactly() {
        for model in ["quadrotor.xml", "hexarotor.xml"] {
            let frame = frame(model);
            let mut thrusts = vec![0.0; frame.rotors.len()];
            let (thrust, torque) = (0.5 * frame.most_thrust, Vec3::new(0.3, -0.2, 0.05));
            let given = frame.mix(thrust, torque, &mut thrusts);
            assert_eq!(given, Given { thrust, tilt: 1.0, yaw: 1.0 });
            let (lift, turn) = sums(&frame, &thrusts);
            assert!((lift - thrust).abs() < 1e-9 && (turn - torque).norm() < 1e-9, "{turn:?}");
        }
    }

    /// `least` against the engine: rotors whose motors get no voltage any more. Without the
    /// friction of the motors, which `least` leaves out, it is the same.
    #[test]
    fn rotors_lose_their_thrust_as_slowly_as_expected() {
        for file in ["quadrotor.xml", "hexarotor.xml"] {
            let text = std::fs::read_to_string(format!("{EXAMPLES}/{file}")).unwrap();
            let start = text.find("no_load_current=\"").unwrap();
            let end = start + text[start..].find("\"/>").unwrap() + 1;
            let smooth = format!("{}{}", &text[..start], &text[end..]);
            for (model, most) in [(smooth.as_str(), 0.002), (&text, 0.03)] {
                let plan = compiled(&model[model.find("<mujoco").unwrap()..], "").plan;
                let setup = &plan.setup;
                let vehicle = &setup.vehicles[0];
                let frame = Airframe::new(&setup.model, &plan.stages, vehicle, None).unwrap();
                let rotor = &frame.rotors[0];
                let mut state = State::new(&setup.model);
                let mut workspace = Workspace::new(&setup.model);
                let (slot, speed) = rotor.rotor.unwrap();
                state.rotors[slot].speed = speed * 3.0_f64.sqrt();
                state.controls.fill(0.0);
                for number in 1..=20 {
                    // Held in its place, or the air would not be still for the rotor.
                    state.velocities.fill(0.0);
                    step(&setup.model, &plan.stages, &mut state, &mut workspace).unwrap();
                    let thrust = rotor.thrust(&state, vehicle);
                    let part = thrust / rotor.least(3.0, 0.002 * f64::from(number)) - 1.0;
                    // Steps of 2 ms are not exact either.
                    assert!(part < 0.002 && part > -most, "{file} {number} {most}: {part}");
                }
            }
        }
    }

    #[test]
    fn rotors_that_slow_down_too_slowly_are_balanced() {
        for model in ["quadrotor.xml", "hexarotor.xml"] {
            let frame = frame(model);
            let mut thrusts = vec![0.0; frame.rotors.len()];
            let (mut better, mut same) = (0, 0);
            for number in 0..2000 {
                let mut random = Random::new(4, 0, number, 0);
                let mut next = |most: f64| (2.0 * random.uniform::<f64>() - 1.0) * most;
                let torque = Vec3::new(next(1.0), next(1.0), next(0.1));
                frame.mix(0.3 * frame.most_thrust, torque, &mut thrusts);
                let mixed = thrusts.clone();
                // Nothing to correct.
                frame.balance(&vec![0.0; mixed.len()], &mut thrusts);
                for (now, before) in thrusts.iter().zip(&mixed) {
                    assert!((now - before).abs() < 1e-9);
                }
                let least: Vec<f64> =
                    frame.rotors.iter().map(|rotor| rotor.most * next(0.5).abs()).collect();
                let raised: Vec<f64> =
                    mixed.iter().zip(&least).map(|(thrust, least)| thrust.max(*least)).collect();
                frame.balance(&least, &mut thrusts);
                for ((thrust, least), rotor) in thrusts.iter().zip(&least).zip(&frame.rotors) {
                    assert!((*least..=rotor.most).contains(thrust));
                }
                // How far the turn is beyond what was asked for, about x and y.
                let beyond = |thrusts: &[f64]| {
                    let (_, turn) = sums(&frame, thrusts);
                    let wrong = [(turn.x, torque.x), (turn.y, torque.y)]
                        .map(|(turn, wanted)| turn - turn.clamp(wanted.min(0.0), wanted.max(0.0)));
                    wrong[0].hypot(wrong[1])
                };
                let (before, after) = (beyond(&raised), beyond(&thrusts));
                assert!(after <= before + 1e-9, "{model} {number}: {before} {after}");
                if before > 0.05 {
                    better += u32::from(after < 0.3 * before);
                    same += u32::from(after >= 0.3 * before);
                }
            }
            assert!(better > 10 * same && better > 200, "{model}: {better} {same}");
        }
    }

    /// Whatever is asked for: no rotor leaves its limits, roll and pitch come first, and the
    /// rest is as near as they allow.
    #[test]
    fn the_rule_for_too_much_holds() {
        for model in ["quadrotor.xml", "hexarotor.xml"] {
            let frame = frame(model);
            let mut thrusts = vec![0.0; frame.rotors.len()];
            let (mut tilted, mut lifted, mut turned) = (0, 0, 0);
            for number in 0..5000 {
                let mut random = Random::new(3, 0, number, 0);
                let mut next = |most: f64| (2.0 * random.uniform::<f64>() - 1.0) * most;
                let thrust = (next(1.0) + 1.0) * frame.most_thrust * 0.6;
                let torque = Vec3::new(next(6.0), next(6.0), next(0.8));
                // Half of them without one about z, which can move a rotor away from a limit
                // that the others needed.
                let is_level = number % 2 == 0;
                let torque = if is_level { Vec3 { z: 0.0, ..torque } } else { torque };
                let given = frame.mix(thrust, torque, &mut thrusts);
                let limits = frame.rotors.iter().zip(&thrusts);
                for (rotor, thrust) in limits.clone() {
                    assert!((0.0..=rotor.most).contains(thrust), "{thrust}");
                }
                let (lift, turn) = sums(&frame, &thrusts);
                let expected = Vec3::new(torque.x, torque.y, 0.0) * given.tilt
                    + Vec3::new(0.0, 0.0, torque.z * given.yaw);
                assert!((turn - expected).norm() < 1e-9, "{turn:?} {expected:?}");
                assert!((lift - given.thrust).abs() < 1e-9);
                // Less is given only if a rotor is at a limit.
                let is_full = |(rotor, thrust): (&Lifter<f64>, &f64)| {
                    *thrust < 1e-9 || *thrust > rotor.most - 1e-9
                };
                let is_all = given == Given { thrust, tilt: 1.0, yaw: 1.0 };
                assert!(
                    is_all || !is_level && given.yaw == 1.0 || limits.clone().any(is_full),
                    "{given:?}"
                );
                if given.tilt < 1.0 && is_level {
                    // One rotor at each end, or more torque would be possible.
                    assert!(limits.clone().any(|(_, thrust)| *thrust < 1e-9));
                    assert!(limits.clone().any(|(rotor, thrust)| *thrust > rotor.most - 1e-9));
                    tilted += 1;
                }
                lifted += u32::from(given.thrust != thrust);
                turned += u32::from(given.yaw < 1.0);
            }
            assert!(tilted > 100 && lifted > 100 && turned > 100, "{tilted} {lifted} {turned}");
        }
    }

    const DIFFERENCES: &str = "[[random]]\nterm = 'mass'\nfactor = [0.7, 1.3]\n\
        [[random]]\nterm = 'inertia'\nfactor = [0.5, 1.5]\n\
        [[random]]\nterm = 'center_of_mass'\noffset = [-0.02, 0.02]\n\
        [[random]]\nterm = 'motor'\nthrust = [0.8, 1.2]\ntorque = [0.8, 1.2]\n\
        speed_constant = [0.9, 1.1]\nresistance = [0.8, 1.2]\n\
        [[random]]\nterm = 'battery'\ncapacity = [0.8, 1.2]\nvoltage = [0.95, 1.05]\n\
        resistance = [0.5, 2]\n\
        [[random]]\nterm = 'air'";

    /// The engine agrees: with the calculated controls the vehicle neither falls nor turns, for
    /// each meaning that a control value can have.
    #[test]
    fn hovering_stays_computable_whatever_was_drawn() {
        let throttle = r#"<mujoco>
          <custom><text name="rustaerial"><![CDATA[
            <aerial version="1">
              <battery name="pack" cells="4" capacity="1.5 Ah" resistance="0.012"/>
              <default><rotor diameter="0.24" inertia="4e-5" ct="0.11" cp="0.045"
                command="throttle" battery="pack">
                <motor kv="920 rpm/V" resistance="0.12" no_load_current="0.6"/></rotor></default>
              <rotor name="r1" actuator="m1" spin="cw"/><rotor name="r2" actuator="m2" spin="ccw"/>
              <rotor name="r3" actuator="m3" spin="cw"/><rotor name="r4" actuator="m4" spin="ccw"/>
            </aerial>]]></text></custom>
          <worldbody><body name="it"><freejoint/>
            <inertial pos="0 0 0" mass="1.2" diaginertia="0.01 0.01 0.02"/>
            <site name="s1" pos="0.15 0.15 0"/><site name="s2" pos="-0.15 0.15 0"/>
            <site name="s3" pos="-0.15 -0.15 0"/><site name="s4" pos="0.15 -0.15 0"/>
          </body></worldbody>
          <actuator>
            <motor name="m1" site="s1" gear="0 0 1 0 0 0" ctrlrange="0 1"/>
            <motor name="m2" site="s2" gear="0 0 1 0 0 0" ctrlrange="0 1"/>
            <motor name="m3" site="s3" gear="0 0 1 0 0 0" ctrlrange="0 1"/>
            <motor name="m4" site="s4" gear="0 0 1 0 0 0" ctrlrange="0 1"/>
          </actuator></mujoco>"#;
        let speed = throttle
            .replace("command=\"throttle\"", "command=\"speed\"")
            .replace("ctrlrange=\"0 1\"", "ctrlrange=\"0 900\"");
        // The voltage under load depends on all rotors, which the throttle leaves out.
        for (model, most) in
            [("quadrotor.xml", 1e-3), ("hexarotor.xml", 1e-3), (&speed, 1e-3), (throttle, 0.06)]
        {
            let plan = compiled(model, DIFFERENCES).plan;
            let setup = &plan.setup;
            let mut workspace = Workspace::new(&setup.model);
            for env in 0..300 {
                let mut state = State::new(&setup.model);
                for (index, term) in plan.random.iter().enumerate() {
                    let draw = Draw::new(11, env, 0, Purpose::Random(index));
                    term.start(setup, &draw, &mut state);
                }
                assert!(state.masses.iter().all(|mass| mass.check().is_ok()));
                state.controls = setup.hover(0, &state).unwrap();
                settle_rotors(&setup.model, &plan.stages, &mut state, &mut workspace).unwrap();
                step(&setup.model, &plan.stages, &mut state, &mut workspace).unwrap();
                let (fall, turn) = (state.velocities[2] / 0.002, &state.velocities[3..6]);
                assert!(fall.abs() / 9.81 < most, "{env}: {fall} m/s^2");
                let turn = turn.iter().map(|rate| (rate / 0.002).abs()).fold(0.0, f64::max);
                assert!(turn < most * 30.0, "{env}: {turn} rad/s^2");
            }
        }
    }
}
