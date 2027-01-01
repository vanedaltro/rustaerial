//! Actuators with a controller, or the electrical side of a motor, inside: what they do at one
//! moment, and how their activations move on.
//!
//! Adapted from `actDynamics`, `dcmotorVoltage`, `actForceDCMotorMech`, `mj_fwdActuation`,
//! `mj_nextActivation` and `mjd_actuatorVelDeriv` of MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::{MINIMUM, Real};
use rustaerial_model::{Actuator, Bristles, DcMotor, Inputs, Law, Model, Pid, Range, State};

use super::{Drive, limited, nearest_turn, turning};

/// The places of the activations of a motor. They are in the order of
/// [`Law::activation_names`].
struct Places {
    slew: Option<usize>,
    integral: Option<usize>,
    temperature: Option<usize>,
    bristle: Option<usize>,
    current: Option<usize>,
}

impl Places {
    fn of<T: Real>(motor: &DcMotor<T>, actuator: &Actuator<T>) -> Self {
        let mut places = actuator.activations.clone();
        let mut next = |size: T| if size > T::ZERO { places.next() } else { None };
        Self {
            slew: next(motor.slew_rate),
            integral: next(motor.controller[1]),
            temperature: next(motor.heat.resistance),
            bristle: next(motor.friction.stiffness),
            current: next(motor.electrical_time),
        }
    }
}

/// The control values of a controller, those that are missing as zero.
struct Wanted<T> {
    position: T,
    velocity: T,
    force: T,
    voltage: T,
}

impl<T: Real> Wanted<T> {
    fn new(inputs: Inputs, mut values: impl Iterator<Item = T>) -> Self {
        let mut next =
            |is_there: bool| if is_there { values.next().unwrap_or(T::ZERO) } else { T::ZERO };
        Self {
            position: next(inputs.position),
            velocity: next(inputs.velocity),
            force: next(inputs.force),
            voltage: next(inputs.voltage),
        }
    }
}

/// The position input after it has changed as far as it can in a step.
fn slewed<T: Real>(actuator: &Actuator<T>, position: T, before: T, most: T) -> T {
    let position = nearest_turn(actuator, position, before);
    limited(position, Some(Range { lower: before - most, upper: before + most }))
}

/// How fast an integral changes that stops at its limit. Zero is no limit.
fn integral_rate<T: Real>(error: T, integral: T, limit: T) -> T {
    let is_stopped = limit > T::ZERO
        && ((integral >= limit && error > T::ZERO) || (integral <= -limit && error < T::ZERO));
    if is_stopped { T::ZERO } else { error }
}

impl<T: Real> Drive<T> {
    /// Sets the force before its limits, and the damping, and writes how fast the activations
    /// change. Returns the part of the force that comes after the limits: what the bearings and
    /// magnets of a motor do.
    pub(super) fn follow(
        &mut self,
        model: &Model<T>,
        law: &Law<T>,
        actuator: &Actuator<T>,
        state: &State<T>,
        rates: &mut [T],
    ) -> T {
        match law {
            Law::Pid(pid) => {
                self.control(model, pid, actuator, state, rates);
                T::ZERO
            }
            Law::DcMotor(motor) => self.turn_motor(model, motor, actuator, state, rates),
            // The first has no law, and `turning` does the other.
            Law::Affine | Law::Orientation(_) => T::ZERO,
        }
    }

    fn control(
        &mut self,
        model: &Model<T>,
        pid: &Pid<T>,
        actuator: &Actuator<T>,
        state: &State<T>,
        rates: &mut [T],
    ) {
        let step = model.options().timestep;
        let controls = state.controls[actuator.controls.clone()].iter().copied();
        let mut wanted = Wanted::new(pid.inputs, controls);
        wanted.position = limited(wanted.position, actuator.control_range);
        wanted.velocity = limited(wanted.velocity, pid.velocity_range);
        wanted.force = limited(wanted.force, pid.input_force_range);

        let mut places = actuator.activations.clone();
        if pid.slew_rate > T::ZERO
            && let Some(at) = places.next()
        {
            let before = state.activations[at];
            wanted.position = slewed(actuator, wanted.position, before, pid.slew_rate * step);
            rates[at] = (wanted.position - before) / step;
        }
        // For an angle, this is the error on the circle.
        let position = nearest_turn(actuator, wanted.position, self.length);
        let [constant, by_length, by_velocity] = actuator.bias;
        self.force = constant
            + by_length * (self.length - position)
            + by_velocity * (self.velocity - wanted.velocity)
            + wanted.force;
        self.damping = -by_velocity;
        if pid.integral_gain > T::ZERO
            && let Some(at) = places.next()
        {
            let integral = state.activations[at];
            let rate = integral_rate(position - self.length, integral, pid.integral_limit);
            rates[at] = rate;
            let now = if actuator.acts_early {
                limited(integral + rate * step, actuator.activation_range)
            } else {
                integral
            };
            self.force += pid.integral_gain * now;
        }
    }

    fn turn_motor(
        &mut self,
        model: &Model<T>,
        motor: &DcMotor<T>,
        actuator: &Actuator<T>,
        state: &State<T>,
        rates: &mut [T],
    ) -> T {
        let step = model.options().timestep;
        let least = T::from_f64(MINIMUM);
        let places = Places::of(motor, actuator);
        let activation = |at: usize| state.activations[at];
        let (length, speed, constant) = (self.length, self.velocity, motor.constant);
        let controls = state.controls[actuator.controls.clone()].iter();
        let controls = controls.map(|value| limited(*value, actuator.control_range));
        let mut wanted = Wanted::new(motor.inputs, controls);
        if let Some(at) = places.slew {
            let before = activation(at);
            wanted.position = slewed(actuator, wanted.position, before, motor.slew_rate * step);
            rates[at] = (wanted.position - before) / step;
        }
        let integral = places.integral.map_or(T::ZERO, |at| {
            let error = wanted.position - length;
            rates[at] = integral_rate(error, activation(at), motor.integral_limit);
            activation(at)
        });

        // The controller knows the torque that it wants and takes the voltage that gives it in
        // a cold motor at this speed.
        let (mut voltage, mut by_speed) = (T::ZERO, T::ZERO);
        if motor.inputs.position || motor.inputs.velocity || motor.inputs.force {
            let [gain, integral_gain, damping] = motor.controller;
            let torque = gain * (wanted.position - length)
                + damping * (wanted.velocity - speed)
                + integral_gain * integral
                + wanted.force;
            let per_torque = motor.resistance / constant;
            voltage = per_torque * torque + constant * speed;
            by_speed = constant - damping * per_torque;
            let most = motor.voltage_limit;
            if most > T::ZERO && voltage.abs() >= most {
                voltage = if voltage > T::ZERO { most } else { -most };
                by_speed = T::ZERO;
            }
        }
        voltage += wanted.voltage;

        let heat = &motor.heat;
        let mut resistance = motor.resistance;
        if let Some(at) = places.temperature {
            // The activation is how much warmer it is than the air around it.
            let warmer = activation(at) + heat.ambient - heat.reference;
            resistance *= T::ONE + heat.coefficient * warmer;
        }
        if resistance < least {
            resistance = least;
        }
        // What the current is in the end, if nothing changes.
        let steady = (voltage - constant * speed) / resistance;
        let (mut current, mut flowing, mut share) = (steady, steady, T::ONE);
        if let Some(at) = places.current {
            let time = motor.electrical_time;
            share = T::ONE - (-step / time).exp();
            flowing = activation(at);
            let mut rate = (steady - flowing) / time;
            let most = motor.current_rate;
            let now = share;
            if most > T::ZERO && rate.abs() >= most {
                rate = if rate > T::ZERO { most } else { -most };
                share = T::ZERO;
            }
            rates[at] = rate;
            // That at the end of the step.
            current = flowing + rate * time * now;
        }
        if let Some(at) = places.temperature {
            let power = resistance * flowing * flowing;
            rates[at] = (power - activation(at) / heat.resistance) / heat.capacity;
        }
        self.force = constant * current;
        self.damping = constant * (constant - by_speed) * share / resistance;
        // At its limit, this part does not change with the speed.
        if actuator.force_range.is_some_and(|range| !range.has_inside(self.force)) {
            self.damping = T::ZERO;
        }

        let [amplitude, waves, phase] = motor.cogging;
        let mut rest = T::ZERO;
        if amplitude != T::ZERO {
            rest = amplitude * (waves * length + phase).sin_cos().0;
        }
        if let Some(at) = places.bristle {
            let bend = activation(at);
            let rate = bristle_decay(&motor.friction, speed) * bend + speed;
            rates[at] = rate;
            rest -= motor.friction.stiffness * bend + motor.friction.damping * rate;
        }
        rest
    }
}

/// How fast the bend of bristles fades at this speed, zero or less, for each unit of it.
fn bristle_decay<T: Real>(friction: &Bristles<T>, speed: T) -> T {
    let least = T::from_f64(MINIMUM);
    let at_least = |value: T| if value < least { least } else { value };
    let ratio = speed / at_least(friction.speed);
    let more = friction.static_friction - friction.sliding;
    let most = friction.sliding + more * (-ratio * ratio).exp();
    -friction.stiffness * speed.abs() / at_least(most)
}

/// The activations after a step with these rates. `speed` is that of the target at its start.
pub(super) fn advance<T: Real>(
    law: &Law<T>,
    actuator: &Actuator<T>,
    from: &[T],
    rates: &[T],
    speed: T,
    step: T,
    to: &mut [T],
) {
    let own = actuator.activations.clone();
    for at in own.clone() {
        to[at] = from[at] + rates[at] * step;
    }
    let Law::DcMotor(motor) = law else {
        for at in own.clone() {
            to[at] = limited(to[at], actuator.activation_range);
        }
        if matches!(law, Law::Orientation(servo) if servo.is_integrated) {
            turning::shorten(&mut to[own]);
        }
        return;
    };
    let places = Places::of(motor, actuator);
    if let Some(at) = places.integral
        && motor.integral_limit > T::ZERO
    {
        let most = motor.integral_limit;
        to[at] = limited(to[at], Some(Range { lower: -most, upper: most }));
    }
    if let Some(at) = places.bristle {
        // Exact while the speed stays. Stiff bristles follow faster than any step.
        let decay = bristle_decay(&motor.friction, speed);
        let left = (decay * step).exp();
        let is_slow = decay.abs() <= T::from_f64(MINIMUM);
        let gained = if is_slow { step } else { (left - T::ONE) / decay };
        to[at] = left * from[at] + gained * speed;
    }
    if let Some(at) = places.current {
        let time = motor.electrical_time;
        to[at] = from[at] + rates[at] * time * (T::ONE - (-step / time).exp());
    }
}
