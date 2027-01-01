//! What actuators do that have a controller, or the electrical side of a motor, inside.
//!
//! The parameters are those of `pid`, `dcmotor` and `orientation` in MuJoCo 4.2.0.

use rustaerial_math::Real;

use crate::Range;
use crate::builder::{fits, fits_and_not_negative};

/// How the control values of an actuator become its force.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Law<T> {
    /// By the gain and bias of [`ActuatorSpec`](crate::ActuatorSpec), from one control value.
    #[default]
    Affine,
    /// A controller of position and velocity.
    Pid(Pid<T>),
    /// A motor with brushes, which can have a controller too.
    DcMotor(DcMotor<T>),
    /// A servo that turns to an attitude the short way round. Its three forces are the torque
    /// around each axis, and `force_range` limits the length of that. The gain and the bias
    /// are those of a position servo, and the gear has no effect.
    ///
    /// Where a single number tells about it, as in a sensor, its length is the angle from the
    /// reference, its velocity how fast it turns, and its force the size of the torque.
    Orientation(Orientation),
}

/// Which control values a controller has. They are in this order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools, reason = "any of them can be there")]
pub struct Inputs {
    /// Where to be.
    pub position: bool,
    /// How fast to move.
    pub velocity: bool,
    /// A force to add.
    pub force: bool,
    /// A voltage to add. Only for motors.
    pub voltage: bool,
}

/// A controller. Its force is
///
/// ```text
/// bias[0] - bias[1] (position input - length) - bias[2] (velocity input - velocity)
///     + force input + integral_gain * integral of (position input - length)
/// ```
///
/// where an input that is missing counts as zero, and `bias` is that of the
/// [`ActuatorSpec`](crate::ActuatorSpec). Its activations are, in this order, the position
/// input that changes with a limited speed, if there is a limit, and the integral, if it has a
/// gain. The gain of the actuator is not used.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pid<T> {
    /// The control values.
    pub inputs: Inputs,
    /// Force for each unit of the integral.
    pub integral_gain: T,
    /// How large the integral can get. Zero is no limit.
    pub integral_limit: T,
    /// How fast the position input can change. Zero is no limit.
    pub slew_rate: T,
    /// The limits of the velocity input. `control_range` has those of the position input.
    pub velocity_range: Option<Range<T>>,
    /// The limits of the force input.
    pub input_force_range: Option<Range<T>>,
}

/// A motor with brushes. Its activations are those that its parts below need, in the order
/// slew, integral, temperature, bristle and current. The gain and the bias of the actuator are
/// not used.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DcMotor<T> {
    /// The control values. A motor without any is driven only from outside.
    pub inputs: Inputs,
    /// Electrical resistance in ohm, above zero.
    pub resistance: T,
    /// Torque for each ampere, which is also the voltage for each rad/s.
    pub constant: T,
    /// Torque for each unit of position error, of the integral of that, and of velocity error.
    pub controller: [T; 3],
    /// How fast the position input can change. Zero is no limit. The second activation of the
    /// controller, the integral, exists if its gain is above zero.
    pub slew_rate: T,
    /// How large the integral can get. Zero is no limit.
    pub integral_limit: T,
    /// The limit of the voltage. Zero is no limit.
    pub voltage_limit: T,
    /// Inductance over resistance, in seconds. Zero lets the current follow at once.
    pub electrical_time: T,
    /// How fast the current can change, in A/s. Zero is no limit.
    pub current_rate: T,
    /// How it gets warm. It has no activation if the thermal resistance is zero.
    pub heat: Heat<T>,
    /// The torque of the magnets without a current: its amplitude, how many times it repeats
    /// in a radian, and its phase in rad.
    pub cogging: [T; 3],
    /// Friction in the bearings. It has no activation if the stiffness is zero.
    pub friction: Bristles<T>,
}

/// How the resistance of a motor grows with its temperature.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Heat<T> {
    /// Kelvin for each watt that flows out.
    pub resistance: T,
    /// Joule for each kelvin.
    pub capacity: T,
    /// How much the electrical resistance grows for each kelvin, as a part of it.
    pub coefficient: T,
    /// The temperature at which the electrical resistance is that of the motor.
    pub reference: T,
    /// The temperature around the motor.
    pub ambient: T,
}

/// Friction as if the surfaces had bristles that bend: C. Canudas de Wit, H. Olsson, K. J.
/// Astrom, P. Lischinsky, "A new model for control of systems with friction", *IEEE
/// Transactions on Automatic Control* 40(3), 1995.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bristles<T> {
    /// Torque for each unit that the bristles bend.
    pub stiffness: T,
    /// Torque for each unit per second.
    pub damping: T,
    /// The torque when sliding fast.
    pub sliding: T,
    /// The torque at which sliding starts.
    pub static_friction: T,
    /// The speed at which one becomes the other.
    pub speed: T,
}

/// See [`Law::Orientation`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Orientation {
    /// Whether the control values are the four numbers of a quaternion, instead of the three
    /// of a rotation vector.
    pub takes_quaternion: bool,
    /// Whether the control values are how fast the attitude to reach turns. That has three
    /// activations then.
    pub is_integrated: bool,
}

impl<T: Real> Law<T> {
    /// What each control value is, in their order.
    #[must_use]
    pub fn control_names(&self) -> Vec<&'static str> {
        match self {
            Self::Affine => vec!["control"],
            Self::Pid(Pid { inputs, .. }) | Self::DcMotor(DcMotor { inputs, .. }) => {
                let Inputs { position, velocity, force, voltage } = *inputs;
                let all = [
                    (position, "position"),
                    (velocity, "velocity"),
                    (force, "force"),
                    (voltage, "voltage"),
                ];
                all.into_iter().filter_map(|(is_there, name)| is_there.then_some(name)).collect()
            }
            Self::Orientation(servo) if servo.takes_quaternion => vec!["w", "x", "y", "z"],
            Self::Orientation(_) => vec!["x", "y", "z"],
        }
    }

    /// What each activation is, in their order. Empty for an affine law, which has at most the
    /// one of its [`Dynamics`](crate::Dynamics).
    #[must_use]
    pub fn activation_names(&self) -> Vec<&'static str> {
        let exists = |states: &[(T, &'static str)]| {
            let states = states.iter().filter(|(state, _)| *state > T::ZERO);
            states.map(|(_, name)| *name).collect()
        };
        match self {
            Self::Pid(pid) => exists(&[(pid.slew_rate, "slew"), (pid.integral_gain, "integral")]),
            Self::DcMotor(motor) => exists(&[
                (motor.slew_rate, "slew"),
                (motor.controller[1], "integral"),
                (motor.heat.resistance, "temperature"),
                (motor.friction.stiffness, "bristle"),
                (motor.electrical_time, "current"),
            ]),
            Self::Orientation(servo) if servo.is_integrated => vec!["x", "y", "z"],
            Self::Affine | Self::Orientation(_) => Vec::new(),
        }
    }

    /// How many control values the actuator has.
    #[must_use]
    pub fn control_count(&self) -> usize {
        self.control_names().len()
    }

    /// How many activations the law needs.
    #[must_use]
    pub fn activation_count(&self) -> usize {
        self.activation_names().len()
    }
}

impl Law<f64> {
    pub(crate) fn cast<T: Real>(&self) -> Law<T> {
        let n = T::from_f64;
        match *self {
            Self::Affine => Law::Affine,
            Self::Orientation(servo) => Law::Orientation(servo),
            Self::Pid(pid) => Law::Pid(Pid {
                inputs: pid.inputs,
                integral_gain: n(pid.integral_gain),
                integral_limit: n(pid.integral_limit),
                slew_rate: n(pid.slew_rate),
                velocity_range: pid.velocity_range.map(Range::cast),
                input_force_range: pid.input_force_range.map(Range::cast),
            }),
            Self::DcMotor(motor) => {
                let DcMotor { heat, friction, .. } = motor;
                Law::DcMotor(DcMotor {
                    inputs: motor.inputs,
                    resistance: n(motor.resistance),
                    constant: n(motor.constant),
                    controller: motor.controller.map(n),
                    slew_rate: n(motor.slew_rate),
                    integral_limit: n(motor.integral_limit),
                    voltage_limit: n(motor.voltage_limit),
                    electrical_time: n(motor.electrical_time),
                    current_rate: n(motor.current_rate),
                    heat: Heat {
                        resistance: n(heat.resistance),
                        capacity: n(heat.capacity),
                        coefficient: n(heat.coefficient),
                        reference: n(heat.reference),
                        ambient: n(heat.ambient),
                    },
                    cogging: motor.cogging.map(n),
                    friction: Bristles {
                        stiffness: n(friction.stiffness),
                        damping: n(friction.damping),
                        sliding: n(friction.sliding),
                        static_friction: n(friction.static_friction),
                        speed: n(friction.speed),
                    },
                })
            }
        }
    }

    pub(crate) fn check<T: Real>(&self) -> Result<(), &'static str> {
        match self {
            Self::Affine | Self::Orientation(_) => Ok(()),
            Self::Pid(pid) => {
                let limits = [pid.integral_limit, pid.slew_rate];
                if !fits::<T>(&[pid.integral_gain]) || !fits_and_not_negative::<T>(&limits) {
                    return Err("the values of its controller must be finite, and its limits not \
                                negative");
                }
                if pid.inputs.voltage {
                    return Err("only a motor can have a voltage as an input");
                }
                if self.activation_count() > 0 && !pid.inputs.position {
                    return Err("a controller with a slew rate or an integral needs the position \
                                as an input");
                }
                Ok(())
            }
            Self::DcMotor(motor) => {
                let DcMotor { inputs, heat, friction, .. } = motor;
                let numbers = [motor.controller, motor.cogging].concat();
                let others = [heat.coefficient, heat.reference, heat.ambient, friction.speed];
                let positive = [
                    motor.constant,
                    motor.slew_rate,
                    motor.integral_limit,
                    motor.voltage_limit,
                    motor.electrical_time,
                    motor.current_rate,
                    heat.resistance,
                    heat.capacity,
                    friction.stiffness,
                    friction.damping,
                    friction.sliding,
                    friction.static_friction,
                ];
                if !fits::<T>(&numbers)
                    || !fits::<T>(&others)
                    || !fits_and_not_negative::<T>(&positive)
                {
                    return Err(
                        "the values of the motor must be finite, and all but the gains of \
                                its controller, the temperatures and the cogging not negative",
                    );
                }
                if T::from_f64(motor.resistance) <= T::ZERO || !fits::<T>(&[motor.resistance]) {
                    return Err("the resistance of the motor must be above zero");
                }
                if heat.resistance > 0.0 && T::from_f64(heat.capacity) <= T::ZERO {
                    return Err("a motor that gets warm needs a heat capacity above zero");
                }
                let has_controller = inputs.position || inputs.velocity || inputs.force;
                if has_controller && T::from_f64(motor.constant) <= T::ZERO {
                    return Err("the controller of a motor needs a motor constant above zero");
                }
                if (motor.slew_rate > 0.0 || motor.controller[1] > 0.0) && !inputs.position {
                    return Err(
                        "a motor with a slew rate or an integral needs the position as an \
                                input",
                    );
                }
                Ok(())
            }
        }
    }
}
