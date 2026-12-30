//! Rotors, batteries and drag areas: their descriptions, their compiled form and
//! what differs between copies. `rustaerial-flight` has the physics.

mod check;
#[cfg(test)]
pub(crate) mod tests;

use std::f64::consts::TAU;
use std::ops;

use rustaerial_math::{Real, Vec3};

pub(crate) use check::{check_battery, check_drag, check_rotor};

use crate::{BodyHandle, Model, Mount, MountSpec, Target};

/// Which way a rotor turns, seen from where its thrust points to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Spin {
    /// As the hands of a clock.
    Clockwise,
    /// Against the hands of a clock, which is the right-hand rule about the
    /// thrust.
    #[default]
    Counterclockwise,
}

/// What the control value of a rotor means.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RotorCommand {
    /// The thrust in still air, in newtons.
    #[default]
    Thrust,
    /// The speed, in rad/s.
    Speed,
    /// The share of the battery voltage that the motor gets, from 0 to 1.
    Throttle,
}

/// The description of a rotor: a propeller with what turns it.
#[derive(Clone, Debug, PartialEq)]
pub struct RotorSpec {
    /// Empty, or a name that no other rotor has.
    pub name: String,
    /// The number of the actuator that commands it. The command is the force that
    /// the actuator would have, with its limits and dynamics but before its gear.
    /// The actuator itself then pushes nothing.
    pub actuator: usize,
    /// Where it is, with its thrust along the z axis there. The actuator must have
    /// no target then. `None` puts it in the place of the actuator, which must act
    /// on a site: the thrust is along the first half of its gear.
    pub place: Option<MountSpec>,
    /// Which way it turns.
    pub spin: Spin,
    /// What the command means.
    pub command: RotorCommand,
    /// In metres.
    pub diameter: f64,
    /// The moment of inertia of all that turns, about its axis, in kg m^2. The body
    /// must have it too, as if the rotor stood still.
    pub inertia: f64,
    /// Thrust / (density * turns per second^2 * diameter^4).
    pub thrust: CoefficientSpec,
    /// Power / (density * turns per second^3 * diameter^5).
    pub power: CoefficientSpec,
    /// What turns it.
    pub drive: RotorDrive<f64>,
}

/// The description of a coefficient of a propeller.
#[derive(Clone, Debug, PartialEq)]
pub enum CoefficientSpec {
    /// The same at every advance ratio.
    Constant(f64),
    /// Pairs of advance ratio and coefficient, with growing ratios. Between them
    /// the coefficient is on a straight line; before the first and after the last
    /// it stays the same.
    Table(Vec<[f64; 2]>),
}

impl CoefficientSpec {
    fn points(&self) -> Vec<[f64; 2]> {
        match self {
            Self::Constant(value) => vec![[0.0, *value]],
            Self::Table(points) => points.clone(),
        }
    }

    /// The coefficient in still air. `None` for a table without points.
    #[must_use]
    pub fn in_still_air(&self) -> Option<f64> {
        let points = self.points();
        let after = points.partition_point(|[ratio, _]| *ratio < 0.0);
        let [ratio, value] = *points.get(after).or(points.last())?;
        let before = after.checked_sub(1).filter(|_| after < points.len());
        Some(before.map_or(value, |before| {
            let [ratio_before, value_before] = points[before];
            value_before + (value - value_before) * (-ratio_before / (ratio - ratio_before))
        }))
    }
}

/// What turns a rotor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RotorDrive<T> {
    /// Nothing is known but how fast it reacts: the speed follows the commanded
    /// one with this time constant in seconds. Uses no battery.
    Lag(T),
    /// An electric motor with a speed controller.
    Motor {
        /// The motor.
        motor: Motor<T>,
        /// The number of the battery that feeds it.
        battery: usize,
    },
}

/// The constants of an electric motor, as in its data sheet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motor<T> {
    /// Its speed for each volt without load, in rad/s.
    pub speed_constant: T,
    /// The resistance of its windings, in ohm.
    pub resistance: T,
    /// The current that it needs to turn without load, in ampere.
    pub no_load_current: T,
    /// The largest current through the windings, in ampere.
    pub current_limit: Option<T>,
}

/// The description of a battery. Without current, its voltage falls with the
/// charge on a straight line. Once empty, it gives none.
#[derive(Clone, Debug, PartialEq)]
pub struct BatterySpec {
    /// Empty, or a name that no other battery has.
    pub name: String,
    /// The voltage without current when it is full.
    pub full_voltage: f64,
    /// The same right before it is empty.
    pub empty_voltage: f64,
    /// How much charge it holds, in coulomb.
    pub capacity: f64,
    /// Its internal resistance, in ohm.
    pub resistance: f64,
}

/// The description of the drag of a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DragSpec {
    /// The body. The simple fluid forces no longer act on it.
    pub body: BodyHandle,
    /// The area that air along each axis of the body meets, in m^2.
    pub area: Vec3<f64>,
    /// The drag coefficient.
    pub coefficient: f64,
}

/// A compiled rotor. [`RotorSpec`] explains the fields that both have.
#[derive(Clone, Debug, PartialEq)]
pub struct Rotor<T> {
    /// The number of the actuator that commands it.
    pub actuator: usize,
    /// The body that it is on.
    pub body: usize,
    /// The place of its centre in the body.
    pub position: Vec3<T>,
    /// The direction of its thrust in the body. Length one.
    pub axis: Vec3<T>,
    /// 1 if it turns about `axis` by the right-hand rule, -1 if it turns the other
    /// way.
    pub spin: T,
    /// What the command means.
    pub command: RotorCommand,
    /// The command for each unit of force of the actuator: the length of its gear
    /// for a thrust, otherwise 1.
    pub gear: T,
    /// In metres.
    pub diameter: T,
    /// The moment of inertia of all that turns.
    pub inertia: T,
    /// The thrust coefficient: its points in [`Model::curve_points`].
    pub thrust: ops::Range<usize>,
    /// The power coefficient, in the same way.
    pub power: ops::Range<usize>,
    /// The thrust coefficient in still air, which turns a thrust into a speed.
    pub still_thrust: T,
    /// What turns it.
    pub drive: RotorDrive<T>,
}

/// A point of a coefficient over the advance ratio.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvePoint<T> {
    /// The advance ratio.
    pub ratio: T,
    /// The coefficient.
    pub value: T,
}

/// A compiled battery. [`BatterySpec`] explains the fields.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Battery<T> {
    /// The voltage without current when it is full.
    pub full_voltage: T,
    /// The same right before it is empty.
    pub empty_voltage: T,
    /// How much charge it holds, in coulomb.
    pub capacity: T,
    /// Its internal resistance, in ohm.
    pub resistance: T,
}

impl<T: Real> Battery<T> {
    /// The share of the charge that is left, from 0 to 1.
    #[must_use]
    pub fn charge_left(&self, state: &BatteryState<T>) -> T {
        let left = T::ONE - state.charge_used / self.capacity;
        let left = left.select_less(T::ZERO, T::ZERO, left);
        left.select_less(T::ONE, left, T::ONE)
    }

    /// The voltage without current.
    #[must_use]
    pub fn open_voltage(&self, state: &BatteryState<T>) -> T {
        let left = self.charge_left(state);
        if left == T::ZERO {
            return T::ZERO;
        }
        self.empty_voltage + (self.full_voltage - self.empty_voltage) * left
    }
}

/// The compiled drag of a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drag<T> {
    /// The body.
    pub body: usize,
    /// For each axis of the body, the area times the drag coefficient, in m^2.
    pub area: Vec3<T>,
}

/// The numbers of one [`RotorState`].
pub(crate) const ROTOR_SIZE: usize = 3;

/// What differs between copies of a rotor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotorState<T> {
    /// How fast it turns against its body, in rad/s. Never negative: the spin of
    /// the rotor gives the direction.
    pub speed: T,
    /// The share of the rotor that works, from 0 for a failed one to 1. Thrust,
    /// torque, turning momentum and current are only this share of those of a
    /// healthy rotor. The speed is that of a healthy one. It stays until changed.
    pub effectiveness: T,
    /// In how many steps the advance ratio was outside of a table. It only grows;
    /// write zero to count anew.
    pub steps_outside: T,
}

/// A healthy rotor that stands still.
impl<T: Real> Default for RotorState<T> {
    fn default() -> Self {
        Self { speed: T::ZERO, effectiveness: T::ONE, steps_outside: T::ZERO }
    }
}

impl<T: Real> RotorState<T> {
    pub(crate) fn to_array(self) -> [T; ROTOR_SIZE] {
        [self.speed, self.effectiveness, self.steps_outside]
    }

    pub(crate) fn from_array([speed, effectiveness, steps_outside]: [T; ROTOR_SIZE]) -> Self {
        Self { speed, effectiveness, steps_outside }
    }
}

/// The numbers of one [`BatteryState`].
pub(crate) const BATTERY_SIZE: usize = 4;

/// What differs between copies of a battery.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatteryState<T> {
    /// The charge that was taken from it since it was full, in coulomb. The last
    /// step before it is empty can take a little more than there is.
    pub charge_used: T,
    /// What rounding took from `charge_used` so far. In 32 bit, the charge of a
    /// single step is not much larger than that.
    pub charge_carry: T,
    /// The voltage at its contacts during the last step. The next one begins its
    /// search there, which changes nothing but rounding.
    pub voltage: T,
    /// The current during the last step, in ampere.
    pub current: T,
}

impl<T: Real> BatteryState<T> {
    /// Takes charge from it, with the summation of
    /// [`State::advance`](crate::State::advance).
    #[inline]
    pub fn take(&mut self, charge: T) {
        let part = charge - self.charge_carry;
        let sum = self.charge_used + part;
        self.charge_carry = (sum - self.charge_used) - part;
        self.charge_used = sum;
    }

    pub(crate) fn to_array(self) -> [T; BATTERY_SIZE] {
        [self.charge_used, self.charge_carry, self.voltage, self.current]
    }

    pub(crate) fn from_array(values: [T; BATTERY_SIZE]) -> Self {
        let [charge_used, charge_carry, voltage, current] = values;
        Self { charge_used, charge_carry, voltage, current }
    }
}

impl RotorSpec {
    /// The size of the torque on the body for each newton of thrust, in still air
    /// and at a constant speed. This follows from the coefficients and the
    /// diameter. A file reader can compare it with the gear of the actuator that
    /// the rotor replaces. `None` if a table has no points.
    #[must_use]
    pub fn torque_per_thrust(&self) -> Option<f64> {
        let (thrust, power) = (self.thrust.in_still_air()?, self.power.in_still_air()?);
        Some(power / (TAU * thrust) * self.diameter)
    }
}

/// Adds a described rotor to a model that has all bodies and actuators.
pub(crate) fn add_rotor<T: Real>(model: &mut Model<T>, spec: &RotorSpec) {
    let n = T::from_f64;
    let (mount, direction) = match (&spec.place, &model.actuators[spec.actuator]) {
        (Some(place), _) => (Mount::compiled(model, place), Vec3::new(0.0, 0.0, 1.0)),
        (None, actuator) => {
            let [x, y, z, ..] = actuator.gear.map(Real::to_f64);
            // The check made sure that the actuator has a site.
            let Target::Site(site) = actuator.target else { return };
            (site, Vec3::new(x, y, z))
        }
    };
    let length = direction.norm();
    let mut curve = |coefficient: &CoefficientSpec| {
        let first = model.curve_points.len();
        let points = coefficient.points().into_iter();
        let points = points.map(|[ratio, value]| CurvePoint { ratio: n(ratio), value: n(value) });
        model.curve_points.extend(points);
        first..model.curve_points.len()
    };
    let rotor = Rotor {
        actuator: spec.actuator,
        body: mount.body,
        position: mount.frame.position,
        axis: mount.frame.rotation * (direction * (1.0 / length)).cast(),
        spin: if spec.spin == Spin::Clockwise { -T::ONE } else { T::ONE },
        command: spec.command,
        gear: if spec.command == RotorCommand::Thrust { n(length) } else { T::ONE },
        diameter: n(spec.diameter),
        inertia: n(spec.inertia),
        thrust: curve(&spec.thrust),
        power: curve(&spec.power),
        still_thrust: n(spec.thrust.in_still_air().unwrap_or_default()),
        drive: match spec.drive {
            RotorDrive::Lag(time) => RotorDrive::Lag(n(time)),
            RotorDrive::Motor { motor, battery } => {
                let motor = Motor {
                    speed_constant: n(motor.speed_constant),
                    resistance: n(motor.resistance),
                    no_load_current: n(motor.no_load_current),
                    current_limit: motor.current_limit.map(n),
                };
                RotorDrive::Motor { motor, battery }
            }
        },
    };
    model.actuators[spec.actuator].commands_rotor = true;
    model.rotors.push(rotor);
    model.rotor_names.push(spec.name.clone());
}

pub(crate) fn add_battery<T: Real>(model: &mut Model<T>, spec: &BatterySpec) {
    let n = T::from_f64;
    model.battery_names.push(spec.name.clone());
    model.batteries.push(Battery {
        full_voltage: n(spec.full_voltage),
        empty_voltage: n(spec.empty_voltage),
        capacity: n(spec.capacity),
        resistance: n(spec.resistance),
    });
}

pub(crate) fn add_drag<T: Real>(model: &mut Model<T>, spec: &DragSpec) {
    let body = model.numbers[spec.body.0];
    model.drags.push(Drag { body, area: (spec.area * spec.coefficient).cast() });
}
