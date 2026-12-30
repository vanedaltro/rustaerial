//! What a description must fulfil, so that no step divides by zero.

use rustaerial_math::{Real, Vec3};

use super::{
    BatterySpec, CoefficientSpec, DragSpec, Motor, RotorCommand, RotorDrive, RotorSpec, Spin,
};
use crate::builder::{fits, fits_and_not_negative};
use crate::{ActuatorSpec, TargetSpec};

/// Whether every value is finite and above zero, also after rounding to `T`.
fn fits_above_zero<T: Real>(values: &[f64]) -> bool {
    fits::<T>(values) && values.iter().all(|&value| T::from_f64(value) > T::ZERO)
}

/// Checks a rotor without the body of its place. `actuator` is the one that
/// commands it, `batteries` how many there are.
pub(crate) fn check_rotor<T: Real>(
    spec: &RotorSpec,
    actuator: Option<&ActuatorSpec>,
    batteries: usize,
) -> Result<(), String> {
    let actuator = actuator.ok_or("there is no such actuator")?;
    check_place::<T>(spec, actuator)?;
    // The fifth power is what the torque needs.
    if !fits_above_zero::<T>(&[spec.diameter, spec.diameter.powi(5)]) {
        return Err("diameter must be finite and above zero".into());
    }
    if !fits_and_not_negative::<T>(&[spec.inertia]) {
        return Err("inertia must be finite and not negative".into());
    }
    let still_thrust = check_coefficient::<T>(&spec.thrust, "thrust")?;
    if !fits_above_zero::<T>(&[still_thrust]) {
        return Err("the thrust coefficient in still air must be above zero".into());
    }
    if check_coefficient::<T>(&spec.power, "power")? < 0.0 {
        return Err("the power coefficient in still air must not be negative".into());
    }
    match spec.drive {
        RotorDrive::Lag(time) => {
            if !fits_and_not_negative::<T>(&[time]) {
                return Err("time constant must be finite and not negative".into());
            }
            if spec.command == RotorCommand::Throttle {
                return Err("a throttle command needs a motor and a battery".into());
            }
        }
        RotorDrive::Motor { motor, battery } => {
            check_motor::<T>(&motor)?;
            if battery >= batteries {
                return Err("there is no such battery".into());
            }
            if !fits_above_zero::<T>(&[spec.inertia]) {
                return Err("a rotor with a motor needs an inertia above zero".into());
            }
        }
    }
    Ok(())
}

fn check_place<T: Real>(spec: &RotorSpec, actuator: &ActuatorSpec) -> Result<(), &'static str> {
    if spec.place.is_some() {
        return match actuator.target {
            TargetSpec::Nothing => Ok(()),
            _ => Err("a rotor with its own place needs an actuator without a target"),
        };
    }
    if !matches!(actuator.target, TargetSpec::Site { reference: None, .. }) {
        return Err("a rotor can only replace an actuator that acts on a site");
    }
    let [x, y, z, u, v, w] = actuator.gear;
    let (force, torque) = (Vec3::new(x, y, z), Vec3::new(u, v, w));
    if !fits_above_zero::<T>(&[force.norm()]) {
        return Err("the actuator that a rotor replaces needs a gear with a force");
    }
    // Air holds the propeller back, and so turns the body against the spin.
    let wanted = if spec.spin == Spin::Clockwise { 1.0 } else { -1.0 };
    if torque.dot(force) * wanted < 0.0 {
        return Err("the rotor turns the wrong way: the torque in the gear of its actuator has \
                    the other sign");
    }
    Ok(())
}

/// The coefficient in still air.
fn check_coefficient<T: Real>(spec: &CoefficientSpec, name: &str) -> Result<f64, String> {
    let points = spec.points();
    if !fits::<T>(points.as_flattened()) {
        return Err(format!("the {name} coefficient must be finite"));
    }
    let grows = |pair: &[[f64; 2]]| T::from_f64(pair[0][0]) < T::from_f64(pair[1][0]);
    if !points.windows(2).all(grows) {
        return Err(format!("the advance ratios of the {name} table must grow"));
    }
    spec.in_still_air().ok_or_else(|| format!("the {name} table has no points"))
}

fn check_motor<T: Real>(motor: &Motor<f64>) -> Result<(), &'static str> {
    let Motor { speed_constant, resistance, no_load_current, current_limit } = *motor;
    if !fits_above_zero::<T>(&[speed_constant, 1.0 / speed_constant, resistance, 1.0 / resistance])
    {
        return Err("speed constant and resistance of the motor must be finite and above zero");
    }
    if !fits_and_not_negative::<T>(&[no_load_current]) {
        return Err("no-load current of the motor must be finite and not negative");
    }
    if current_limit.is_some_and(|limit| !fits_above_zero::<T>(&[limit])) {
        return Err("current limit of the motor must be finite and above zero");
    }
    Ok(())
}

pub(crate) fn check_battery<T: Real>(spec: &BatterySpec) -> Result<(), &'static str> {
    if !fits_above_zero::<T>(&[spec.capacity, 1.0 / spec.capacity]) {
        return Err("capacity must be finite and above zero");
    }
    if !fits_above_zero::<T>(&[spec.empty_voltage, spec.full_voltage])
        || spec.empty_voltage > spec.full_voltage
    {
        return Err("voltages must be finite and above zero, and that of the empty battery not \
                    more than that of the full one");
    }
    if !fits_and_not_negative::<T>(&[spec.resistance]) {
        return Err("resistance must be finite and not negative");
    }
    Ok(())
}

pub(crate) fn check_drag<T: Real>(spec: &DragSpec) -> Result<(), &'static str> {
    let area = spec.area.to_array();
    let own = [spec.coefficient, area[0], area[1], area[2]];
    if !fits_and_not_negative::<T>(&own) || !fits::<T>(&area.map(|area| area * spec.coefficient)) {
        return Err("area and drag coefficient must be finite and not negative");
    }
    Ok(())
}
