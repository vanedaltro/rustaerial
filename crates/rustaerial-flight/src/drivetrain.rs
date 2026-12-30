//! Speed controller, motor and battery: how fast each rotor turns at the end of a
//! step.
//!
//! The step is implicit (backward Euler): all torques, currents and voltages are
//! those at its end. This is stable however fast a rotor reacts, and never goes
//! beyond the speed at which the torques balance.
//!
//! A motor with the speed constant `1/k`, the resistance `R` and the current `i`
//! follows
//!
//! ```text
//! voltage = R i + k speed
//! torque  = k (i - no-load current)
//! inertia * change of speed = torque - torque of the air
//! ```
//!
//! The speed controller passes on a share of the battery voltage. It loses no power,
//! so the battery gives `i` times this share. It cannot brake: the current is never
//! below zero, and a rotor that is too fast is slowed down by air and friction.

use rustaerial_math::Real;
use rustaerial_model::{Battery, BatteryState, Motor, Rotor, RotorCommand};

use crate::propeller::Air;

/// More than needed in 64 bit if each change is 3/4 of the one before.
const MOST_ROUNDS: usize = 80;

/// What a rotor should do.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Demand<T> {
    /// Reach this speed as soon as voltage and current allow.
    Speed(T),
    /// Use this share of the battery voltage.
    Share(T),
}

impl<T: Real> Demand<T> {
    #[inline]
    pub fn new(rotor: &Rotor<T>, command: T, air: &Air<'_, T>) -> Self {
        let command = command * rotor.gear;
        let not_negative = command.select_less(T::ZERO, T::ZERO, command);
        match rotor.command {
            RotorCommand::Thrust => Self::Speed(air.speed_for(command, rotor.still_thrust)),
            RotorCommand::Speed => Self::Speed(not_negative),
            RotorCommand::Throttle => {
                Self::Share(T::ONE.select_less(command, T::ONE, not_negative))
            }
        }
    }
}

/// The speed after `step` that follows a commanded one with a time constant. Exact,
/// so it does not depend on the size of the steps.
#[inline]
pub(crate) fn follow<T: Real>(speed: T, target: T, time_constant: T, step: T) -> T {
    let least = T::from_f64(rustaerial_math::MINIMUM);
    let time = time_constant.select_less(least, least, time_constant);
    target + (speed - target) * (-step / time).exp()
}

/// A rotor with a motor during one step.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Electric<'a, T> {
    pub air: Air<'a, T>,
    pub motor: Motor<T>,
    /// The voltage for each rad/s, which is also the torque for each ampere.
    pub emf: T,
    pub demand: Demand<T>,
    /// The speed at the start.
    pub speed: T,
    /// The inertia divided by the step. Zero asks for the speed in the end.
    pub inertia: T,
}

/// What a rotor does if the battery has a certain voltage.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Draw<T> {
    /// The speed at the end of the step.
    pub speed: T,
    /// The current from the battery, and how fast it grows with the voltage.
    pub current: T,
    pub current_slope: T,
}

impl<T: Real> Electric<'_, T> {
    #[inline]
    pub fn draw(&self, voltage: T) -> Draw<T> {
        // The controller gives no current to a rotor that turns faster than this.
        let idle = match self.demand {
            Demand::Speed(target) => target,
            Demand::Share(share) => share * voltage / self.emf,
        };
        if idle <= T::ZERO {
            return self.coasting(self.speed);
        }
        // Air from the front can keep a rotor above that speed.
        if self.speed > idle && self.air.has_power_table() {
            let draw = self.coasting(self.speed);
            if draw.speed >= idle {
                return draw;
            }
        }
        // From here on, the speed at the end is on the way from this one.
        let start = idle.select_less(self.speed, idle, self.speed);
        let target = match self.demand {
            Demand::Share(share) => return self.driven(share, voltage, start),
            Demand::Speed(target) => target,
        };
        // What the motor needs to have this speed at the end of the step.
        let (Motor { resistance, no_load_current, current_limit, .. }, emf) =
            (self.motor, self.emf);
        let torque = self.inertia * (target - self.speed) + self.air.torque(target);
        let current = torque / emf + no_load_current;
        let needed = resistance * current + emf * target;
        if current <= T::ZERO {
            // The air drives it on.
            self.coasting(target)
        } else if needed > voltage {
            self.driven(T::ONE, voltage, start)
        } else if let Some(limit) = current_limit.filter(|limit| current > *limit) {
            self.limited(limit, voltage, start)
        } else {
            Draw::of_power(target, current * needed, voltage)
        }
    }

    /// With this share of the voltage at the motor.
    #[inline]
    fn driven(&self, share: T, voltage: T, start: T) -> Draw<T> {
        let Motor { resistance, no_load_current, current_limit, .. } = self.motor;
        let emf = self.emf;
        let at_rest = share * voltage / resistance;
        let torque = self.inertia * self.speed + emf * (at_rest - no_load_current);
        let per_speed = self.inertia + emf * emf / resistance;
        let (speed, slope) = self.air.balance(per_speed, torque, start);
        let current = at_rest - emf * speed / resistance;
        if current <= T::ZERO {
            // From the speed without current, or from above it.
            let idle = share * voltage / emf;
            return self.coasting(idle.select_less(self.speed, self.speed, idle));
        }
        if let Some(limit) = current_limit.filter(|limit| current > *limit) {
            // Above this speed the current is smaller than the limit.
            let most = (at_rest - limit) * resistance / emf;
            return self.limited(limit, voltage, most.select_less(start, most, start));
        }
        // A rotor that friction holds does not follow the voltage.
        let speed_slope = if speed > T::ZERO { emf * share / resistance / slope } else { T::ZERO };
        let current_slope = share * (share - emf * speed_slope) / resistance;
        Draw { speed, current: share * current, current_slope }
    }

    /// With the largest current.
    fn limited(&self, limit: T, voltage: T, start: T) -> Draw<T> {
        let Motor { resistance, no_load_current, .. } = self.motor;
        let torque = self.inertia * self.speed + self.emf * (limit - no_load_current);
        let (speed, _) = self.air.balance(self.inertia, torque, start);
        Draw::of_power(speed, limit * (resistance * limit + self.emf * speed), voltage)
    }

    /// Without current.
    #[inline]
    fn coasting(&self, start: T) -> Draw<T> {
        let friction = self.motor.no_load_current * self.emf;
        let torque = self.inertia * self.speed - friction;
        let (speed, _) = self.air.balance(self.inertia, torque, start);
        Draw { speed, current: T::ZERO, current_slope: T::ZERO }
    }
}

impl<T: Real> Draw<T> {
    /// A rotor that takes the same power at any voltage.
    fn of_power(speed: T, power: T, voltage: T) -> Self {
        let current = power / voltage;
        Self { speed, current, current_slope: -current / voltage }
    }
}

/// Finds the voltage and current of a battery during a step. `draw` tells for a
/// voltage how much current all its rotors take, and how fast that grows with the
/// voltage.
///
/// The equation is `voltage + resistance * current(voltage) = open voltage`. The left
/// side is negative or zero at no voltage and too large at the open one, so there is
/// a solution in between.
///
/// A rotor that keeps its speed takes the same power at any voltage, so less current
/// at a higher one. There can then be several solutions. The highest is wanted, which
/// a battery comes to when rotors are switched on. At most one is above half of the
/// open voltage: there, the battery gives less power the higher its voltage is, while
/// rotors never take less. So the search can begin at the voltage of the last step,
/// which is mostly close, if both are above half. Else it begins at the open one.
/// Only the power of a table that jumps up and down may break this rule.
pub(crate) fn share_voltage<T: Real>(
    battery: &Battery<T>,
    state: &mut BatteryState<T>,
    mut draw: impl FnMut(T) -> (T, T),
) {
    let open = battery.open_voltage(state);
    let (last, half) = (state.voltage, open * T::HALF);
    let mut is_near = last > half && last < open;
    loop {
        let start = if is_near { last } else { open };
        search_voltage(battery, state, open, start, &mut draw);
        if !is_near || state.voltage > half {
            return;
        }
        is_near = false;
    }
}

/// Newton's method, with bisection where that does not get closer.
#[inline]
fn search_voltage<T: Real>(
    battery: &Battery<T>,
    state: &mut BatteryState<T>,
    open: T,
    start: T,
    draw: &mut impl FnMut(T) -> (T, T),
) {
    let (mut lower, mut upper) = (T::ZERO, open);
    let mut voltage = start;
    // The error after a step of Newton's method is about the square of its size.
    let close = T::EPSILON.sqrt() * open;
    let mut most_change = open;
    for _ in 0..MOST_ROUNDS {
        let (current, current_slope) = draw(voltage);
        state.current = current;
        let excess = voltage + battery.resistance * current - open;
        if excess > T::ZERO {
            upper = voltage;
        } else {
            lower = voltage;
        }
        let slope = T::ONE + battery.resistance * current_slope;
        let mut next = voltage - excess / slope;
        let mut change = (next - voltage).abs();
        // Both edges were tried already. And where a motor begins or stops to take
        // current, the slope jumps, and the steps could go back and forth for ever.
        let is_useful = slope > T::ZERO
            && (change <= close || lower < next && next < upper && change < most_change);
        if !is_useful {
            next = (lower + upper) * T::HALF;
            change = (next - voltage).abs();
        }
        voltage = next;
        if change <= close {
            break;
        }
        most_change = change * T::from_f64(0.75);
    }
    state.voltage = voltage;
}
