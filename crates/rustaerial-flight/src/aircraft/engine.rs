//! Electric motors with propellers, as `docs/notes/jsbsim-electric.md` describes them.

use rustaerial_math::{Real, SpatialForce};
use rustaerial_model::aircraft::{AircraftWork, Engine, EngineResult};

use super::look::Look;

/// Computes the forces of all engines on the body, in its axes and about its origin.
pub(super) fn apply<T: Real>(look: &Look<'_, T>, work: &mut AircraftWork<T>) {
    let mut sum = SpatialForce::ZERO;
    for (engine, result) in look.aircraft.engines.iter().zip(&mut work.engines) {
        let speed = look.stored(engine.speed);
        *result = turn(look, engine, speed);
        let place = look.aircraft.geometry.to_body(engine.place);
        let mut force = SpatialForce::at_point(engine.shaft * result.thrust, place);
        let momentum = engine.gyro * engine.inertia * speed;
        let gyroscopic = engine.shaft.cross(look.angular) * momentum;
        force.angular += engine.shaft * result.torque + gyroscopic;
        sum += force;
    }
    work.propulsion = sum;
}

/// What one engine does at this speed of its propeller.
fn turn<T: Real>(look: &Look<'_, T>, engine: &Engine<T>, speed: T) -> EngineResult<T> {
    let n = T::from_f64;
    let larger = |a: T, b: T| b.select_less(a, a, b);
    // Revolutions in a second.
    let turns = speed / (T::TWO * T::PI);

    // The motor. At rest, friction holds it until the current is large enough.
    let voltage = engine.voltage * look.stored(engine.throttle);
    let current = (voltage - speed / engine.speed_constant) / engine.resistance;
    let friction = if speed > T::ZERO {
        engine.no_load_current
    } else {
        let most = engine.no_load_current;
        let low = current.select_less(-most, -most, current);
        most.select_less(low, most, low)
    };
    let torque = (current - friction) / engine.speed_constant;
    // Without any speed it would have no power to begin with.
    let power = torque * larger(speed, n(1e-4) * T::PI / n(30.0));

    // The propeller.
    let arm = look.aircraft.geometry.to_body(engine.place) - look.center;
    let air = look.air();
    let along = (look.air_velocity + look.angular.cross(arm)).dot(engine.shaft);
    let diameter = engine.diameter;
    let slow = n(0.01);
    let advance_ratio = along / if turns > slow { turns * diameter } else { diameter };
    let coefficient = |number: usize| {
        let tables = &look.aircraft.tables;
        let inputs = [advance_ratio, T::ZERO, T::ZERO];
        tables.look_up(engine.tables[number], inputs) * engine.factors[number]
    };
    let (square, fast) = (diameter * diameter, larger(turns, slow));
    let thrust_coefficient = coefficient(0);
    let thrust = thrust_coefficient * air.density * turns * turns * square * square;
    let air_power = coefficient(1) * air.density * fast * fast * fast * square * square * diameter;

    // The disc of a propeller takes in air that is already faster than far before it.
    let disc = T::PI / n(4.0) * square;
    // Without air there is no thrust either.
    let share = if air.density > T::ZERO { thrust / (air.density * disc) } else { T::ZERO };
    let pushed = along * along.abs() + T::TWO * share;
    let root = pushed.abs().sqrt();
    let inside = if pushed > T::ZERO { root } else { -root };
    let tips = turns * diameter * T::PI;
    EngineResult {
        thrust,
        torque: -engine.sense * power / larger(speed, slow),
        power,
        current,
        advance_ratio,
        thrust_coefficient,
        air_power,
        tip_mach: (tips * tips + along * along).sqrt() / air.speed_of_sound,
        induced_velocity: (inside - along) * T::HALF,
        acceleration: (power - air_power)
            / (engine.inertia * if speed > slow { speed } else { T::ONE }),
    }
}

/// Notes the speeds at the end of the step. `next` has the numbers of all aircraft.
pub(super) fn remember<T: Real>(look: &Look<'_, T>, work: &AircraftWork<T>, next: &mut [T]) {
    let aircraft = look.aircraft;
    if aircraft.engines.is_empty() {
        return;
    }
    // The number for the past grows once more here, so that the first step is known. It is
    // computed twice, and its forces are all that JSBSim has before its own first step.
    let past = look.numbers()[aircraft.numbers.start];
    if past <= T::ONE {
        next[aircraft.numbers.start] = past + T::ONE;
        return;
    }
    next[aircraft.numbers.start] = past;
    let step = look.input.model.options().timestep;
    for (engine, result) in aircraft.engines.iter().zip(&work.engines) {
        let speed = look.stored(engine.speed) + result.acceleration * step;
        // Written like this, NaN stays, and then the step fails.
        let speed = if speed < T::ZERO { T::ZERO } else { speed };
        next[aircraft.stored + engine.speed] = speed;
    }
}

/// Notes the speeds at which the torque of each motor is that of the air, for the throttle and the
/// motion of `look`. `next` has the numbers of all aircraft.
pub(super) fn settle<T: Real>(look: &Look<'_, T>, next: &mut [T]) {
    for engine in &look.aircraft.engines {
        next[look.aircraft.stored + engine.speed] = settled_speed(look, engine);
    }
}

/// More rounds than 64 bit need.
const MOST_ROUNDS: usize = 200;

/// By regula falsi with the change of Illinois, which never leaves the two speeds between which
/// the balance is: M. Dowell and P. Jarratt, "A modified regula falsi method for computing the root
/// of an equation", *BIT* 11, 1971.
fn settled_speed<T: Real>(look: &Look<'_, T>, engine: &Engine<T>) -> T {
    let gain = |speed: T| turn(look, engine, speed).acceleration;
    // So slow that the limits near rest hold no more.
    let mut low = T::from_f64(0.1);
    let mut at_low = gain(low);
    let turns = at_low > T::ZERO;
    if !turns {
        return T::ZERO;
    }
    let voltage = engine.voltage * look.stored(engine.throttle);
    let mut high = T::TWO * low + (voltage * engine.speed_constant).abs();
    let mut at_high = gain(high);
    // Air from the front can drive it beyond the speed that the voltage gives.
    let mut rounds = 0;
    while at_high > T::ZERO && rounds < MOST_ROUNDS {
        (low, at_low) = (high, at_high);
        high *= T::TWO;
        at_high = gain(high);
        rounds += 1;
    }
    if at_high > T::ZERO {
        return low;
    }
    let mut last = low;
    for _ in 0..MOST_ROUNDS {
        let speed = high - at_high * (high - low) / (at_high - at_low);
        let at_speed = gain(speed);
        if at_speed == T::ZERO || (speed - last).abs() <= T::EPSILON * speed {
            return speed;
        }
        last = speed;
        if (at_speed > T::ZERO) == (at_high > T::ZERO) {
            (high, at_high) = (speed, at_speed);
            at_low *= T::HALF;
        } else {
            (low, at_low) = (high, at_high);
            (high, at_high) = (speed, at_speed);
        }
    }
    last
}
