//! The forces of the ground on aircraft, as `docs/notes/jsbsim-ground.md` describes them.

use rustaerial_math::{Real, SpatialForce, SpatialMotion, Vec3};
use rustaerial_model::aircraft::{
    AircraftWork, Contact, ContactKind, ContactResult, Damping, Friction, GroundState, Part,
    Register, Signal,
};

use super::look::Look;
use super::{program, publish};

/// Below this speed a bare point sticks, and a wheel keeps its slip angle: 0.001 ft/s.
const STILL: f64 = 0.001 * 0.3048;
/// A castered wheel turns only above this speed: 0.1 ft/s.
const CASTER_SPEED: f64 = 0.1 * 0.3048;
/// How much slower a wheel in the air turns each second: 13 ft/s.
const SPIN_DOWN: f64 = 13.0 * 0.3048;
/// JSBSim gives up after as many rounds.
const ROUNDS: usize = 50;

/// What is the same for all points of an aircraft at one moment.
struct Ground<T> {
    /// Up, in body axes.
    up: Vec3<T>,
    step: T,
    is_solid: bool,
    static_factor: T,
    rolling_factor: T,
    gear_position: T,
}

/// Computes the force of the ground on the body without friction, in its axes and about its
/// origin.
pub(super) fn apply<T: Real>(look: &Look<'_, T>, work: &mut AircraftWork<T>) {
    let aircraft = look.aircraft;
    let parts = &aircraft.ground;
    if parts.contacts.is_empty() {
        program::run(&parts.program, &aircraft.tables, &mut work.registers);
        return;
    }
    let value = |register: Register| work.registers[register.index()];
    let GroundState { solid, static_factor, rolling_factor, gear_position } = parts.state;
    let ground = Ground {
        up: look.rotation.z,
        step: look.input.model.options().timestep,
        is_solid: value(solid) != T::ZERO,
        static_factor: value(static_factor),
        rolling_factor: value(rolling_factor),
        gear_position: value(gear_position),
    };
    for (contact, result) in parts.contacts.iter().zip(&mut work.contacts) {
        let before = contact.before.map(|register| work.registers[register.index()]);
        *result = touch(look, &ground, contact, before, &work.registers);
    }
    // The functions see how the points touch the ground now.
    publish(look, Part::Ground, work);
    program::run(&parts.program, &aircraft.tables, &mut work.registers);
    let mut sum = SpatialForce::ZERO;
    for (contact, result) in parts.contacts.iter().zip(&mut work.contacts) {
        if result.is_touching {
            press(look, &ground, contact, &work.registers, result);
            let force = ground.up * result.normal_force;
            sum += SpatialForce::at_point(force, look.center + result.point);
        }
    }
    work.ground = sum;
}

/// Finds out whether and how a point touches the ground.
fn touch<T: Real>(
    look: &Look<'_, T>,
    ground: &Ground<T>,
    contact: &Contact<T>,
    [steering, slip, wheel_speed, rolling_force, side_force]: [T; 5],
    registers: &[T],
) -> ContactResult<T> {
    let n = T::from_f64;
    let stored = |number: usize| look.stored(contact.stored + number);
    let is_wheel = contact.kind == ContactKind::Wheel;
    let place = look.aircraft.geometry.to_body(Vec3::new(stored(0), stored(1), stored(2)));
    let pose = &look.input.bodies[look.aircraft.body].pose;
    let height = pose.point_to_parent(place).z;

    let is_castered = stored(7) != T::ZERO;
    let steered = contact.steering.map_or(T::ZERO, |register| registers[register.index()]);
    let mut result = ContactResult {
        height: height.select_less(T::ZERO, T::ZERO, height),
        steering: if is_castered { steering } else { steered },
        ..ContactResult::default()
    };
    // The position of the whole gear counts unless it is entirely out.
    let own = if ground.gear_position == T::ONE { stored(6) } else { ground.gear_position };
    let is_out = !contact.is_retractable || own > n(0.99);
    result.is_touching = is_out && height < T::ZERO && (!is_wheel || ground.is_solid);
    if !result.is_touching {
        let slower = wheel_speed - n(SPIN_DOWN) * ground.step;
        result.wheel_speed = slower.select_less(T::ZERO, T::ZERO, slower);
        return result;
    }

    // A strut only moves along its own axis, a bare point along that of the ground.
    let (axis, share) = if is_wheel {
        let axis = contact.strut_axes * Vec3::new(T::ZERO, T::ZERO, T::ONE);
        (axis, axis.dot(ground.up))
    } else {
        (ground.up, T::ONE)
    };
    let can_move = share > T::ZERO;
    result.leverage = if can_move { T::ONE / share } else { T::ZERO };
    result.compression = -height * result.leverage;
    result.point = place - look.center + axis * result.compression;
    let velocity = look.velocity + look.angular.cross(result.point);

    let speed = -velocity.dot(ground.up) * result.leverage;
    let most = result.compression / ground.step;
    result.compression_rate = clamped(speed, [-most, most]);

    if is_wheel {
        // Along the axes of the strut, before the wheel is turned.
        let along = contact.strut_axes.transpose_mul(velocity);
        result.wheel_speed = along.x;
        let level = (along.x * along.x + along.y * along.y).sqrt();
        if is_castered && level > n(CASTER_SPEED) {
            result.steering = (-along.y).atan2(along.x.abs());
        }
    }
    // The rolling direction, and across it to the left, flat on the ground.
    let (sin, cos) = result.steering.sin_cos();
    let rolling = contact.strut_axes * Vec3::new(cos, -sin, T::ZERO);
    let across = direction(ground.up.cross(rolling));
    let along = across.cross(ground.up);
    let (forward, left) = (velocity.dot(along), velocity.dot(across));
    let level = (forward * forward + left * left).sqrt();
    let is_moving = level > n(STILL);
    let directions = if is_wheel {
        result.slip_angle = if is_moving { (-left).atan2(forward.abs()) } else { slip };
        [along, across]
    } else if is_moving {
        // Against the motion. The second direction is not needed then.
        [(along * forward + across * left) * (-T::ONE / level), Vec3::ZERO]
    } else {
        [along, across]
    };
    for (friction, (direction, force)) in
        result.friction.iter_mut().zip(directions.into_iter().zip([rolling_force, side_force]))
    {
        friction.direction = direction;
        friction.force = force;
    }
    result
}

/// How hard the ground pushes, and how much friction that allows.
fn press<T: Real>(
    look: &Look<'_, T>,
    ground: &Ground<T>,
    contact: &Contact<T>,
    registers: &[T],
    result: &mut ContactResult<T>,
) {
    let stored = |number: usize| look.stored(contact.stored + number);
    let value = |register: Register| registers[register.index()];
    let force = contact.strut_force.map_or_else(
        || {
            let speed = result.compression_rate;
            let Damping { coefficient, is_square } =
                if speed < T::ZERO { contact.rebound } else { contact.damping };
            let speed = if is_square { speed * speed.abs() } else { speed };
            contact.stiffness * result.compression + coefficient * speed
        },
        value,
    );
    // The ground cannot pull.
    let force = if force > T::ZERO { force } else { T::ZERO };
    let normal = force * result.leverage;
    result.normal_force = normal;

    let [static_friction, dynamic, rolling] = [3, 4, 5].map(stored);
    let limits = match contact.kind {
        ContactKind::Wheel => {
            let brake = contact.brake.map_or(T::ZERO, value);
            result.side_friction = ground.static_factor
                * contact
                    .side_friction
                    .map_or_else(|| tyre(static_friction, result.slip_angle), value);
            let along = ground.rolling_factor * rolling
                + brake * ground.static_factor * (static_friction - rolling);
            [(along * normal).abs(), (result.side_friction * normal).abs()]
                .map(|most| [-most, most])
        }
        ContactKind::Point if result.friction[1].direction == Vec3::ZERO => {
            // It slides, and friction only acts against the motion.
            [[T::ZERO, (ground.static_factor * dynamic * normal).abs()], [T::ZERO; 2]]
        }
        ContactKind::Point => {
            let most = (ground.static_factor * static_friction * normal).abs();
            [[-most, most]; 2]
        }
    };
    for (friction, limits) in result.friction.iter_mut().zip(limits) {
        friction.limits = limits;
        friction.force = clamped(friction.force, limits);
    }
}

/// How much of its load a tyre carries across its rolling direction at a slip angle.
///
/// E. Bakker, L. Nyborg and H. B. Pacejka, *Tyre Modelling for Use in Vehicle Dynamics
/// Studies*, SAE 870421, with the coefficients that JSBSim has for all tyres.
fn tyre<T: Real>(peak: T, slip: T) -> T {
    let n = T::from_f64;
    let atan = |value: T| value.atan2(T::ONE);
    let stiff = slip * n(0.06 * 180.0) / T::PI;
    peak * (n(2.8) * atan(stiff - n(1.03) * (stiff - atan(stiff)))).sin_cos().0
}

/// Adds the friction that keeps the points from moving, as far as they have a hold. `others`
/// is every other force on the body, in its axes and about its origin.
pub(super) fn hold<T: Real>(
    look: &Look<'_, T>,
    others: SpatialForce<T>,
    work: &mut AircraftWork<T>,
) {
    if !work.contacts.iter().any(|contact| contact.is_touching) {
        return;
    }
    let mass = &look.input.state.masses[look.aircraft.body];
    let axes = mass.attitude.to_matrix();
    let light = T::ONE / mass.mass;
    let easy = {
        let Vec3 { x, y, z } = mass.principal;
        let invert = |moment: T| if moment > T::ZERO { T::ONE / moment } else { T::ZERO };
        Vec3::new(invert(x), invert(y), invert(z))
    };
    let turn = |torque: Vec3<T>| axes * axes.transpose_mul(torque).component_mul(easy);

    // How fast the velocities in body axes must change until all points stand still, as far as
    // nothing does that yet. The friction that is found is taken into account at once.
    let fast = T::ONE / look.input.model.options().timestep;
    let (velocity, angular) = (look.velocity, look.angular);
    let torque = others.angular - look.center.cross(others.linear);
    let momentum = axes * axes.transpose_mul(angular).component_mul(mass.principal);
    let mut motion = SpatialMotion::new(
        turn(torque - angular.cross(momentum)) + angular * fast,
        others.linear * light + look.gravity() - angular.cross(velocity) + velocity * fast,
    );
    let mut most = T::ZERO;
    for contact in work.contacts.iter_mut().filter(|contact| contact.is_touching) {
        for friction in &mut contact.friction {
            let Friction { direction, limits, force, .. } = *friction;
            friction.torque = contact.point.cross(direction);
            friction.spin = turn(friction.torque);
            let yields = direction.dot(direction) * light + friction.torque.dot(friction.spin);
            friction.resistance = if yields > T::ZERO { T::ONE / yields } else { T::ZERO };
            most += limits[1];
            push(&mut motion, friction, force, light);
        }
    }
    // Rounding keeps the changes from getting much smaller.
    let enough = most * (T::from_f64(8.0) * T::EPSILON + T::from_f64(1e-10));
    for _ in 0..ROUNDS {
        let mut change = T::ZERO;
        for contact in work.contacts.iter_mut().filter(|contact| contact.is_touching) {
            for friction in &mut contact.friction {
                let moves =
                    friction.direction.dot(motion.linear) + friction.torque.dot(motion.angular);
                let before = friction.force;
                friction.force = clamped(before - moves * friction.resistance, friction.limits);
                let more = friction.force - before;
                push(&mut motion, friction, more, light);
                change += more.abs();
            }
        }
        if change <= enough {
            break;
        }
    }
    for contact in work.contacts.iter().filter(|contact| contact.is_touching) {
        let [first, second] = contact.friction.map(|friction| friction.direction * friction.force);
        let point = look.center + contact.point;
        work.ground += SpatialForce::at_point(first + second, point);
    }
}

/// What this much more of a friction does to the motion.
fn push<T: Real>(motion: &mut SpatialMotion<T>, friction: &Friction<T>, force: T, light: T) {
    motion.linear += friction.direction * (force * light);
    motion.angular += friction.spin * force;
}

/// The vector with length one, or zero if it has no direction.
fn direction<T: Real>(vector: Vec3<T>) -> Vec3<T> {
    let length = vector.norm();
    if length > T::ZERO { vector * (T::ONE / length) } else { Vec3::ZERO }
}

fn clamped<T: Real>(value: T, [least, most]: [T; 2]) -> T {
    let value = value.select_less(least, least, value);
    value.select_less(most, value, most)
}

/// A result that only this part knows.
pub(super) fn result<T: Real>(look: &Look<'_, T>, _: Signal, work: &AircraftWork<T>) -> T {
    let mut contacts = look.aircraft.ground.contacts.iter().zip(&work.contacts);
    let is_wheel = |contact: &Contact<T>| contact.kind == ContactKind::Wheel;
    let is_on_wheels = contacts.any(|(contact, result)| is_wheel(contact) && result.is_touching);
    if is_on_wheels { T::ONE } else { T::ZERO }
}
