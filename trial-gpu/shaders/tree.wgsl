// A free body with a tree of others on hinges: a step as `rustaerial-dynamics` makes it, without
// contact, rotors and sensors.
//
// Bodies are numbered as in the engine but without the world, so body 0 is the free one and
// parents come before children. Everything about a hinge is in the place of the body that it
// moves. The kernel adds
//
//     fn for_all_outward_carry()       calls carry(b) for all bodies but 0, parents first
//     fn solve() -> Spatial           the accelerations: see tree_articulated.wgsl
//                                     and tree_composite.wgsl

struct Body {
    // The pose in the parent, before the hinge turns.
    attitude: vec4f,
    position: vec3f,
    parent: u32,
    // The unit motion of the hinge: its axis, and anchor x axis.
    axis: vec3f,
    // Whether there is a hinge (1), or the body is fixed to its parent (0).
    has_hinge: u32,
    slide: vec3f,
    // Which hinge it is, in the order of positions and velocities.
    hinge: u32,
    anchor: vec3f,
    // The angle at which the body is as described, and that at which the spring rests.
    reference: f32,
    rest: f32,
    stiffness: f32,
    damping: f32,
    // Inertia of the hinge itself, with that of implicit damping.
    armature: f32,
    // The nearest body on the way to body 0 that has a hinge, 0 if there is none.
    above: u32,
    spare_a: u32,
    spare_b: u32,
    spare_c: u32,
}

struct Actuator {
    // For a unit force: on the body, in its axes. Zero for one that acts on a hinge.
    torque: vec3f,
    body: u32,
    force: vec3f,
    // For a unit force: on the hinge of the body. Zero for one that acts on the body.
    gear: f32,
    // The limits of the control value and of the force.
    lower: f32,
    upper: f32,
    least: f32,
    most: f32,
    // Force per input, and the force without input: constant, per length, per velocity.
    gain: f32,
    bias: f32,
    by_length: f32,
    by_velocity: f32,
}

struct Model {
    gravity: vec3f,
    timestep: f32,
    bodies: array<Body, BODIES>,
    actuators: array<Actuator, max(ACTUATORS, 1u)>,
}

// A velocity or acceleration, or a torque and a force, about the origin of a body in its axes.
struct Spatial {
    angular: vec3f,
    linear: vec3f,
}

// What is kept for each body is packed: the arrays are too large for registers, and a step takes
// longer the more bytes they have. With whole matrices, 500 instead of 400 bytes for each body, it
// took about 1.7 times as long on an Apple M2. So an attitude is a quaternion, and a symmetric
// matrix six numbers.
struct Symmetric {
    diagonal: vec3f,
    // The elements yz, xz and xy.
    beside: vec3f,
}

// The inertia of a rigid body about its origin.
struct Rigid {
    // Mass times centre.
    moment: vec3f,
    mass: f32,
    rotational: Symmetric,
}

// A symmetric matrix from motion to force. `coupling` leads from linear velocity to torque, its
// transpose from angular velocity to force.
struct Inertia {
    angular: mat3x3f,
    coupling: mat3x3f,
    linear: mat3x3f,
}

// The mass of a body: its centre, and the inertia about the origin.
struct Mass {
    center: vec3f,
    mass: f32,
    rotational: Symmetric,
}

// A force of the user on a body, in world axes. It acts at the centre of mass.
struct Applied {
    force: vec3f,
    torque: vec3f,
}

// The state. That of the free body has linear velocities in world and angular in body axes.
var<private> position: vec3f;
var<private> attitude: vec4f;
var<private> linear: vec3f;
var<private> angular: vec3f;
var<private> angles: array<f32, BODIES>;
var<private> rates: array<f32, BODIES>;

// What stays the same during a dispatch.
var<private> masses: array<Mass, BODIES>;
var<private> applied: array<Applied, BODIES>;
var<private> joint_force: vec3f;
var<private> joint_torque: vec3f;
var<private> hinge_forces: array<f32, BODIES>;
var<private> inputs_of_actuators: array<f32, max(ACTUATORS, 1u)>;
var<private> is_command_finite: bool;

// What a step computes for each body. The pose in the parent, after the hinge:
var<private> turns: array<vec4f, BODIES>;
var<private> places: array<vec3f, BODIES>;
// From body to world axes, only for forces that are given in world axes.
var<private> to_world: array<vec4f, BODIES>;
var<private> velocities: array<Spatial, BODIES>;
// First the acceleration if no hinge accelerates, minus gravity. Then what the hinges add.
var<private> accelerations: array<Spatial, BODIES>;
// The force that is missing if no hinge accelerates.
var<private> forces: array<Spatial, BODIES>;
// The same for each hinge, and the inertia that is added to it alone.
var<private> efforts: array<f32, BODIES>;
var<private> added: array<f32, BODIES>;
// The acceleration of each hinge.
var<private> changes: array<f32, BODIES>;

fn plus(a: Spatial, b: Spatial) -> Spatial {
    return Spatial(a.angular + b.angular, a.linear + b.linear);
}

fn times(a: Spatial, b: f32) -> Spatial {
    return Spatial(a.angular * b, a.linear * b);
}

fn power(motion: Spatial, force: Spatial) -> f32 {
    return dot(motion.angular, force.angular) + dot(motion.linear, force.linear);
}

fn full(m: Symmetric) -> mat3x3f {
    let d = m.diagonal;
    let b = m.beside;
    return mat3x3f(d.x, b.z, b.y, b.z, d.y, b.x, b.y, b.x, d.z);
}

fn symmetric(m: mat3x3f) -> Symmetric {
    return Symmetric(vec3f(m[0].x, m[1].y, m[2].z), vec3f(m[1].z, m[0].z, m[0].y));
}

// The unit motion of the hinge of a body.
fn axis_of(b: u32) -> Spatial {
    return Spatial(model.bodies[b].axis, model.bodies[b].slide);
}

// A motion of the parent, seen by body `b`.
fn to_child(b: u32, motion: Spatial) -> Spatial {
    let turn = to_matrix(turns[b]);
    return Spatial(
        motion.angular * turn,
        (motion.linear + cross(motion.angular, places[b])) * turn,
    );
}

// A force on body `b`, as its parent feels it.
fn to_parent(b: u32, force: Spatial) -> Spatial {
    let turn = to_matrix(turns[b]);
    let push = turn * force.linear;
    return Spatial(turn * force.angular + cross(places[b], push), push);
}

fn rigid_force(inertia: Rigid, motion: Spatial) -> Spatial {
    return Spatial(
        full(inertia.rotational) * motion.angular + cross(inertia.moment, motion.linear),
        motion.linear * inertia.mass - cross(inertia.moment, motion.angular),
    );
}

// Sine and cosine. WGSL allows its own an error of 2^-11, which would move the end of an arm of
// one metre by half a millimetre.
fn sine_and_cosine(angle: f32) -> vec2f {
    // Take away quarter turns. That pi/2 is rounded costs less than the rounding of `angle`.
    let quarters = round(angle * (2.0 / 3.141592653589793));
    let x = angle - quarters * (3.141592653589793 / 2.0);
    let s = x * x;
    // The series up to pi/4, where the next terms are below the rounding of 32 bit.
    let sine = x + x * s * (-1.0 / 6.0 + s * (1.0 / 120.0
        + s * (-1.0 / 5040.0 + s * (1.0 / 362880.0))));
    let cosine = 1.0 + s * (-0.5 + s * (1.0 / 24.0
        + s * (-1.0 / 720.0 + s * (1.0 / 40320.0 + s * (-1.0 / 3628800.0)))));
    switch i32(quarters) & 3 {
        case 0: { return vec2f(sine, cosine); }
        case 1: { return vec2f(cosine, -sine); }
        case 2: { return vec2f(-sine, -cosine); }
        default: { return vec2f(-cosine, sine); }
    }
}

fn state_at(region: u32, size: u32, element: u32, copy: u32) -> f32 {
    return state[place(region, size, element, copy)];
}

fn input_at(region: u32, size: u32, element: u32, copy: u32) -> f32 {
    return inputs[place(region, size, element, copy)];
}

fn state3(region: u32, size: u32, first: u32, copy: u32) -> vec3f {
    return vec3f(
        state_at(region, size, first, copy),
        state_at(region, size, first + 1u, copy),
        state_at(region, size, first + 2u, copy),
    );
}

fn input3(region: u32, size: u32, first: u32, copy: u32) -> vec3f {
    return vec3f(
        input_at(region, size, first, copy),
        input_at(region, size, first + 1u, copy),
        input_at(region, size, first + 2u, copy),
    );
}

fn load(copy: u32) {
    position = state3(POSITIONS, POSITIONS_SIZE, 0u, copy);
    let w = state_at(POSITIONS, POSITIONS_SIZE, 3u, copy);
    attitude = vec4f(state3(POSITIONS, POSITIONS_SIZE, 4u, copy), w);
    // Users may write any length. One that a step wrote stays as it is, so that the results do
    // not depend on how steps are shared among dispatches.
    if abs(dot(attitude, attitude) - 1.0) > 1e-6 {
        attitude = normalized(attitude);
    }
    linear = state3(VELOCITIES, VELOCITIES_SIZE, 0u, copy);
    angular = state3(VELOCITIES, VELOCITIES_SIZE, 3u, copy);
    joint_force = input3(JOINT_FORCES, JOINT_FORCES_SIZE, 0u, copy);
    joint_torque = input3(JOINT_FORCES, JOINT_FORCES_SIZE, 3u, copy);
    for (var b = 0u; b < BODIES; b++) {
        // The numbers of the world come first.
        let first = 11u * (b + 1u);
        let mass = input_at(MASSES, MASSES_SIZE, first, copy);
        let center = input3(MASSES, MASSES_SIZE, first + 1u, copy);
        let principal = input3(MASSES, MASSES_SIZE, first + 4u, copy);
        let axes_w = input_at(MASSES, MASSES_SIZE, first + 7u, copy);
        let axes = to_matrix(vec4f(input3(MASSES, MASSES_SIZE, first + 8u, copy), axes_w));
        masses[b] = Mass(
            center,
            mass,
            symmetric(axes * diagonal(principal) * transpose(axes)
                + (diagonal(vec3f(dot(center, center))) - outer(center, center)) * mass),
        );
        let push = 6u * (b + 1u);
        applied[b] = Applied(
            input3(BODY_FORCES, BODY_FORCES_SIZE, push + 3u, copy),
            input3(BODY_FORCES, BODY_FORCES_SIZE, push, copy),
        );
        if model.bodies[b].has_hinge == 1u {
            let hinge = model.bodies[b].hinge;
            angles[b] = state_at(POSITIONS, POSITIONS_SIZE, 7u + hinge, copy);
            rates[b] = state_at(VELOCITIES, VELOCITIES_SIZE, 6u + hinge, copy);
            hinge_forces[b] = input_at(JOINT_FORCES, JOINT_FORCES_SIZE, 6u + hinge, copy);
        }
    }
    is_command_finite = true;
    for (var i = 0u; i < ACTUATORS; i++) {
        let control = input_at(CONTROLS, CONTROLS_SIZE, i, copy);
        is_command_finite = is_command_finite && is_finite(control);
        inputs_of_actuators[i] = clamp(control, model.actuators[i].lower, model.actuators[i].upper);
    }
}

fn store3(region: u32, size: u32, first: u32, copy: u32, value: vec3f) {
    state[place(region, size, first, copy)] = value.x;
    state[place(region, size, first + 1u, copy)] = value.y;
    state[place(region, size, first + 2u, copy)] = value.z;
}

fn store(copy: u32) {
    store3(POSITIONS, POSITIONS_SIZE, 0u, copy, position);
    state[place(POSITIONS, POSITIONS_SIZE, 3u, copy)] = attitude.w;
    store3(POSITIONS, POSITIONS_SIZE, 4u, copy, attitude.xyz);
    store3(VELOCITIES, VELOCITIES_SIZE, 0u, copy, linear);
    store3(VELOCITIES, VELOCITIES_SIZE, 3u, copy, angular);
    for (var b = 1u; b < BODIES; b++) {
        if model.bodies[b].has_hinge == 1u {
            let hinge = model.bodies[b].hinge;
            state[place(POSITIONS, POSITIONS_SIZE, 7u + hinge, copy)] = angles[b];
            state[place(VELOCITIES, VELOCITIES_SIZE, 6u + hinge, copy)] = rates[b];
        }
    }
}

fn rigid(b: u32) -> Rigid {
    return Rigid(masses[b].center * masses[b].mass, masses[b].mass, masses[b].rotational);
}

// The force that is missing if no hinge accelerates: what gravity and the velocities need, minus
// what the user applies.
fn begin_force(b: u32) {
    let velocity = velocities[b];
    let needed = rigid_force(rigid(b), accelerations[b]);
    let momentum = rigid_force(rigid(b), velocity);
    let from_world = to_matrix(to_world[b]);
    let push = applied[b].force * from_world;
    let torque = applied[b].torque * from_world + cross(masses[b].center, push);
    forces[b] = Spatial(
        needed.angular + cross(velocity.angular, momentum.angular)
            + cross(velocity.linear, momentum.linear) - torque,
        needed.linear + cross(velocity.angular, momentum.linear) - push,
    );
}

// Where body `b` is and how it moves, when that of its parent is known.
fn carry(b: u32) {
    let body = model.bodies[b];
    var turn = body.attitude;
    var at = body.position;
    if body.has_hinge == 1u {
        let half = sine_and_cosine((angles[b] - body.reference) * 0.5);
        let turning = vec4f(body.axis * half.x, half.y);
        // The anchor stays where it is. The name for it is needed: without, naga 31.0.1 writes a
        // line that the compiler of Metal refuses.
        let anchor = body.anchor;
        at += to_matrix(turn) * (anchor - to_matrix(turning) * anchor);
        turn = product(turn, turning);
    }
    turns[b] = turn;
    places[b] = at;
    to_world[b] = product(to_world[body.parent], turn);
    var velocity = to_child(b, velocities[body.parent]);
    var rest = to_child(b, accelerations[body.parent]);
    if body.has_hinge == 1u {
        let motion = times(axis_of(b), rates[b]);
        velocity = plus(velocity, motion);
        rest.angular += cross(velocity.angular, motion.angular);
        rest.linear += cross(velocity.angular, motion.linear)
            + cross(velocity.linear, motion.angular);
        efforts[b] = hinge_forces[b] - body.damping * rates[b]
            - body.stiffness * (angles[b] - body.rest);
        added[b] = body.armature;
    }
    velocities[b] = velocity;
    accelerations[b] = rest;
    begin_force(b);
}

fn actuate(i: u32) {
    let actuator = model.actuators[i];
    let b = actuator.body;
    if actuator.gear == 0.0 {
        let force = clamp(actuator.gain * inputs_of_actuators[i] + actuator.bias,
            actuator.least, actuator.most);
        forces[b] = plus(forces[b], times(Spatial(actuator.torque, actuator.force), -force));
        return;
    }
    let wanted = actuator.gain * inputs_of_actuators[i] + (actuator.bias
        + actuator.by_length * (actuator.gear * angles[b])
        + actuator.by_velocity * (actuator.gear * rates[b]));
    let force = clamp(wanted, actuator.least, actuator.most);
    efforts[b] += actuator.gear * force;
    // A force at its limit does not change with the velocity.
    if IMPLICIT && actuator.least < force && force < actuator.most {
        added[b] -= model.timestep * actuator.gear * actuator.gear * actuator.by_velocity;
    }
}

// The acceleration of the free body under a force, with the inertia of all that hangs on it.
fn solve_base(inertia: Inertia, force: Spatial) -> Spatial {
    // Eliminate the linear part, which leaves three equations.
    let inverted = inverse(inertia.linear);
    let share = inertia.coupling * inverted;
    let result = inverse(inertia.angular - share * transpose(inertia.coupling))
        * (force.angular - share * force.linear);
    return Spatial(result, inverted * (force.linear - result * inertia.coupling));
}

fn step() -> u32 {
    if !is_command_finite {
        return FAILED_VELOCITIES;
    }
    let h = model.timestep;
    let rotation = to_matrix(attitude);
    to_world[0] = attitude;
    velocities[0] = Spatial(angular, linear * rotation);
    // Gravity is the same as a world that accelerates the other way. Of the velocity only the
    // angular part is along axes that turn.
    accelerations[0] = Spatial(
        vec3f(),
        cross(velocities[0].linear, angular) - model.gravity * rotation,
    );
    begin_force(0u);
    // As if the free joint pushed the body.
    forces[0].angular -= joint_torque;
    forces[0].linear -= joint_force * rotation;
    for_all_outward_carry();
    for (var i = 0u; i < ACTUATORS; i++) {
        actuate(i);
    }
    let base = solve();

    let next_linear = linear + rotation * base.linear * h;
    let next_angular = angular + base.angular * h;
    let next_position = position + next_linear * h;
    let next_attitude = turned(attitude, next_angular, h);
    // Nothing is written before it is known that all of it is finite.
    var are_rates_finite = are_finite(next_linear) && are_finite(next_angular);
    var are_angles_finite = are_finite(next_position) && are_finite(next_attitude.xyz)
        && is_finite(next_attitude.w);
    var next_rates: array<f32, BODIES>;
    var next_angles: array<f32, BODIES>;
    for (var b = 1u; b < BODIES; b++) {
        // Those of bodies without a hinge stay zero.
        next_rates[b] = rates[b] + changes[b] * h;
        next_angles[b] = angles[b] + next_rates[b] * h;
        are_rates_finite = are_rates_finite && is_finite(next_rates[b]);
        are_angles_finite = are_angles_finite && is_finite(next_angles[b]);
    }
    if !are_rates_finite {
        return FAILED_VELOCITIES;
    }
    if !are_angles_finite {
        return FAILED_POSITIONS;
    }
    position = next_position;
    attitude = next_attitude;
    linear = next_linear;
    angular = next_angular;
    rates = next_rates;
    angles = next_angles;
    return 0u;
}
