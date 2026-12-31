// One free body with rotors, a battery and drag areas: a step as `rustaerial-dynamics` makes it,
// without contact and sensors. IMPLICIT chooses between the integrators Euler and ImplicitFast.

struct Model {
    gravity: vec3f,
    timestep: f32,
    wind: vec3f,
    air_density: f32,
    // Full and empty voltage, capacity, resistance.
    battery: vec4f,
    // The smallest charge that is added, see `step`.
    charge_unit: f32,
    // For each drag area of the body, the area times the coefficient.
    drags: array<vec4f, max(DRAGS, 1u)>,
    rotors: array<Rotor, max(ROTORS, 1u)>,
    // Ratio, coefficient, and the line of the piece before the point: value at zero and slope.
    points: array<vec4f, max(POINTS, 1u)>,
}

// What changes from step to step.
struct Motion {
    position: vec3f,
    attitude: vec4f,
    // Linear in world axes, angular in body axes.
    linear: vec3f,
    angular: vec3f,
}

// What stays the same during a dispatch.
struct Craft {
    mass: f32,
    center: vec3f,
    principal: vec3f,
    // From principal to body axes.
    axes: mat3x3f,
    // About the origin; only for the implicit integrator.
    inertia: mat3x3f,
    // Forces by the user, in world axes: along the velocities of the joint, and on the body.
    joint_force: vec3f,
    joint_torque: vec3f,
    body_force: vec3f,
    body_torque: vec3f,
    wind: vec3f,
    density: f32,
    battery: vec4f,
    is_command_finite: bool,
}

struct Battery {
    used: f32,
    carry: f32,
    voltage: f32,
    current: f32,
}

var<private> motion: Motion;
var<private> craft: Craft;
var<private> battery: Battery;
var<private> speeds: array<f32, max(ROTORS, 1u)>;
var<private> shares: array<f32, max(ROTORS, 1u)>;
var<private> steps_outside: array<f32, max(ROTORS, 1u)>;
// The speed or share of the voltage that each rotor should have.
var<private> demands: array<f32, max(ROTORS, 1u)>;
// Thrust, torque, speed constant, resistance: the factors of each rotor.
var<private> factors: array<vec4f, max(ROTORS, 1u)>;
var<private> drag_factors: array<f32, max(DRAGS, 1u)>;

fn share_of(rotor: u32) -> f32 {
    return shares[rotor];
}

fn state3(region: u32, size: u32, first: u32, copy: u32) -> vec3f {
    return vec3f(
        state[place(region, size, first, copy)],
        state[place(region, size, first + 1u, copy)],
        state[place(region, size, first + 2u, copy)],
    );
}

fn input3(region: u32, size: u32, first: u32, copy: u32) -> vec3f {
    return vec3f(
        inputs[place(region, size, first, copy)],
        inputs[place(region, size, first + 1u, copy)],
        inputs[place(region, size, first + 2u, copy)],
    );
}

fn load(copy: u32) {
    motion.position = state3(POSITIONS, POSITIONS_SIZE, 0u, copy);
    let w = state[place(POSITIONS, POSITIONS_SIZE, 3u, copy)];
    motion.attitude = vec4f(state3(POSITIONS, POSITIONS_SIZE, 4u, copy), w);
    // Users may write any length. One that a step wrote stays as it is, so that the results do
    // not depend on how steps are shared among dispatches.
    if abs(dot(motion.attitude, motion.attitude) - 1.0) > 1e-6 {
        motion.attitude = normalized(motion.attitude);
    }
    motion.linear = state3(VELOCITIES, VELOCITIES_SIZE, 0u, copy);
    motion.angular = state3(VELOCITIES, VELOCITIES_SIZE, 3u, copy);

    // Numbers of the world come first, so those of the body begin after 11 and 6.
    craft.mass = inputs[place(MASSES, MASSES_SIZE, 11u, copy)];
    craft.center = input3(MASSES, MASSES_SIZE, 12u, copy);
    craft.principal = input3(MASSES, MASSES_SIZE, 15u, copy);
    let axes_w = inputs[place(MASSES, MASSES_SIZE, 18u, copy)];
    craft.axes = to_matrix(vec4f(input3(MASSES, MASSES_SIZE, 19u, copy), axes_w));
    if IMPLICIT {
        let c = craft.center;
        craft.inertia = craft.axes * diagonal(craft.principal) * transpose(craft.axes)
            + (diagonal(vec3f(dot(c, c))) - outer(c, c)) * craft.mass;
    }
    craft.joint_force = input3(JOINT_FORCES, JOINT_FORCES_SIZE, 0u, copy);
    craft.joint_torque = input3(JOINT_FORCES, JOINT_FORCES_SIZE, 3u, copy);
    craft.body_torque = input3(BODY_FORCES, BODY_FORCES_SIZE, 6u, copy);
    craft.body_force = input3(BODY_FORCES, BODY_FORCES_SIZE, 9u, copy);
    craft.wind = model.wind + input3(VARIATION, VARIATION_SIZE, 0u, copy);
    craft.density = inputs[place(VARIATION, VARIATION_SIZE, 3u, copy)];
    craft.is_command_finite = true;

    for (var i = 0u; i < ROTORS; i++) {
        speeds[i] = state[place(ROTOR_STATES, ROTOR_STATES_SIZE, 3u * i, copy)];
        shares[i] = clamp(state[place(ROTOR_STATES, ROTOR_STATES_SIZE, 3u * i + 1u, copy)], 0.0, 1.0);
        steps_outside[i] = state[place(ROTOR_STATES, ROTOR_STATES_SIZE, 3u * i + 2u, copy)];
        let first = 4u + 4u * i;
        factors[i] = vec4f(
            input3(VARIATION, VARIATION_SIZE, first, copy),
            inputs[place(VARIATION, VARIATION_SIZE, first + 3u, copy)],
        );
        let rotor = model.rotors[i];
        let control = inputs[place(CONTROLS, CONTROLS_SIZE, i, copy)];
        craft.is_command_finite = craft.is_command_finite && is_finite(control);
        // Controls stay the same during a dispatch, and so does what they ask for.
        let command = max(clamp(control, rotor.lower, rotor.upper) * rotor.gear, 0.0);
        if rotor.command == 0u {
            let square = rotor.diameter * rotor.diameter;
            let per_square = model.air_density * square * square * rotor.still_thrust;
            demands[i] = 0.0;
            if command > 0.0 && per_square > 0.0 {
                demands[i] = TAU * sqrt(command / per_square);
            }
        } else if rotor.command == 1u {
            demands[i] = command;
        } else {
            demands[i] = min(command, 1.0);
        }
    }
    if BATTERIES > 0u {
        battery.used = state[place(BATTERY_STATES, BATTERY_STATES_SIZE, 0u, copy)];
        battery.carry = state[place(BATTERY_STATES, BATTERY_STATES_SIZE, 1u, copy)];
        battery.voltage = state[place(BATTERY_STATES, BATTERY_STATES_SIZE, 2u, copy)];
        battery.current = state[place(BATTERY_STATES, BATTERY_STATES_SIZE, 3u, copy)];
        // The factors of voltage, capacity and resistance.
        let factor = input3(VARIATION, VARIATION_SIZE, 4u + 4u * ROTORS, copy);
        craft.battery = model.battery * factor.xxyz;
    }
    for (var i = 0u; i < DRAGS; i++) {
        let element = 4u + 4u * ROTORS + 3u * BATTERIES + i;
        drag_factors[i] = inputs[place(VARIATION, VARIATION_SIZE, element, copy)];
    }
}

fn store3(region: u32, size: u32, first: u32, copy: u32, value: vec3f) {
    state[place(region, size, first, copy)] = value.x;
    state[place(region, size, first + 1u, copy)] = value.y;
    state[place(region, size, first + 2u, copy)] = value.z;
}

fn store(copy: u32) {
    store3(POSITIONS, POSITIONS_SIZE, 0u, copy, motion.position);
    state[place(POSITIONS, POSITIONS_SIZE, 3u, copy)] = motion.attitude.w;
    store3(POSITIONS, POSITIONS_SIZE, 4u, copy, motion.attitude.xyz);
    store3(VELOCITIES, VELOCITIES_SIZE, 0u, copy, motion.linear);
    store3(VELOCITIES, VELOCITIES_SIZE, 3u, copy, motion.angular);
    for (var i = 0u; i < ROTORS; i++) {
        state[place(ROTOR_STATES, ROTOR_STATES_SIZE, 3u * i, copy)] = speeds[i];
        if HAS_TABLES {
            state[place(ROTOR_STATES, ROTOR_STATES_SIZE, 3u * i + 2u, copy)] = steps_outside[i];
        }
    }
    if BATTERIES > 0u {
        state[place(BATTERY_STATES, BATTERY_STATES_SIZE, 0u, copy)] = battery.used;
        state[place(BATTERY_STATES, BATTERY_STATES_SIZE, 1u, copy)] = battery.carry;
        state[place(BATTERY_STATES, BATTERY_STATES_SIZE, 2u, copy)] = battery.voltage;
        state[place(BATTERY_STATES, BATTERY_STATES_SIZE, 3u, copy)] = battery.current;
    }
}

// Speeds, voltage and current at the end of the step.
fn advance_rotors(airs: array<Air, max(ROTORS, 1u)>) -> Supply {
    for (var i = 0u; i < ROTORS; i++) {
        let rotor = model.rotors[i];
        if rotor.lag != 0.0 {
            let time = max(rotor.lag * factors[i].w, 1e-15);
            next_speeds[i] = demands[i] + (speeds[i] - demands[i]) * exp(-model.timestep / time);
            continue;
        }
        electrics[i] = Electric(
            airs[i],
            rotor.resistance * factors[i].w,
            rotor.no_load_current,
            rotor.current_limit,
            1.0 / (rotor.speed_constant * factors[i].z),
            demands[i],
            rotor.command == 2u,
            max(speeds[i], 0.0),
            rotor.inertia / model.timestep,
        );
    }
    if BATTERIES == 0u {
        return Supply(0.0, 0.0);
    }
    let left = clamp(1.0 - battery.used / craft.battery.z, 0.0, 1.0);
    var open = 0.0;
    if left > 0.0 {
        open = craft.battery.y + (craft.battery.x - craft.battery.y) * left;
    }
    return share_voltage(open, craft.battery.w, battery.voltage);
}

// The acceleration of the origin in body axes, without gravity, and that of the rotation.
struct Acceleration {
    linear: vec3f,
    angular: vec3f,
}

// Newton's law at the centre of mass, Euler's equations about the principal axes.
fn explicit_acceleration(force: vec3f, torque: vec3f) -> Acceleration {
    let rate = motion.angular;
    let turning = rate * craft.axes;
    let left = (torque - cross(craft.center, force)) * craft.axes
        - cross(turning, craft.principal * turning);
    let angular = craft.axes * (left / craft.principal);
    let center = cross(angular, craft.center) + cross(rate, cross(rate, craft.center));
    return Acceleration(force * (1.0 / craft.mass) - center, angular);
}

// Minus the derivative of the forces by the velocities.
struct Damping {
    angular_to_torque: mat3x3f,
    linear_to_torque: mat3x3f,
    angular_to_force: mat3x3f,
    linear_to_force: mat3x3f,
}

// With damping and gyroscopic forces at the end of the step. `free::implicit_motion` of the
// engine explains the equations. Gravity is among the forces here.
fn implicit_acceleration(force: vec3f, torque: vec3f, gravity: vec3f, d: Damping) -> Acceleration {
    let h = model.timestep;
    let rate = motion.angular;
    let moment = craft.center * craft.mass;
    let momentum = craft.inertia * rate;
    let full_torque = torque + cross(moment, gravity) - cross(rate, momentum);
    let full_force = force + gravity * craft.mass + cross(rate, cross(moment, rate));
    let turn = rate * h;
    let turning = skew(turn);
    let coupling = skew(moment);
    let angular = craft.inertia + d.angular_to_torque * h + turning * craft.inertia
        - skew(craft.inertia * turn);
    let to_torque = coupling + d.linear_to_torque * h;
    let to_force = d.angular_to_force * h - coupling - turning * coupling
        - skew(cross(turn, moment));
    // Eliminate the linear part, which leaves three equations.
    let inverted = inverse(diagonal(vec3f(craft.mass)) + d.linear_to_force * h);
    let share = to_torque * inverted;
    let result = inverse(angular - share * to_force) * (full_torque - share * full_force);
    return Acceleration(inverted * (full_force - to_force * result), result);
}

fn step() -> u32 {
    if ROTORS > 0u && !craft.is_command_finite {
        return FAILED_ROTORS;
    }
    let h = model.timestep;
    let to_world = to_matrix(motion.attitude);
    let rate = motion.angular;
    // The velocity of the origin through the air, in body axes.
    let through_air = (motion.linear - craft.wind) * to_world;

    var airs: array<Air, max(ROTORS, 1u)>;
    for (var i = 0u; i < ROTORS; i++) {
        let rotor = model.rotors[i];
        let square = rotor.diameter * rotor.diameter;
        let scale = model.air_density * square * square * craft.density;
        airs[i] = Air(
            rotor.thrust,
            rotor.power,
            scale * factors[i].x,
            scale * factors[i].y * rotor.diameter * (1.0 / TAU),
            dot(through_air + cross(rate, rotor.position), rotor.axis) / rotor.diameter,
        );
    }
    var supply = Supply(0.0, 0.0);
    if ROTORS > 0u {
        supply = advance_rotors(airs);
    }

    var force = (craft.joint_force + craft.body_force) * to_world;
    var torque = craft.joint_torque + craft.body_torque * to_world
        + cross(craft.center, craft.body_force * to_world);
    var damping: Damping;

    for (var i = 0u; i < DRAGS; i++) {
        let velocity = through_air + cross(rate, craft.center);
        let speed = length(velocity);
        let scale = model.drags[i].xyz * (model.air_density * craft.density * 0.5 * drag_factors[i]);
        let push = -scale * velocity * speed;
        force += push;
        torque += cross(craft.center, push);
        if IMPLICIT && speed > 0.0 {
            let slope = diagonal(scale * speed) + outer(scale * velocity, velocity) * (1.0 / speed);
            let arm = skew(craft.center);
            damping.angular_to_torque -= arm * slope * arm;
            damping.linear_to_torque += arm * slope;
            damping.angular_to_force -= slope * arm;
            damping.linear_to_force += slope;
        }
    }

    for (var i = 0u; i < ROTORS; i++) {
        let rotor = model.rotors[i];
        let speed = speeds[i];
        let share = shares[i];
        let change = next_speeds[i] - speed;
        let along = rotor.axis * (rotor.spin * share);
        let momentum = along * (rotor.inertia * speed);
        let push = rotor.axis * (thrust_of(airs[i], speed) * share);
        force += push;
        torque += cross(rotor.position, push)
            - along * (torque_of(airs[i], speed) + rotor.inertia * change / h)
            + cross(momentum, rate);
        if IMPLICIT {
            torque += cross(along * (rotor.inertia * change), rate);
            damping.angular_to_torque -= skew(momentum);
            if HAS_TABLES {
                let fall = thrust_damping(airs[i], speed, rotor.diameter) * share;
                let lever = cross(rotor.position, rotor.axis);
                damping.angular_to_torque += outer(lever, lever) * fall;
                damping.linear_to_torque += outer(lever, rotor.axis) * fall;
                damping.angular_to_force += outer(rotor.axis, lever) * fall;
                damping.linear_to_force += outer(rotor.axis, rotor.axis) * fall;
            }
        }
    }

    var linear: vec3f;
    var angular: vec3f;
    if IMPLICIT {
        let a = implicit_acceleration(force, torque, model.gravity * to_world, damping);
        linear = motion.linear + to_world * a.linear * h;
        angular = rate + a.angular * h;
    } else {
        let a = explicit_acceleration(force, torque);
        linear = motion.linear + (to_world * a.linear + model.gravity) * h;
        angular = rate + a.angular * h;
    }
    let position = motion.position + linear * h;
    let attitude = turned(motion.attitude, angular, h);

    // Nothing is written before it is known that all of it is finite.
    for (var i = 0u; i < ROTORS; i++) {
        if !is_finite(next_speeds[i]) {
            return FAILED_ROTORS;
        }
    }
    if !(are_finite(linear) && are_finite(angular)) {
        return FAILED_VELOCITIES;
    }
    if !(are_finite(position) && are_finite(attitude.xyz) && is_finite(attitude.w)) {
        return FAILED_POSITIONS;
    }
    if BATTERIES > 0u {
        // The CPU uses the summation of Kahan. Compilers for GPUs may reorder sums, and that of
        // Metal does: the carry is always zero then. So only whole multiples of a unit are
        // added, which is exact, and the rest waits in the carry.
        let part = supply.current * h - battery.carry;
        let whole = floor(part / model.charge_unit) * model.charge_unit;
        let sum = battery.used + whole;
        if !(is_finite(sum) && is_finite(supply.voltage)) {
            return FAILED_BATTERIES;
        }
        battery = Battery(sum, whole - part, supply.voltage, supply.current);
    }
    motion = Motion(position, attitude, linear, angular);
    for (var i = 0u; i < ROTORS; i++) {
        if HAS_TABLES && is_outside(airs[i], next_speeds[i]) {
            steps_outside[i] += 1.0;
        }
        speeds[i] = next_speeds[i];
    }
    return 0u;
}
