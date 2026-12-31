// Thrust and torque of a propeller, and the speed at which torques balance. The same method as
// `rustaerial-flight/src/propeller.rs`, which explains it.

struct Rotor {
    position: vec3f,
    spin: f32,
    axis: vec3f,
    gear: f32,
    diameter: f32,
    inertia: f32,
    still_thrust: f32,
    // 0 thrust, 1 speed, 2 throttle.
    command: u32,
    speed_constant: f32,
    resistance: f32,
    no_load_current: f32,
    // HUGE for none.
    current_limit: f32,
    // The range of the control value.
    lower: f32,
    upper: f32,
    // 0 for a motor. Otherwise the speed follows with this time constant.
    lag: f32,
    spare: f32,
    // First and number of points of both coefficients.
    thrust: vec2u,
    power: vec2u,
}

// A propeller of a copy in air of a certain speed.
struct Air {
    thrust: vec2u,
    power: vec2u,
    thrust_scale: f32,
    torque_scale: f32,
    // The airspeed in diameters per second.
    flow: f32,
}

// Which piece of a table a ratio is on: 0 before the first point, and so on.
fn piece_at(points: vec2u, ratio: f32) -> u32 {
    var low = 0u;
    var high = points.y;
    while low < high {
        let middle = (low + high) / 2u;
        if model.points[points.x + middle].x < ratio {
            low = middle + 1u;
        } else {
            high = middle;
        }
    }
    return low;
}

// Value for a ratio of zero and slope of a piece. A point has those of the piece before it.
fn piece(points: vec2u, index: u32) -> vec2f {
    if index == 0u {
        return vec2f(model.points[points.x].y, 0.0);
    }
    if index >= points.y {
        return vec2f(model.points[points.x + points.y - 1u].y, 0.0);
    }
    return model.points[points.x + index].zw;
}

// The coefficient times the square of the turns per second.
fn squared(points: vec2u, flow: f32, turns: f32) -> f32 {
    if turns <= 0.0 {
        return 0.0;
    }
    var line = vec2f(model.points[points.x].y, 0.0);
    if HAS_TABLES && points.y > 1u {
        line = piece(points, piece_at(points, flow / turns));
    }
    return (line.x * turns + line.y * flow) * turns;
}

fn turns_of(speed: f32) -> f32 {
    return max(speed, 0.0) * (1.0 / TAU);
}

fn thrust_of(air: Air, speed: f32) -> f32 {
    return air.thrust_scale * squared(air.thrust, air.flow, turns_of(speed));
}

fn torque_of(air: Air, speed: f32) -> f32 {
    return air.torque_scale * squared(air.power, air.flow, turns_of(speed));
}

// How much the thrust falls for each m/s of airspeed.
fn thrust_damping(air: Air, speed: f32, diameter: f32) -> f32 {
    let turns = turns_of(speed);
    if !HAS_TABLES || turns <= 0.0 {
        return 0.0;
    }
    let slope = piece(air.thrust, piece_at(air.thrust, air.flow / turns)).y;
    return -air.thrust_scale * slope * turns / diameter;
}

fn is_beyond(points: vec2u, ratio: f32) -> bool {
    return points.y > 1u && (ratio < model.points[points.x].x
        || model.points[points.x + points.y - 1u].x < ratio);
}

fn is_outside(air: Air, speed: f32) -> bool {
    if !HAS_TABLES {
        return false;
    }
    let turns = turns_of(speed);
    var ratio = 0.0;
    if turns > 0.0 {
        ratio = air.flow / turns;
    }
    return is_beyond(air.thrust, ratio) || is_beyond(air.power, ratio);
}

// The equation `square x^2 + linear x = value`.
struct Quadratic {
    square: f32,
    linear: f32,
    value: f32,
}

fn excess(e: Quadratic, x: f32) -> f32 {
    return (e.square * x + e.linear) * x - e.value;
}

struct Root {
    x: f32,
    basin: f32,
    is_real: bool,
}

// The solution where the left side grows. The CPU gets NaN if there is none; here a flag says so.
fn root_of(e: Quadratic) -> Root {
    let inside = e.linear * e.linear + 4.0 * e.square * e.value;
    let root = sqrt(max(inside, 0.0));
    var x: f32;
    // The usual form loses digits if both have the same sign.
    if e.linear < 0.0 {
        x = (root - e.linear) / (2.0 * e.square);
    } else {
        x = 2.0 * e.value / (e.linear + root);
    }
    return Root(x, e.linear + root, inside >= 0.0);
}

// The speed in rad/s, and how fast the left side grows with it.
fn speed_and_growth(e: Quadratic, turns: f32) -> vec2f {
    return vec2f(turns * TAU, (2.0 * e.square * turns + e.linear) * (1.0 / TAU));
}

fn equation(air: Air, line: vec2f, per_speed: f32, torque: f32) -> Quadratic {
    let linear = per_speed * TAU + air.torque_scale * line.y * air.flow;
    return Quadratic(air.torque_scale * line.x, linear, torque);
}

// The speed at which `per_speed * speed` and the torque of the air add up to `torque`, and how
// fast the sum grows there.
fn balance(air: Air, per_speed: f32, torque: f32, start: f32) -> vec2f {
    if HAS_TABLES && air.power.y > 1u && air.flow != 0.0 {
        return balance_on_table(air, per_speed, torque, start);
    }
    let e = equation(air, vec2f(model.points[air.power.x].y, 0.0), per_speed, torque);
    var turns = 0.0;
    if torque > 0.0 {
        turns = root_of(e).x;
    }
    return speed_and_growth(e, turns);
}

// The turns per second at which the advance ratio is at a point of the power table, or `none`.
fn turns_at(air: Air, index: i32, none: f32) -> f32 {
    if index < 0 || index >= i32(air.power.y) {
        return none;
    }
    let ratio = model.points[air.power.x + u32(index)].x;
    if ratio * air.flow <= 0.0 {
        return none;
    }
    return air.flow / ratio;
}

fn balance_on_table(air: Air, per_speed: f32, torque: f32, start: f32) -> vec2f {
    var turns = turns_of(start);
    // At rest the ratio is infinite.
    var index = select(0u, air.power.y, air.flow > 0.0);
    if turns > 0.0 {
        index = piece_at(air.power, air.flow / turns);
    }
    let is_rising = excess(equation(air, piece(air.power, index), per_speed, torque), turns) < 0.0;
    // Each round goes to the next piece, so there are no more rounds than pieces.
    for (var round = 0u; round <= air.power.y; round++) {
        let e = equation(air, piece(air.power, index), per_speed, torque);
        let after = i32(index);
        var least: f32;
        var most: f32;
        if air.flow > 0.0 {
            least = turns_at(air, after, 0.0);
            most = turns_at(air, after - 1, HUGE);
        } else {
            least = turns_at(air, after - 1, 0.0);
            most = turns_at(air, after, HUGE);
        }
        let end = select(least, most, is_rising);
        let is_last = select(least <= 0.0, most >= HUGE, is_rising);
        let root = root_of(e);
        // Without this, rounding could hide a root at the edge from both pieces.
        let slack = 1.0 + 100.0 * 1.1920929e-7;
        let is_here = root.is_real && root.x * slack >= least && root.x <= most * slack
            && 2.0 * e.square * turns + root.basin > 0.0;
        var is_passed: bool;
        if is_last {
            is_passed = !is_rising && torque > 0.0;
        } else {
            is_passed = (excess(e, end) < 0.0) != is_rising;
        }
        if is_passed || is_here {
            return speed_and_growth(e, min(max(root.x, least), most));
        }
        if is_last {
            return speed_and_growth(e, select(0.0, most, is_rising));
        }
        index = select(index + 1u, index - 1u, is_rising == (air.flow > 0.0));
        turns = end;
    }
    return vec2f(0.0, per_speed);
}
