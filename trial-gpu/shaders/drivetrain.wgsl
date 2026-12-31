// Motors and one battery: how fast each rotor turns at the end of a step, by backward Euler. The
// same method as `rustaerial-flight/src/drivetrain.rs`, which explains it.

// A rotor of a copy during one step.
struct Electric {
    air: Air,
    resistance: f32,
    no_load_current: f32,
    current_limit: f32,
    // Volts for each rad/s, which is also the torque for each ampere.
    emf: f32,
    // The speed that is asked for, or the share of the voltage.
    demand: f32,
    asks_share: bool,
    // The speed at the start.
    speed: f32,
    // The inertia divided by the step.
    inertia: f32,
}

// What a rotor does at a certain voltage of the battery.
struct Draw {
    speed: f32,
    current: f32,
    current_slope: f32,
}

fn draw_of_power(speed: f32, power: f32, voltage: f32) -> Draw {
    let current = power / voltage;
    return Draw(speed, current, -current / voltage);
}

fn coasting(e: Electric, start: f32) -> Draw {
    let torque = e.inertia * e.speed - e.no_load_current * e.emf;
    return Draw(balance(e.air, e.inertia, torque, start).x, 0.0, 0.0);
}

fn limited(e: Electric, voltage: f32, start: f32) -> Draw {
    let limit = e.current_limit;
    let torque = e.inertia * e.speed + e.emf * (limit - e.no_load_current);
    let speed = balance(e.air, e.inertia, torque, start).x;
    return draw_of_power(speed, limit * (e.resistance * limit + e.emf * speed), voltage);
}

fn driven(e: Electric, share: f32, voltage: f32, start: f32) -> Draw {
    let at_rest = share * voltage / e.resistance;
    let torque = e.inertia * e.speed + e.emf * (at_rest - e.no_load_current);
    let per_speed = e.inertia + e.emf * e.emf / e.resistance;
    let balanced = balance(e.air, per_speed, torque, start);
    let speed = balanced.x;
    let current = at_rest - e.emf * speed / e.resistance;
    if current <= 0.0 {
        return coasting(e, max(e.speed, share * voltage / e.emf));
    }
    if current > e.current_limit {
        let most = (at_rest - e.current_limit) * e.resistance / e.emf;
        return limited(e, voltage, min(start, most));
    }
    // A rotor that friction holds does not follow the voltage.
    var speed_slope = 0.0;
    if speed > 0.0 {
        speed_slope = e.emf * share / e.resistance / balanced.y;
    }
    return Draw(speed, share * current, share * (share - e.emf * speed_slope) / e.resistance);
}

fn draw(e: Electric, voltage: f32) -> Draw {
    var idle = e.demand;
    if e.asks_share {
        idle = e.demand * voltage / e.emf;
    }
    if idle <= 0.0 {
        return coasting(e, e.speed);
    }
    // Air from the front can keep a rotor above that speed.
    if HAS_TABLES && e.speed > idle && e.air.power.y > 1u {
        let free = coasting(e, e.speed);
        if free.speed >= idle {
            return free;
        }
    }
    let start = min(idle, e.speed);
    if e.asks_share {
        return driven(e, e.demand, voltage, start);
    }
    let demand = e.demand;
    let torque = e.inertia * (demand - e.speed) + torque_of(e.air, demand);
    let current = torque / e.emf + e.no_load_current;
    let needed = e.resistance * current + e.emf * demand;
    if current <= 0.0 {
        return coasting(e, demand);
    }
    if needed > voltage {
        return driven(e, 1.0, voltage, start);
    }
    if current > e.current_limit {
        return limited(e, voltage, start);
    }
    return draw_of_power(demand, current * needed, voltage);
}

struct Supply {
    voltage: f32,
    current: f32,
}

var<private> electrics: array<Electric, max(ROTORS, 1u)>;
var<private> next_speeds: array<f32, max(ROTORS, 1u)>;

// Current and its slope of all motors at this voltage. Writes the speeds that belong to it.
fn draw_all(voltage: f32) -> vec2f {
    var sum = vec2f(0.0);
    for (var i = 0u; i < ROTORS; i++) {
        if model.rotors[i].lag != 0.0 {
            continue;
        }
        let one = draw(electrics[i], voltage);
        next_speeds[i] = one.speed;
        sum += share_of(i) * vec2f(one.current, one.current_slope);
    }
    return sum;
}

// Newton's method, with bisection where that does not get closer.
fn search_voltage(open: f32, resistance: f32, start: f32) -> Supply {
    var lower = 0.0;
    var upper = open;
    var voltage = start;
    var current = 0.0;
    // As a share of the open voltage. The speeds are those of the last voltage that was tried,
    // so they can be off by what the last change of the voltage makes.
    let close = CLOSE_VOLTAGE * open;
    var most_change = open;
    for (var round = 0u; round < 80u; round++) {
        let sum = draw_all(voltage);
        current = sum.x;
        let excess = voltage + resistance * current - open;
        if excess > 0.0 {
            upper = voltage;
        } else {
            lower = voltage;
        }
        let slope = 1.0 + resistance * sum.y;
        var next = voltage - excess / slope;
        var change = abs(next - voltage);
        let is_useful = slope > 0.0
            && (change <= close || (lower < next && next < upper && change < most_change));
        if !is_useful {
            next = (lower + upper) * 0.5;
            change = abs(next - voltage);
        }
        voltage = next;
        if change <= close {
            break;
        }
        most_change = change * 0.75;
    }
    return Supply(voltage, current);
}

// Near the voltage of the last step first, else from the open one.
fn share_voltage(open: f32, resistance: f32, last: f32) -> Supply {
    let half = 0.5 * open;
    if last > half && last < open {
        let supply = search_voltage(open, resistance, last);
        if supply.voltage > half {
            return supply;
        }
    }
    return search_voltage(open, resistance, open);
}
