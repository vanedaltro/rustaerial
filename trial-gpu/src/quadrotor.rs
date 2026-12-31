//! Turns a compiled model of one free body with rotors into a kernel.

use std::fmt::Write;

use rustaerial::model::{Dynamics, Integrator, JointKind, Model, RotorCommand, RotorDrive};

use crate::batch::{Kernel, Tuning};

/// What the shader stands for "no limit".
const HUGE: f32 = 3e38;

/// The kernel for this model.
///
/// # Errors
///
/// Lists everything in the model that the kernel does not simulate, instead of leaving it out.
pub fn kernel(model: &Model<f32>, tuning: Tuning) -> Result<Kernel, String> {
    let problems = problems(model);
    if !problems.is_empty() {
        return Err(format!("the kernel cannot simulate: {}", problems.join(", ")));
    }
    let (rotors, batteries) = (model.rotors().len(), model.batteries().len());
    let (drags, points) = (model.drags().len(), model.curve_points().len());
    let has_tables = model.rotors().iter().any(|r| r.thrust.len() > 1 || r.power.len() > 1);
    let is_implicit = model.options().integrator == Integrator::ImplicitFast;
    let mut constants = String::new();
    for (name, value) in
        [("ROTORS", rotors), ("BATTERIES", batteries), ("DRAGS", drags), ("POINTS", points)]
    {
        // Writing to a String cannot fail.
        let _ = writeln!(constants, "const {name} = {value}u;");
    }
    let _ =
        writeln!(constants, "const HAS_TABLES = {has_tables};\nconst IMPLICIT = {is_implicit};");
    // That of the CPU is the root of the distance from 1 to the next number.
    let close = if tuning.close_voltage { 1e-6 } else { f32::EPSILON.sqrt() };
    let _ = writeln!(constants, "const CLOSE_VOLTAGE = {close:?};");
    let parts = [
        include_str!("../shaders/propeller.wgsl"),
        include_str!("../shaders/drivetrain.wgsl"),
        include_str!("../shaders/quadrotor.wgsl"),
    ];
    let uniform = uniform(model);
    let mut kernel = Kernel::new(model, tuning, &constants, &parts, uniform);
    if tuning.baked {
        let constant = baked(&kernel.model, rotors.max(1), drags.max(1));
        let bound = "@group(0) @binding(0) var<uniform> model: Model;";
        kernel.source = kernel.source.replacen(bound, &constant, 1);
    }
    Ok(kernel)
}

fn problems(model: &Model<f32>) -> Vec<&'static str> {
    let options = model.options();
    let one_free = model.bodies().len() == 2
        && matches!(model.joints(), [joint] if joint.kind == JointKind::Free
            && joint.damping == 0.0 && joint.stiffness == 0.0 && joint.armature == 0.0);
    let is_plain = |actuator: &rustaerial::model::Actuator<f32>| {
        actuator.commands_rotor
            && actuator.is_enabled
            && actuator.dynamics == Dynamics::None
            && actuator.gain == [1.0, 0.0, 0.0]
            && actuator.bias == [0.0; 3]
            && actuator.force_range.is_none()
    };
    let in_order = model.rotors().iter().enumerate().all(|(at, rotor)| rotor.actuator == at);
    let checks = [
        (!one_free, "anything but one free body without damping, spring and armature"),
        (options.integrator == Integrator::RungeKutta4, "Runge-Kutta 4"),
        (!model.sensors().is_empty(), "sensors"),
        (!model.shape_pairs().is_empty() || model.has_constraints(), "contact and constraints"),
        (options.density != 0.0 || options.viscosity != 0.0, "simple fluid forces"),
        (!options.actuation, "actuators that are switched off"),
        (!model.actuators().iter().all(is_plain), "actuators that are not plain motors of rotors"),
        (!in_order, "rotors in another order than their actuators"),
        (model.batteries().len() > 1, "several batteries"),
    ];
    checks.into_iter().filter(|(is_missing, _)| *is_missing).map(|(_, name)| name).collect()
}

/// The struct `Model` of `quadrotor.wgsl`, word by word.
fn uniform(model: &Model<f32>) -> Vec<u32> {
    let options = model.options();
    let mut words = Vec::new();
    let mut add = |values: &[f32]| words.extend(values.iter().map(|value| value.to_bits()));
    let (gravity, wind) = (options.gravity, options.wind);
    add(&[gravity.x, gravity.y, gravity.z, options.timestep]);
    add(&[wind.x, wind.y, wind.z, options.air_density]);
    let battery = model.batteries().first().map_or([0.0; 4], |battery| {
        [battery.full_voltage, battery.empty_voltage, battery.capacity, battery.resistance]
    });
    add(&battery);
    // A power of two, so that dividing by it is exact, and 2^22 of them are more than the
    // capacity, so that sums of whole ones are exact too. The rest of the row is not used.
    let unit = (battery[2].max(1.0).log2().ceil() - 22.0).exp2();
    add(&[unit, 0.0, 0.0, 0.0]);
    for drag in model.drags() {
        add(&[drag.area.x, drag.area.y, drag.area.z, 0.0]);
    }
    if model.drags().is_empty() {
        add(&[0.0; 4]);
    }
    for (rotor, actuator) in model.rotors().iter().zip(model.actuators()) {
        let (at, axis) = (rotor.position, rotor.axis);
        add(&[at.x, at.y, at.z, rotor.spin, axis.x, axis.y, axis.z, rotor.gear]);
        let command = match rotor.command {
            RotorCommand::Thrust => 0,
            RotorCommand::Speed => 1,
            RotorCommand::Throttle => 2,
        };
        add(&[rotor.diameter, rotor.inertia, rotor.still_thrust, f32::from_bits(command)]);
        let (motor, lag) = match rotor.drive {
            RotorDrive::Motor { motor: m, .. } => {
                let limit = m.current_limit.unwrap_or(HUGE);
                ([m.speed_constant, m.resistance, m.no_load_current, limit], 0.0)
            }
            // Zero says that there is a motor. The engine takes such a time as 1e-15 too.
            RotorDrive::Lag(time) => ([1.0, 1.0, 0.0, HUGE], time.max(1e-15)),
        };
        add(&motor);
        let range = actuator.control_range.map_or([-HUGE, HUGE], |r| [r.lower, r.upper]);
        add(&[range[0], range[1], lag, 0.0]);
        let ranges = [&rotor.thrust, &rotor.power];
        for range in ranges {
            // The builder of a model does not make so many points.
            add(&[f32::from_bits(range.start as u32), f32::from_bits(range.len() as u32)]);
        }
    }
    if model.rotors().is_empty() {
        add(&[0.0; 24]);
    }
    let points = model.curve_points();
    let mut lines = vec![[0.0; 4]; points.len().max(1)];
    for rotor in model.rotors() {
        for range in [&rotor.thrust, &rotor.power] {
            for at in range.clone() {
                let point = points[at];
                lines[at] = [point.ratio, point.value, point.value, 0.0];
                if at > range.start {
                    let before = points[at - 1];
                    let slope = (point.value - before.value) / (point.ratio - before.ratio);
                    lines[at][2..].copy_from_slice(&[before.value - slope * before.ratio, slope]);
                }
            }
        }
    }
    add(lines.as_flattened());
    words
}

/// The uniform buffer as a constant of the shader.
fn baked(words: &[u32], rotors: usize, drags: usize) -> String {
    // The shortest text that gives the same number again.
    let f = |word: &u32| format!("f32({:?})", f32::from_bits(*word));
    let list = |words: &[u32]| words.iter().map(f).collect::<Vec<_>>().join(", ");
    let rows = |words: &[u32]| {
        let rows = words.as_chunks::<4>().0.iter().map(|row| format!("vec4f({})", list(row)));
        format!("array({})", rows.collect::<Vec<_>>().join(", "))
    };
    let vector = |words: &[u32]| format!("vec3f({})", list(words));
    let rotor = |w: &[u32; 24]| {
        format!(
            "Rotor({}, {}, {}, {}, {}, {}u, {}, vec2u({}u, {}u), vec2u({}u, {}u))",
            vector(&w[0..3]),
            f(&w[3]),
            vector(&w[4..7]),
            f(&w[7]),
            list(&w[8..11]),
            w[11],
            list(&w[12..20]),
            w[20],
            w[21],
            w[22],
            w[23],
        )
    };
    let (head, rest) = words.split_at(16);
    let (drag_words, rest) = rest.split_at(4 * drags);
    let (rotor_words, points) = rest.split_at(24 * rotors);
    let all: Vec<_> = rotor_words.as_chunks::<24>().0.iter().map(rotor).collect();
    format!(
        "const model = Model({}, {}, {}, {}, vec4f({}), {}, {}, array({}), {});",
        vector(&head[0..3]),
        f(&head[3]),
        vector(&head[4..7]),
        f(&head[7]),
        list(&head[8..12]),
        f(&head[12]),
        rows(drag_words),
        all.join(", "),
        rows(points),
    )
}
