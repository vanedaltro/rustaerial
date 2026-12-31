//! The models of the trial, and starts for their copies.

use std::path::Path;

use rustaerial::load_file;
use rustaerial::math::{Quat, Random, Real, Vec3};
use rustaerial::model::{
    BodyHandle, CoefficientSpec, ContactMode, Integrator, Model, ModelBuilder, RotorCommand,
    RotorDrive, RotorVariation, State,
};

use crate::Fault;

/// `examples/quadrotor.xml` with its aerial block, but without contact and sensors, which are
/// not part of the trial.
pub fn quadrotor(integrator: Integrator) -> Result<ModelBuilder, Fault> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../examples/quadrotor.xml");
    let mut builder = load_file(path)?.builder;
    builder.clear_sensors();
    builder.options.constraints.contact = ContactMode::Off;
    builder.options.integrator = integrator;
    Ok(builder)
}

/// The same with coefficients from tables. The numbers are made up, with the shape of measured
/// ones: thrust falls to zero at an advance ratio near 1, and power rises a little before it falls.
pub fn with_tables(mut builder: ModelBuilder) -> ModelBuilder {
    let table = |points: &[[f64; 2]]| CoefficientSpec::Table(points.to_vec());
    for rotor in builder.rotors_mut() {
        rotor.thrust = table(&[
            [-0.2, 0.118],
            [0.0, 0.11],
            [0.2, 0.101],
            [0.4, 0.082],
            [0.6, 0.055],
            [0.8, 0.024],
            [1.0, -0.01],
        ]);
        rotor.power = table(&[
            [-0.2, 0.043],
            [0.0, 0.045],
            [0.2, 0.0465],
            [0.4, 0.043],
            [0.6, 0.034],
            [0.8, 0.021],
            [1.0, 0.006],
        ]);
    }
    builder
}

/// Models that each have one part more or another way through it, for finding out which part of
/// the shader is wrong.
pub fn parts(integrator: Integrator) -> Result<Vec<(&'static str, ModelBuilder)>, Fault> {
    let full = quadrotor(integrator)?;
    let mut bare = ModelBuilder::new();
    bare.options = full.options;
    // A centre and axes that are not those of the body, so that a mistake there shows.
    let mut body = full.bodies().next().ok_or("the example has a body")?.1.clone();
    body.mass.center = Vec3::new(0.01, -0.02, 0.03);
    body.mass.principal = Vec3::new(0.01, 0.013, 0.02);
    body.mass.attitude = Quat::from_rotation_vector(Vec3::new(0.3, -0.5, 0.2));
    let handle = bare.add_body(BodyHandle::WORLD, body);
    let mut drag = bare.clone();
    drag.options.wind = Vec3::new(3.0, -2.0, 0.5);
    for spec in full.drags() {
        drag.add_drag(rustaerial::model::DragSpec { body: handle, ..*spec });
    }
    let mut lag = full.clone();
    for rotor in lag.rotors_mut() {
        rotor.drive = RotorDrive::Lag(0.03);
    }
    let mut throttle = full.clone();
    for rotor in throttle.rotors_mut() {
        rotor.command = RotorCommand::Throttle;
    }
    let mut speed = full.clone();
    for rotor in speed.rotors_mut() {
        rotor.command = RotorCommand::Speed;
    }
    for actuator in speed.actuators_mut() {
        actuator.control_range = None;
    }
    let mut limit = full.clone();
    for rotor in limit.rotors_mut() {
        if let RotorDrive::Motor { motor, .. } = &mut rotor.drive {
            motor.current_limit = Some(8.0);
        }
    }
    let mut weak = full.clone();
    for battery in weak.batteries_mut() {
        // Half of the voltage is lost in it at full thrust, and it is soon empty.
        battery.resistance = 0.15;
        battery.capacity = 20.0;
    }
    Ok(vec![
        ("free body", bare),
        ("free body, drag, wind", drag),
        ("rotors that follow with a lag", lag),
        ("motors and battery", full.clone()),
        ("motors with a commanded speed", speed),
        ("motors with a throttle", throttle),
        ("motors with a current limit", limit),
        ("motors and a weak battery", weak),
        ("motors and tables", with_tables(full)),
    ])
}

/// How different the starts of copies are.
#[derive(Clone, Copy, Debug)]
pub struct Spread {
    /// In m/s and rad/s, for each axis in both directions.
    pub speed: f64,
    pub rate: f64,
    /// Each control value is the weight that a rotor carries, times 1 plus or minus this.
    pub control: f64,
    /// Whether attitudes are any at all, or within about 30 degrees of upright.
    pub any_attitude: bool,
    /// Whether each copy has its own wind, mass, motors and battery.
    pub varied: bool,
}

/// Flight as in a learning task.
pub const FLIGHT: Spread =
    Spread { speed: 3.0, rate: 2.0, control: 0.15, any_attitude: false, varied: true };
/// Tumbling with full differences between the rotors.
pub const WILD: Spread =
    Spread { speed: 10.0, rate: 10.0, control: 1.0, any_attitude: true, varied: true };

fn between(random: &mut Random, size: f64) -> f64 {
    (random.uniform::<f64>() * 2.0 - 1.0) * size
}

/// The control value that lets four rotors carry the drone: newtons, rad/s or a share.
fn hover_control<T: Real>(model: &Model<T>) -> f64 {
    match model.rotors().first().map(|rotor| rotor.command) {
        Some(RotorCommand::Speed) => 560.0,
        Some(RotorCommand::Throttle) => 0.4,
        _ => 1.2 * 9.81 / 4.0,
    }
}

/// The start of a copy. It is drawn in 64 bit and then rounded, so it is the same for both types.
pub fn start<T: Real>(model: &Model<T>, copy: u32, spread: Spread) -> State<T> {
    let mut state = State::new(model);
    let mut random = Random::new(2026, copy, 0, 1);
    let n = T::from_f64;
    for at in 0..3 {
        state.positions[at] = n(between(&mut random, 2.0));
        state.velocities[at] = n(between(&mut random, spread.speed));
        state.velocities[at + 3] = n(between(&mut random, spread.rate));
    }
    let [a, b] = random.normals::<f64>();
    let [c, d] = random.normals::<f64>();
    let attitude = if spread.any_attitude {
        Quat::new(a, b, c, d).normalized()
    } else {
        Quat::from_rotation_vector(Vec3::new(a, b, c) * 0.2)
    };
    let attitude = [attitude.w, attitude.x, attitude.y, attitude.z];
    for (to, value) in state.positions[3..].iter_mut().zip(attitude) {
        *to = n(value);
    }
    if spread.varied {
        vary(&mut state, &mut random);
    }
    set_controls(model, &mut state, copy, 0, spread);
    state
}

fn vary<T: Real>(state: &mut State<T>, random: &mut Random) {
    let n = T::from_f64;
    let mut factor = |size: f64| n(1.0 + between(random, size));
    let mass = &mut state.masses[1];
    let scale = factor(0.2);
    mass.mass *= scale;
    mass.principal = mass.principal * scale;
    let variation = &mut state.variation;
    variation.density = factor(0.1);
    for rotor in &mut variation.rotors {
        *rotor = RotorVariation {
            thrust: factor(0.1),
            torque: factor(0.1),
            speed_constant: factor(0.05),
            resistance: factor(0.1),
        };
    }
    for battery in &mut variation.batteries {
        battery.voltage = factor(0.05);
        battery.capacity = factor(0.1);
        battery.resistance = factor(0.3);
    }
    for drag in &mut variation.drags {
        *drag = factor(0.3);
    }
    // A factor minus one is a number around zero.
    variation.wind =
        Vec3::new(factor(1.0) - T::ONE, factor(1.0) - T::ONE, factor(1.0) - T::ONE) * n(4.0);
    for rotor in &mut state.rotors {
        rotor.effectiveness = n(1.0) - (factor(0.05) - n(0.95));
    }
}

/// New control values, as a policy would give them for decision number `decision`.
pub fn set_controls<T: Real>(
    model: &Model<T>,
    state: &mut State<T>,
    copy: u32,
    decision: u32,
    spread: Spread,
) {
    let mut random = Random::new(2026, copy, u64::from(decision), 2);
    let hover = hover_control(model);
    for control in &mut state.controls {
        *control = T::from_f64(hover * (1.0 + between(&mut random, spread.control)));
    }
}
