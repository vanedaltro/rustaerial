//! Rotors, batteries and drag in motion. The expected values are closed-form
//! solutions and laws of mechanics, written here independently of the engine.

mod common;

use std::sync::Arc;

use common::INTEGRATORS;
use rustaerial_dynamics::{Workspace, forward};
use rustaerial_flight::Propulsion;
use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{
    ActuatorSpec, BatterySpec, BodyHandle, BodySpec, CoefficientSpec, DragSpec, Dynamics,
    Integrator, JointKind, JointSpec, MassProperties, Model, ModelBuilder, Motor, MountSpec,
    Options, RotorCommand, RotorDrive, RotorSpec, Spin, StageKind, Stages, State, TargetSpec,
};
use rustaerial_sim::Simulation;

const MASS: f64 = 1.2;
const WEIGHT: f64 = MASS * 9.81;
const INERTIA: f64 = 4e-5;
const DIAMETER: f64 = 0.24;
const DENSITY: f64 = 1.225;
const CT: f64 = 0.11;
const CP: f64 = 0.045;
/// Volts for each rad/s, and Nm for each ampere.
const EMF: f64 = 1.0 / 96.0;
const RESISTANCE: f64 = 0.12;
const NO_LOAD: f64 = 0.6;
/// The torque of the air for each (rad/s)^2.
fn air_torque() -> f64 {
    CP * DENSITY * DIAMETER.powi(5) / std::f64::consts::TAU.powi(3)
}

/// What a test changes in the quadrotor.
#[derive(Clone)]
struct Quad {
    options: Options<f64>,
    command: RotorCommand,
    drive: RotorDrive<f64>,
    battery: BatterySpec,
    has_rotors: bool,
    /// Holds the body, as on a test stand.
    is_held: bool,
    /// Tilts all rotors about x, against the symmetry.
    tilt: f64,
    inertia: f64,
}

impl Quad {
    fn new(integrator: Integrator) -> Self {
        let motor = Motor {
            speed_constant: 1.0 / EMF,
            resistance: RESISTANCE,
            no_load_current: NO_LOAD,
            current_limit: None,
        };
        Self {
            options: Options { integrator, ..Options::default() },
            command: RotorCommand::Thrust,
            drive: RotorDrive::Motor { motor, battery: 0 },
            battery: BatterySpec {
                name: "pack".into(),
                full_voltage: 16.8,
                empty_voltage: 12.8,
                capacity: 5400.0,
                resistance: 0.012,
            },
            has_rotors: true,
            is_held: false,
            tilt: 0.0,
            inertia: INERTIA,
        }
    }

    fn step(mut self, step: f64) -> Self {
        self.options.timestep = step;
        self
    }

    /// No air and no gravity.
    fn in_space(mut self) -> Self {
        (self.options.air_density, self.options.gravity) = (0.0, Vec3::ZERO);
        self
    }

    fn builder(&self) -> ModelBuilder {
        let mut builder = ModelBuilder::new();
        builder.options = self.options;
        let free = JointSpec { kind: JointKind::Free, ..JointSpec::default() };
        let body = builder.add_body(
            BodyHandle::WORLD,
            BodySpec {
                mass: MassProperties {
                    mass: MASS,
                    principal: Vec3::new(0.01, 0.012, 0.02),
                    ..MassProperties::default()
                },
                joints: if self.is_held { Vec::new() } else { vec![free] },
                ..BodySpec::default()
            },
        );
        builder.add_battery(self.battery.clone());
        for (x, y, spin) in
            [(1.0, 1.0, -1.0), (-1.0, 1.0, 1.0), (-1.0, -1.0, -1.0), (1.0, -1.0, 1.0)]
        {
            let site = MountSpec {
                body,
                position: Vec3::new(0.15 * x, 0.15 * y, 0.02),
                attitude: Quat::from_rotation_vector(Vec3::new(self.tilt, 0.0, 0.0)),
            };
            // As in MuJoCo: a clockwise rotor turns the body counterclockwise.
            let actuator = builder.add_actuator(ActuatorSpec {
                target: TargetSpec::Site { site, reference: None },
                gear: [0.0, 0.0, 1.0, 0.0, 0.0, -0.016 * spin],
                ..ActuatorSpec::default()
            });
            if self.has_rotors {
                builder.add_rotor(RotorSpec {
                    name: String::new(),
                    actuator,
                    place: None,
                    spin: if spin > 0.0 { Spin::Counterclockwise } else { Spin::Clockwise },
                    command: self.command,
                    diameter: DIAMETER,
                    inertia: self.inertia,
                    thrust: CoefficientSpec::Constant(CT),
                    power: CoefficientSpec::Constant(CP),
                    drive: self.drive,
                });
            }
        }
        builder
    }

    fn fly<T: Real>(&self, controls: [f64; 4]) -> Simulation<T> {
        let model = Arc::new(self.builder().build().unwrap());
        let mut simulation = Simulation::new(model, 1).unwrap();
        control(&mut simulation, controls);
        simulation
    }
}

fn control<T: Real>(simulation: &mut Simulation<T>, controls: impl IntoIterator<Item = f64>) {
    let mut copy = simulation.states_mut().copy_mut(0).unwrap();
    for (slot, value) in copy.controls_mut().iter_mut().zip(controls) {
        *slot = T::from_f64(value);
    }
}

fn step<T: Real>(simulation: &mut Simulation<T>, steps: usize) {
    simulation.step(steps).unwrap();
    assert_eq!(simulation.failures().next(), None);
}

fn state<T: Real>(simulation: &Simulation<T>) -> State<T> {
    let mut state = State::new(simulation.model());
    simulation.states().load(0, &mut state).unwrap();
    state
}

/// The accelerations that the rotors of a state cause.
fn accelerations(model: &Model<f64>, state: &State<f64>) -> Vec<f64> {
    let mut stages = Stages::new();
    stages.add(StageKind::Propulsion, Propulsion::new(model).unwrap());
    let mut workspace = Workspace::new(model);
    forward(model, &stages, state, &mut workspace).unwrap();
    workspace.accelerations().to_vec()
}

#[track_caller]
fn close(ours: f64, expected: f64, limit: f64) {
    let error = (ours - expected).abs();
    assert!(error <= limit, "{ours} instead of {expected}, {error:e} > {limit:e}");
}

/// The speed at which a motor with this share of `voltage` settles: the positive
/// solution of `q w^2 + k^2/r w = k (share * voltage / r - no-load current)`. With
/// a battery that has a resistance, the motor feels it as `share^2` times that.
fn settled_speed(share: f64, voltage: f64, battery_resistance: f64) -> f64 {
    let resistance = RESISTANCE + share * share * battery_resistance;
    let (a, b) = (air_torque(), EMF * EMF / resistance);
    let c = EMF * (share * voltage / resistance - NO_LOAD);
    ((b * b + 4.0 * a * c).sqrt() - b) / (2.0 * a)
}

/// "Step command" of the specification.
#[test]
fn a_step_of_the_throttle_settles_without_overshoot() {
    for (resistance, integrator) in [(0.0, 0), (0.05, 1), (0.3, 2)] {
        for timestep in [0.0005, 0.002, 0.004, 0.02] {
            let mut quad = Quad::new(INTEGRATORS[integrator]).step(timestep);
            quad.command = RotorCommand::Throttle;
            quad.is_held = true;
            quad.battery.empty_voltage = quad.battery.full_voltage;
            quad.battery.resistance = resistance;
            // Only the first rotor runs, so that it has the battery for itself.
            let mut simulation = quad.fly::<f64>([0.3, 0.0, 0.0, 0.0]);
            simulation.settle_rotors().unwrap();
            let speed = |simulation: &Simulation<f64>| state(simulation).rotors[0].speed;
            let slow = settled_speed(0.3, 16.8, resistance);
            close(speed(&simulation), slow, 1e-6 * slow);
            control(&mut simulation, [0.7, 0.0, 0.0, 0.0]);
            let fast = settled_speed(0.7, 16.8, resistance);
            let mut last = speed(&simulation);
            // Many time constants of at most 60 ms.
            for _ in 0..200 {
                step(&mut simulation, 1);
                let now = speed(&simulation);
                assert!(now >= last - 1e-9 * fast && now <= fast * (1.0 + 1e-9), "{now} {last}");
                last = now;
            }
            step(&mut simulation, if timestep < 0.001 { 8000 } else { 2000 });
            // 0.1 percent is asked for. The solution is exact up to rounding.
            close(speed(&simulation), fast, 1e-9 * fast);
        }
    }
}

/// While a rotor speeds up at a constant voltage, `J dw/dt = -q (w - a) (w - b)` with
/// the two solutions `a > b` of the settled state. So `(w - a) / (w - b)` decays
/// exponentially.
#[test]
fn the_way_to_a_new_speed_converges_to_the_exact_one() {
    let errors = [0.004, 0.002, 0.001, 0.0005].map(|timestep| {
        let mut quad = Quad::new(Integrator::Euler).step(timestep);
        quad.command = RotorCommand::Throttle;
        quad.battery.empty_voltage = quad.battery.full_voltage;
        quad.battery.resistance = 0.0;
        let mut simulation = quad.fly::<f64>([0.3, 0.0, 0.0, 0.0]);
        simulation.settle_rotors().unwrap();
        control(&mut simulation, [0.7, 0.0, 0.0, 0.0]);
        let (start, a) = (settled_speed(0.3, 16.8, 0.0), settled_speed(0.7, 16.8, 0.0));
        let b = -a - EMF * EMF / RESISTANCE / air_torque();
        let time = 0.02;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        step(&mut simulation, (time / timestep).round() as usize);
        let decay = (-air_torque() / INERTIA * (a - b) * time).exp();
        let ratio = (start - a) / (start - b) * decay;
        let exact = (a - b * ratio) / (1.0 - ratio);
        (state(&simulation).rotors[0].speed - exact).abs() / (a - start)
    });
    // Backward Euler is of first order: half the step, half the error.
    for pair in errors.windows(2) {
        assert!((1.8..2.2).contains(&(pair[0] / pair[1])), "{errors:?}");
    }
    assert!(errors[1] < 0.02, "{errors:?}");
}

/// A torque that does not change gives a constant acceleration, which is exact.
#[test]
fn the_current_limit_holds() {
    let mut quad = Quad::new(Integrator::Euler).in_space();
    quad.command = RotorCommand::Speed;
    let RotorDrive::Motor { motor, .. } = &mut quad.drive else { panic!("it has a motor") };
    motor.current_limit = Some(10.0);
    let mut simulation = quad.fly::<f64>([700.0; 4]);
    step(&mut simulation, 100);
    let state = state(&simulation);
    let speed = EMF * (10.0 - NO_LOAD) / INERTIA * 0.2;
    assert!(speed < 700.0);
    for rotor in &state.rotors {
        close(rotor.speed, speed, 1e-12 * speed);
    }
    // Four motors take the power of windings and shaft from one battery.
    let battery = state.batteries[0];
    let power = 4.0 * 10.0 * (RESISTANCE * 10.0 + EMF * speed);
    close(battery.voltage * battery.current, power, 1e-6 * power);
}

#[test]
fn a_rotor_without_a_motor_follows_with_its_time_constant() {
    for integrator in INTEGRATORS {
        let mut quad = Quad::new(integrator).step(0.004);
        (quad.command, quad.drive) = (RotorCommand::Speed, RotorDrive::Lag(0.03));
        let mut simulation = quad.fly::<f64>([500.0; 4]);
        step(&mut simulation, 25);
        let expected = 500.0 * (1.0 - (-0.1_f64 / 0.03).exp());
        close(state(&simulation).rotors[0].speed, expected, 1e-10);
        // It takes nothing from the battery.
        assert_eq!(state(&simulation).batteries[0].charge_used, 0.0);
    }
}

/// Rotors that react within microseconds, at steps up to 20 ms.
#[test]
fn tiny_rotors_are_stable_at_large_steps() {
    fn run<T: Real>(limit: f64) {
        for integrator in INTEGRATORS {
            for timestep in [0.001, 0.004, 0.02] {
                for command in [RotorCommand::Thrust, RotorCommand::Throttle] {
                    let mut quad = Quad::new(integrator).step(timestep);
                    (quad.inertia, quad.command) = (1e-9, command);
                    quad.battery.empty_voltage = quad.battery.full_voltage;
                    let mut simulation = quad.fly::<T>([0.5; 4]);
                    step(&mut simulation, 5);
                    let speed =
                        |simulation: &Simulation<T>| state(simulation).rotors[0].speed.to_f64();
                    let settled = speed(&simulation);
                    assert!((100.0..1000.0).contains(&settled));
                    for _ in 0..200 {
                        step(&mut simulation, 1);
                        close(speed(&simulation), settled, limit * settled);
                    }
                }
            }
        }
    }
    // The solution moves within the rounding of voltage and current.
    run::<f64>(1e-12);
    run::<f32>(1e-5);
}

/// "Hover in both simulators" of the specification, for our side: also compared with
/// the plain motors that the rotors replace, which are tested against MuJoCo.
#[test]
fn a_quarter_of_the_weight_on_each_rotor_hovers() {
    for integrator in INTEGRATORS {
        let quad = Quad::new(integrator);
        let mut simulation = quad.fly::<f64>([WEIGHT / 4.0; 4]);
        simulation.settle_rotors().unwrap();
        step(&mut simulation, 2500);
        let state = state(&simulation);
        // 1 mm is asked for.
        assert!(state.positions[2].abs() < 1e-9, "{integrator:?}: {}", state.positions[2]);
        assert!(state.velocities[5].abs() < 1e-9);
        // The charge that four rotors need for the torque of the air and friction.
        let speed =
            (WEIGHT / 4.0 / (CT * DENSITY * DIAMETER.powi(4))).sqrt() * std::f64::consts::TAU;
        let current = air_torque() * speed * speed / EMF + NO_LOAD;
        let power = 4.0 * current * (RESISTANCE * current + EMF * speed);
        let battery = state.batteries[0];
        close(battery.voltage * battery.current, power, 1e-6 * power);
    }
}

/// The same control value gives the same steady thrust as a plain motor of MuJoCo,
/// also with a gear. The torque about the axis has the same sign; its size follows
/// from the propeller, not from the gear.
#[test]
fn the_control_value_means_the_same_as_for_a_plain_motor() {
    let mut quad = Quad::new(Integrator::Euler);
    let controls = [2.0, 3.0, 3.5, 4.0];
    let accelerations = [false, true].map(|has_rotors| {
        quad.has_rotors = has_rotors;
        let mut builder = quad.builder();
        for actuator in builder.actuators_mut() {
            actuator.gear = actuator.gear.map(|value| 1.5 * value);
        }
        let model = Arc::new(builder.build::<f64>().unwrap());
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        control(&mut simulation, controls);
        simulation.settle_rotors().unwrap();
        let state = state(&simulation);
        if has_rotors {
            return self::accelerations(&model, &state);
        }
        let mut workspace = Workspace::new(&model);
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        workspace.accelerations().to_vec()
    });
    let [plain, rotor] = accelerations;
    for axis in 0..5 {
        close(rotor[axis], plain[axis], 1e-11);
    }
    let per_thrust = DIAMETER * CP / (std::f64::consts::TAU * CT);
    close(rotor[5], plain[5] * per_thrust / 0.016, 1e-11);
    assert!(plain[5] < -0.1);
}

/// A command below zero, a motor that is off and a missing atmosphere: the rotor
/// stands still.
#[test]
fn a_rotor_cannot_turn_backwards_or_pull_without_air() {
    for (control, air_density, actuation) in
        [(-2.0, 1.2, true), (2.0, 0.0, true), (2.0, 1.2, false)]
    {
        let mut quad = Quad::new(Integrator::Euler);
        (quad.options.air_density, quad.options.actuation) = (air_density, actuation);
        let mut simulation = quad.fly::<f64>([control; 4]);
        step(&mut simulation, 100);
        let state = state(&simulation);
        assert!(state.rotors.iter().all(|rotor| rotor.speed == 0.0));
        assert_eq!(state.batteries[0].charge_used, 0.0);
        close(state.velocities[2], -9.81 * 0.2, 1e-12);
    }
}

/// Angular momentum about the centre of mass in world axes: of the body with the
/// rotors standing still, plus what the rotors have because they turn.
fn momentum(model: &Model<f64>, state: &State<f64>) -> Vec3<f64> {
    let attitude = Quat::from_array(state.positions[3..7].try_into().unwrap()).normalized();
    let rate = Vec3::from_array(state.velocities[3..6].try_into().unwrap());
    let mut sum = state.masses[1].principal.component_mul(rate);
    for (rotor, now) in model.rotors().iter().zip(&state.rotors) {
        sum += rotor.axis * (rotor.spin * rotor.inertia * now.speed);
    }
    attitude.to_matrix() * sum
}

/// The change of the momentum, relative to that of one rotor, while its speed is
/// changed over a second.
fn momentum_error(quad: &Quad, start: [f64; 4], rate: Vec3<f64>) -> f64 {
    let mut simulation = quad.fly::<f64>(start);
    simulation.settle_rotors().unwrap();
    for (slot, value) in simulation
        .states_mut()
        .copy_mut(0)
        .unwrap()
        .velocities_mut()
        .iter_mut()
        .skip(3)
        .zip(rate.to_array())
    {
        *slot = value;
    }
    let model = Arc::clone(simulation.model());
    let before = momentum(&model, &state(&simulation));
    let mut controls = start;
    let mut worst: f64 = 0.0;
    for target in [900.0, 200.0, 500.0] {
        controls[1] = target;
        control(&mut simulation, controls);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        step(&mut simulation, (0.3 / quad.options.timestep).round() as usize);
        assert!((state(&simulation).rotors[1].speed - start[1]).abs() > 50.0);
        let change = momentum(&model, &state(&simulation)) - before;
        worst = worst.max(change.norm());
    }
    worst / (INERTIA * 500.0)
}

/// "Conserved momentum" of the specification.
#[test]
fn a_rotor_that_changes_its_speed_conserves_momentum() {
    for integrator in INTEGRATORS {
        let mut quad = Quad::new(integrator).in_space();
        quad.command = RotorCommand::Speed;
        // The body turns about the axis of the rotor, which is a principal one.
        let error = momentum_error(&quad, [400.0; 4], Vec3::ZERO);
        assert!(error < 1e-11, "{integrator:?}: {error:e}");
        // Without momentum in total, also about any other axis.
        quad.tilt = 0.7;
        let error = momentum_error(&quad, [0.0; 4], Vec3::ZERO);
        assert!(error < 1e-11, "{integrator:?}: {error:e}");
    }
    // A vehicle that tumbles under gyroscopic torques: Runge-Kutta reaches 1e-8.
    let mut quad = Quad::new(Integrator::RungeKutta4).in_space();
    (quad.command, quad.tilt) = (RotorCommand::Speed, 0.7);
    let rate = Vec3::new(1.0, -2.0, 1.5);
    let error = momentum_error(&quad, [400.0, 600.0, 300.0, 100.0], rate);
    println!("tumbling: {error:e}");
    assert!(error < 1e-8, "{error:e}");
}

/// The other integrators are of first order, for the gyroscopic torques of rotors as
/// for those of the body itself.
#[test]
fn a_tumbling_vehicle_converges_to_conserved_momentum() {
    for integrator in [Integrator::Euler, Integrator::ImplicitFast] {
        let errors = [0.002, 0.001, 0.0005].map(|timestep| {
            let mut quad = Quad::new(integrator).in_space().step(timestep);
            (quad.command, quad.tilt) = (RotorCommand::Speed, 0.7);
            momentum_error(&quad, [400.0, 600.0, 300.0, 100.0], Vec3::new(1.0, -2.0, 1.5))
        });
        println!("{integrator:?}: {errors:?}");
        for pair in errors.windows(2) {
            assert!((1.7..2.3).contains(&(pair[0] / pair[1])), "{integrator:?}: {errors:?}");
        }
    }
}

/// The same for a rotor on an arm that swings on a hinge, with the momentum of all
/// bodies about the origin of the world.
#[test]
fn a_rotor_on_a_hinged_arm_conserves_momentum() {
    let mass = |mass, x, y, z| MassProperties {
        mass,
        principal: Vec3::new(x, y, z),
        ..MassProperties::default()
    };
    let error = |integrator, timestep: f64| {
        let mut builder = ModelBuilder::new();
        builder.options =
            Options { integrator, ..Quad::new(integrator).in_space().step(timestep).options };
        let hull = BodySpec {
            mass: mass(1.2, 0.01, 0.012, 0.02),
            joints: vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }],
            ..BodySpec::default()
        };
        let hull = builder.add_body(BodyHandle::WORLD, hull);
        let hinge = JointSpec {
            kind: JointKind::Hinge,
            axis: Vec3::new(1.0, 0.5, 0.0),
            ..JointSpec::default()
        };
        let arm = BodySpec {
            position: Vec3::new(0.1, 0.2, 0.0),
            mass: mass(0.3, 0.002, 0.003, 0.004),
            joints: vec![hinge],
            ..BodySpec::default()
        };
        let arm = builder.add_body(hull, arm);
        let actuator = builder.add_actuator(ActuatorSpec::default());
        builder.add_rotor(RotorSpec {
            name: String::new(),
            actuator,
            place: Some(MountSpec {
                body: arm,
                position: Vec3::new(0.0, 0.1, 0.0),
                attitude: Quat::from_rotation_vector(Vec3::new(0.4, 0.3, 0.0)),
            }),
            spin: Spin::Clockwise,
            command: RotorCommand::Speed,
            diameter: DIAMETER,
            inertia: INERTIA,
            thrust: CoefficientSpec::Constant(CT),
            power: CoefficientSpec::Constant(CP),
            drive: RotorDrive::Lag(0.05),
        });
        let model = Arc::new(builder.build::<f64>().unwrap());
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        let mut copy = simulation.states_mut().copy_mut(0).unwrap();
        let start = [0.1, -0.2, 0.3, 1.0, -2.0, 1.5, 0.7];
        copy.velocities_mut().iter_mut().zip(start).for_each(|(slot, value)| *slot = value);
        *copy.controls_mut().get_mut(0).unwrap() = 700.0;
        let total = |simulation: &Simulation<f64>| {
            let state = state(simulation);
            let mut workspace = Workspace::new(&model);
            forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
            let mut sum = Vec3::ZERO;
            // All centres of mass are at the origins of the bodies.
            for (motion, mass) in workspace.bodies().iter().zip(&state.masses).skip(1) {
                let velocity = motion.pose.rotation * motion.velocity.linear;
                let spin = mass.principal.component_mul(motion.velocity.angular);
                sum += motion.pose.rotation * spin;
                sum += motion.pose.position.cross(velocity) * mass.mass;
            }
            let rotor = &model.rotors()[0];
            let along = rotor.axis * (rotor.spin * rotor.inertia * state.rotors[0].speed);
            sum + workspace.bodies()[rotor.body].pose.rotation * along
        };
        let before = total(&simulation);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        step(&mut simulation, (0.4 / timestep).round() as usize);
        assert!(state(&simulation).rotors[0].speed > 690.0);
        (total(&simulation) - before).norm() / before.norm()
    };
    let exact = error(Integrator::RungeKutta4, 0.002);
    println!("arm: {exact:e}");
    assert!(exact < 1e-8, "{exact:e}");
    for integrator in [Integrator::Euler, Integrator::ImplicitFast] {
        let errors = [0.002, 0.001, 0.0005].map(|timestep| error(integrator, timestep));
        println!("arm, {integrator:?}: {errors:?}");
        for pair in errors.windows(2) {
            assert!((1.7..2.3).contains(&(pair[0] / pair[1])), "{integrator:?}: {errors:?}");
        }
    }
}

/// "Long hover" of the specification. The battery is small, so that this takes
/// seconds and not minutes.
#[test]
fn a_hover_with_constant_throttle_ends_with_an_empty_battery() {
    fn run<T: Real>(limit: f64) {
        for integrator in INTEGRATORS {
            let mut quad = Quad::new(integrator);
            quad.command = RotorCommand::Throttle;
            quad.battery.capacity = 100.0;
            let speed =
                (WEIGHT / 4.0 / (CT * DENSITY * DIAMETER.powi(4))).sqrt() * std::f64::consts::TAU;
            // The voltage of the motor over that of the battery with its load.
            let current = air_torque() * speed * speed / EMF + NO_LOAD;
            let motor = RESISTANCE * current + EMF * speed;
            // 4 share current resistance + motor / share = open voltage
            let (a, b) = (4.0 * current * 0.012, 16.8);
            let share = (b - (b * b - 4.0 * a * motor).sqrt()) / (2.0 * a);
            let mut simulation = quad.fly::<T>([share; 4]);
            simulation.settle_rotors().unwrap();
            close(state(&simulation).rotors[0].speed.to_f64(), speed, 1e-4 * speed);

            let (mut charge, mut last, mut steps) = (0.0, f64::INFINITY, 0);
            loop {
                step(&mut simulation, 1);
                let state = state(&simulation);
                let battery = state.batteries[0];
                charge += battery.current.to_f64() * 0.002;
                let (used, speed) = (battery.charge_used.to_f64(), state.rotors[0].speed.to_f64());
                // 0.1 percent is asked for.
                close(used, charge, limit * charge.max(1.0));
                assert!(speed <= last * (1.0 + 1e-6));
                last = speed;
                steps += 1;
                if used >= 100.0 {
                    // Less than the charge of one step is taken too much.
                    assert!(used < 100.0 + 0.002 * 30.0);
                    break;
                }
            }
            assert!((1000..10_000).contains(&steps), "{steps}");
            assert!(last < 0.8 * speed, "{last}");
            let left =
                simulation.model().batteries()[0].charge_left(&state(&simulation).batteries[0]);
            assert_eq!(left, T::ZERO);
            // Now there is no voltage, and the rotors run out.
            let charge = state(&simulation).batteries[0].charge_used;
            step(&mut simulation, 5000);
            let state = state(&simulation);
            assert_eq!(state.batteries[0].charge_used, charge);
            assert_eq!((state.batteries[0].voltage, state.rotors[0].speed), (T::ZERO, T::ZERO));
        }
    }
    run::<f64>(1e-12);
    run::<f32>(1e-6);
}

/// A battery that is too weak for what the rotors ask for: they get what there is.
#[test]
fn a_weak_battery_gives_all_it_can() {
    let mut quad = Quad::new(Integrator::Euler);
    quad.battery.empty_voltage = quad.battery.full_voltage;
    quad.battery.resistance = 1.0;
    quad.is_held = true;
    let mut simulation = quad.fly::<f64>([20.0; 4]);
    // Many time constants of 0.25 s.
    step(&mut simulation, 5000);
    let state = state(&simulation);
    // All four at full voltage: together they are like one motor with a quarter of the
    // resistance, so each feels four times that of the battery.
    let speed = settled_speed(1.0, 16.8, 4.0);
    for rotor in &state.rotors {
        close(rotor.speed, speed, 1e-7 * speed);
    }
    close(state.batteries[0].voltage + state.batteries[0].current, 16.8, 1e-6);
}

/// More rotors on a battery than are prepared together.
#[test]
fn twelve_rotors_share_a_battery() {
    let mut quad = Quad::new(Integrator::Euler);
    quad.battery.empty_voltage = quad.battery.full_voltage;
    (quad.command, quad.is_held) = (RotorCommand::Throttle, true);
    let mut builder = quad.builder();
    let body = builder.bodies().next().unwrap().0;
    let place = MountSpec { body, position: Vec3::ZERO, attitude: Quat::IDENTITY };
    for _ in 4..12 {
        let actuator = builder.add_actuator(ActuatorSpec::default());
        let rotor = RotorSpec { actuator, place: Some(place), ..builder.rotors()[0].clone() };
        builder.add_rotor(rotor);
    }
    let mut simulation = Simulation::new(Arc::new(builder.build::<f64>().unwrap()), 1).unwrap();
    control(&mut simulation, [0.6; 12]);
    simulation.settle_rotors().unwrap();
    // Each feels the current of all twelve in the battery.
    let speed = settled_speed(0.6, 16.8, 12.0 * 0.012);
    for rotor in &state(&simulation).rotors {
        close(rotor.speed, speed, 1e-7 * speed);
    }
}

/// The actuator that commands a rotor reports its force and follows its own dynamics.
#[test]
fn a_command_passes_through_the_dynamics_of_its_actuator() {
    for integrator in INTEGRATORS {
        let mut builder = Quad::new(integrator).builder();
        // As in MuJoCo, only this pairing follows the exact solution so closely.
        let is_runge_kutta = integrator == Integrator::RungeKutta4;
        let filter = if is_runge_kutta { Dynamics::Filter } else { Dynamics::ExactFilter };
        builder.actuators_mut()[0].dynamics = filter(0.05);
        let model = Arc::new(builder.build::<f64>().unwrap());
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        control(&mut simulation, [3.0; 4]);
        step(&mut simulation, 50);
        let state = state(&simulation);
        // Runge-Kutta errs by at most (0.002 / 0.05)^5 / 120 of 3 N in each of 50 steps.
        let expected = 3.0 * (1.0 - (-2.0_f64).exp());
        close(state.activations[0], expected, 1.3e-7);
        let mut workspace = Workspace::new(&model);
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        close(workspace.actuator(0).unwrap().force, state.activations[0], 0.0);
        close(workspace.actuator(1).unwrap().force, 3.0, 0.0);
    }
}

/// "Failed motor" of the specification: only the thrust and torque of that rotor
/// disappear, also half of them, and in each copy alone.
#[test]
fn a_failed_rotor_loses_its_thrust_and_torque() {
    for integrator in INTEGRATORS {
        let model = Arc::new(Quad::new(integrator).builder().build::<f64>().unwrap());
        let mut simulation = Simulation::new(Arc::clone(&model), 3).unwrap();
        for copy in 0..3 {
            let mut copy = simulation.states_mut().copy_mut(copy).unwrap();
            copy.controls_mut().iter_mut().for_each(|slot| *slot = WEIGHT / 4.0);
        }
        simulation.settle_rotors().unwrap();
        simulation.step(500).unwrap();
        for (copy, effectiveness) in [(1, 0.0), (2, 0.5)] {
            let mut copy = simulation.states_mut().copy_mut(copy).unwrap();
            let rotor = copy.as_ref().rotor(0).unwrap();
            let failed = rustaerial_model::RotorState { effectiveness, ..rotor };
            copy.set_rotor(0, &failed).unwrap();
        }
        for (copy, lost) in [(0, 0.0), (1, 1.0), (2, 0.5)] {
            let mut state = State::new(&model);
            simulation.states().load(copy, &mut state).unwrap();
            let ours = accelerations(&model, &state);
            let thrust = lost * WEIGHT / 4.0;
            let torque = DIAMETER * CP / (std::f64::consts::TAU * CT) * thrust;
            // It is at (0.15, 0.15), and its torque was counterclockwise.
            let expected = [
                0.0,
                0.0,
                -thrust / MASS,
                -0.15 * thrust / 0.01,
                0.15 * thrust / 0.012,
                -torque / 0.02,
            ];
            for (ours, expected) in ours.into_iter().zip(expected) {
                close(ours, expected, 1e-9);
            }
        }
        simulation.step(100).unwrap();
        assert_eq!(simulation.failures().count(), 0);
        let height = |copy| simulation.states().copy(copy).unwrap().positions().get(2).unwrap();
        assert!(height(0).abs() < 1e-9);
        assert!(height(1) < height(2) && height(2) < -0.01);
        // The healthy rotors turn as before.
        let speed = |copy| simulation.states().copy(copy).unwrap().rotor(3).unwrap().speed;
        close(speed(1), speed(0), 1e-9 * speed(0));
    }
}

/// "Terminal velocity" of the specification: `sqrt(2 m g / (density area cd))`, in
/// wind, for a body that falls along one of its axes.
#[test]
fn a_falling_body_reaches_its_terminal_velocity() {
    for integrator in INTEGRATORS {
        for (attitude, area) in [
            (Vec3::ZERO, 0.035),
            (Vec3::new(std::f64::consts::FRAC_PI_2, 0.0, 0.0), 0.012),
            (Vec3::new(0.0, std::f64::consts::FRAC_PI_2, 0.0), 0.02),
        ] {
            let mut quad = Quad::new(integrator);
            quad.has_rotors = false;
            quad.options.wind = Vec3::new(3.0, -2.0, 1.0);
            // The simple fluid model would add to the drag if it still acted.
            (quad.options.density, quad.options.viscosity) = (1.0, 1e-5);
            let mut builder = quad.builder();
            let body = builder.bodies().next().unwrap().0;
            let area_of = Vec3::new(0.02, 0.012, 0.035);
            builder.add_drag(DragSpec { body, area: area_of, coefficient: 1.1 });
            let model = Arc::new(builder.build::<f64>().unwrap());
            let mut simulation = Simulation::new(model, 1).unwrap();
            let turn = Quat::from_rotation_vector(attitude).to_array();
            let mut copy = simulation.states_mut().copy_mut(0).unwrap();
            copy.positions_mut().iter_mut().skip(3).zip(turn).for_each(|(slot, q)| *slot = q);
            step(&mut simulation, 60_000);
            let velocities = state(&simulation).velocities;
            let speed = (2.0 * WEIGHT / (DENSITY * area * 1.1)).sqrt();
            // 0.1 percent is asked for. What is left of the start decays exponentially,
            // over about 20 time constants.
            for (ours, expected) in velocities.iter().zip([3.0, -2.0, 1.0 - speed]) {
                close(*ours, expected, 1e-7 * speed);
            }
        }
    }
}

/// Counts the steps in which a rotor leaves its table, for each copy.
#[test]
fn leaving_a_table_is_counted() {
    let mut quad = Quad::new(Integrator::RungeKutta4);
    (quad.has_rotors, quad.options.gravity) = (false, Vec3::ZERO);
    let mut builder = quad.builder();
    let body = builder.bodies().next().unwrap().0;
    let actuator = builder.add_actuator(ActuatorSpec::default());
    builder.add_rotor(RotorSpec {
        name: String::new(),
        actuator,
        place: Some(MountSpec { body, position: Vec3::ZERO, attitude: Quat::IDENTITY }),
        spin: Spin::Clockwise,
        command: RotorCommand::Speed,
        diameter: DIAMETER,
        inertia: INERTIA,
        thrust: CoefficientSpec::Table(vec![[0.0, 0.1], [0.8, 0.01]]),
        power: CoefficientSpec::Constant(CP),
        drive: RotorDrive::Lag(0.0),
    });
    let model = Arc::new(builder.build::<f64>().unwrap());
    let mut simulation = Simulation::new(model, 3).unwrap();
    // 100 turns per second: an advance ratio of 0.8 is 19.2 m/s.
    for (copy, speed) in [(0, 15.0), (1, 25.0), (2, -5.0)] {
        let mut copy = simulation.states_mut().copy_mut(copy).unwrap();
        *copy.velocities_mut().get_mut(2).unwrap() = speed;
        *copy.controls_mut().get_mut(actuator).unwrap() = 100.0 * std::f64::consts::TAU;
    }
    simulation.step(10).unwrap();
    let count = |simulation: &Simulation<f64>, copy| {
        simulation.states().copy(copy).unwrap().rotor(0).unwrap().steps_outside
    };
    assert_eq!([0, 1, 2].map(|copy| count(&simulation, copy)), [0.0, 10.0, 10.0]);
    simulation.reset(1).unwrap();
    assert_eq!(count(&simulation, 1), 0.0);
}

/// Air that is faster than a propeller can drive it, where its power coefficient is
/// negative. The speed after `settle_rotors` must be the one that many steps lead to.
#[test]
fn settling_finds_the_speed_at_which_the_air_drives_a_rotor() {
    let mut driven = 0;
    for (command, control, start) in [
        (RotorCommand::Speed, 600.0, 0.0),
        (RotorCommand::Speed, 100.0, 0.0),
        (RotorCommand::Speed, 900.0, 0.0),
        // Faster than the command, which the air then keeps up.
        (RotorCommand::Speed, 100.0, 800.0),
        (RotorCommand::Speed, 0.0, 800.0),
        // No propeller starts by itself here: a standing one has no load.
        (RotorCommand::Speed, 0.0, 0.0),
        (RotorCommand::Throttle, 0.05, 0.0),
        (RotorCommand::Throttle, 0.05, 800.0),
        (RotorCommand::Throttle, 0.4, 0.0),
        (RotorCommand::Throttle, 0.4, 900.0),
    ] {
        for current_limit in [None, Some(5.0)] {
            let mut quad = Quad::new(Integrator::Euler).step(0.01);
            quad.is_held = true;
            quad.battery.empty_voltage = quad.battery.full_voltage;
            quad.options.wind = Vec3::new(0.0, 0.0, -20.0);
            quad.has_rotors = false;
            let mut builder = quad.builder();
            let body = builder.bodies().next().unwrap().0;
            let actuator = builder.add_actuator(ActuatorSpec::default());
            let RotorDrive::Motor { mut motor, battery } = quad.drive else { panic!() };
            motor.current_limit = current_limit;
            builder.add_rotor(RotorSpec {
                name: String::new(),
                actuator,
                place: Some(MountSpec { body, position: Vec3::ZERO, attitude: Quat::IDENTITY }),
                spin: Spin::Clockwise,
                command,
                diameter: DIAMETER,
                inertia: INERTIA,
                thrust: CoefficientSpec::Constant(CT),
                power: CoefficientSpec::Table(vec![
                    [0.0, 0.045],
                    [0.4, 0.04],
                    [0.8, -0.005],
                    [1.2, -0.03],
                ]),
                drive: RotorDrive::Motor { motor, battery },
            });
            let model = Arc::new(builder.build::<f64>().unwrap());
            let mut first = State::new(&model);
            (first.controls[actuator], first.rotors[0].speed) = (control, start);
            let [stepped, settled] = [false, true].map(|settles| {
                let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
                simulation.states_mut().store(0, &first).unwrap();
                if settles {
                    simulation.settle_rotors().unwrap();
                } else {
                    step(&mut simulation, 5000);
                }
                state(&simulation).rotors[0].speed
            });
            // The slowest way takes about 0.4 s for each factor of e, and there are 50 s.
            let case = format!("{command:?} {control} from {start}, {current_limit:?}");
            assert!((settled - stepped).abs() < 1e-6, "{case}: {settled}, not {stepped}");
            // Where the power coefficient is below zero.
            driven += u32::from(
                stepped > 0.0 && 20.0 / DIAMETER / stepped * std::f64::consts::TAU > 0.76,
            );
        }
    }
    assert!(driven >= 8, "{driven}");
}
