//! Propellers, motors and batteries alone. The expected values are the formulas of
//! the documentation, written out for each case. `rustaerial-sim` tests them in
//! motion.

use rustaerial_math::{Random, Real, SpatialMotion, Vec3};
use rustaerial_model::{
    ActuatorSpec, BatterySpec, BatteryVariation, BodyHandle, BodyMotion, BodySpec, CoefficientSpec,
    DragSpec, ForceStage, Forces, JointKind, JointSpec, MassProperties, Model, ModelBuilder, Motor,
    MountSpec, RotorCommand, RotorDrive, RotorSpec, RotorVariation, RotorsMut, Spin, StageInput,
    State, Variation,
};

use crate::{AreaDrag, Propulsion, propeller_load};

const TURN: f64 = std::f64::consts::TAU;

#[track_caller]
fn close(ours: f64, expected: f64, relative: f64) {
    assert!((ours - expected).abs() <= relative * expected.abs(), "{ours} instead of {expected}");
}

fn motor() -> Motor<f64> {
    Motor { speed_constant: 96.0, resistance: 0.12, no_load_current: 0.6, current_limit: None }
}

/// A free body with one tilted rotor away from its centre.
pub(crate) fn builder(command: RotorCommand) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    let body = builder.add_body(
        BodyHandle::WORLD,
        BodySpec {
            mass: MassProperties {
                mass: 1.2,
                center: Vec3::new(0.02, -0.01, 0.03),
                principal: Vec3::new(0.01, 0.012, 0.02),
                ..MassProperties::default()
            },
            joints: vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }],
            ..BodySpec::default()
        },
    );
    let actuator = builder.add_actuator(ActuatorSpec::default());
    let battery = builder.add_battery(BatterySpec {
        name: "pack".into(),
        full_voltage: 16.8,
        empty_voltage: 12.8,
        capacity: 5400.0,
        resistance: 0.02,
    });
    builder.add_rotor(RotorSpec {
        name: "rotor".into(),
        actuator,
        place: Some(MountSpec {
            body,
            position: Vec3::new(0.15, 0.1, 0.02),
            attitude: rustaerial_math::Quat::new(0.9, 0.2, -0.1, 0.0),
        }),
        spin: Spin::Clockwise,
        command,
        diameter: 0.24,
        inertia: 4e-5,
        thrust: CoefficientSpec::Table(vec![[0.0, 0.11], [0.4, 0.08], [0.9, -0.02]]),
        power: CoefficientSpec::Table(vec![[0.0, 0.045], [0.3, 0.048], [0.9, 0.01]]),
        drive: RotorDrive::Motor { motor: motor(), battery },
    });
    builder.add_drag(DragSpec { body, area: Vec3::new(0.012, 0.02, 0.035), coefficient: 1.1 });
    builder
}

/// Thrust and power at an advance ratio, for a speed of 100 turns per second.
fn at_ratio<T: Real>(model: &Model<T>, ratio: f64) -> (f64, f64, f64, bool) {
    let rotor = &model.rotors()[0];
    let airspeed = ratio * 100.0 * 0.24;
    let load = propeller_load(model, rotor, T::from_f64(100.0 * TURN), T::from_f64(airspeed));
    let [thrust, power, ratio] = [load.thrust, load.power, load.advance_ratio].map(T::to_f64);
    (thrust, power, ratio, load.is_outside)
}

fn tables_hold_at_every_point<T: Real>() {
    let model: Model<T> = builder(RotorCommand::Speed).build().unwrap();
    // density n^2 D^4 and density n^3 D^5
    let thrust = 1.225 * 100.0_f64.powi(2) * 0.24_f64.powi(4);
    let power = 1.225 * 100.0_f64.powi(3) * 0.24_f64.powi(5);
    for (ratio, ct, cp, is_outside) in [
        (0.0, 0.11, 0.045, false),
        (0.2, 0.095, 0.045 + 0.003 * 2.0 / 3.0, false),
        (0.4, 0.08, 0.048 - 0.038 / 6.0, false),
        (0.65, 0.03, 0.048 - 0.038 * 0.35 / 0.6, false),
        // Beyond the last point, and with air from behind.
        (1.5, -0.02, 0.01, true),
        (-0.5, 0.11, 0.045, true),
    ] {
        let (ours_thrust, ours_power, ours_ratio, outside) = at_ratio(&model, ratio);
        let rounding = 100.0 * T::EPSILON.to_f64();
        close(ours_thrust, ct * thrust, rounding);
        close(ours_power, cp * power, rounding);
        assert!((ours_ratio - ratio).abs() < rounding);
        assert_eq!(outside, is_outside, "{ratio}");
    }
}

#[test]
fn tables_hold_at_every_point_in_both_precisions() {
    tables_hold_at_every_point::<f64>();
    tables_hold_at_every_point::<f32>();
}

#[test]
fn a_standing_rotor_or_missing_air_gives_no_load() {
    let mut builder = builder(RotorCommand::Speed);
    let model = builder.build::<f64>().unwrap();
    for (speed, airspeed) in [(0.0, 0.0), (0.0, 20.0), (0.0, -20.0), (-300.0, 5.0)] {
        let load = propeller_load(&model, &model.rotors()[0], speed, airspeed);
        assert_eq!((load.thrust, load.torque, load.power), (0.0, 0.0, 0.0));
        assert!(!load.is_outside);
    }
    builder.options.air_density = 0.0;
    let model = builder.build::<f64>().unwrap();
    let load = propeller_load(&model, &model.rotors()[0], 500.0, 5.0);
    assert_eq!((load.thrust, load.torque, load.power), (0.0, 0.0, 0.0));
}

/// One step of the rotor alone, with its body moving. Returns the speed, voltage and
/// current.
fn advance<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    motion: &BodyMotion<T>,
    step: f64,
) -> (f64, f64, f64) {
    let bodies = [BodyMotion::default(), *motion];
    let input = StageInput { model, state, bodies: &bodies, rotor_accelerations: &[T::ZERO] };
    let (mut rotors, mut batteries) = (state.rotors.clone(), state.batteries.clone());
    let mut next = RotorsMut { rotors: &mut rotors, batteries: &mut batteries };
    let stage = Propulsion::new(model).unwrap();
    stage.advance_rotors(&input, T::from_f64(step), &state.controls, &mut next);
    (rotors[0].speed.to_f64(), batteries[0].voltage.to_f64(), batteries[0].current.to_f64())
}

/// Half of the tables are those of a propeller. The others are random and jump up and
/// down. In half of those, the air can also drive the rotor.
fn power_table(case: i32, mut next: impl FnMut(f64, f64) -> f64) -> Vec<[f64; 2]> {
    if case % 4 < 2 {
        return vec![[0.0, 0.045], [0.3, 0.048], [0.9, 0.01]];
    }
    let least = if case % 8 > 3 { -0.04 } else { 0.0 };
    // The value in still air must not be negative.
    let mut power = vec![[-0.3, next(least, 0.05)], [0.0, next(0.0, 0.05)]];
    for ratio in [0.1, 0.4, 0.5, 0.9] {
        power.push([ratio + next(0.0, 0.09), next(least, 0.05)]);
    }
    power
}

/// Every step must solve the equations of motor and battery, which are written here
/// once more: for weak and strong batteries, any step, command, airspeed and limit.
fn steps_solve_the_equations<T: Real>() {
    let mut random = Random::new(3, 0, 0, 0);
    let mut next = |lower: f64, upper: f64| lower + (upper - lower) * random.uniform::<f64>();
    let (mut limited, mut full, mut reached, mut coasted) = (0, 0, 0, 0);
    for case in 0..20_000 {
        let by_speed = case % 2 == 0;
        let command = if by_speed { RotorCommand::Speed } else { RotorCommand::Throttle };
        let mut builder = ModelBuilder::new();
        builder.add_body(BodyHandle::WORLD, BodySpec::default());
        builder.add_actuator(ActuatorSpec::default());
        let resistance = 10.0_f64.powf(next(-3.0, 0.0));
        builder.add_battery(BatterySpec {
            name: String::new(),
            full_voltage: 16.0,
            empty_voltage: 16.0,
            capacity: 5000.0,
            resistance,
        });
        let limit = next(5.0, 60.0);
        let power = power_table(case, &mut next);
        let inertia = 10.0_f64.powf(next(-7.0, -4.0));
        builder.add_rotor(RotorSpec {
            name: String::new(),
            actuator: 0,
            place: Some(MountSpec {
                body: BodyHandle::WORLD,
                position: Vec3::ZERO,
                attitude: rustaerial_math::Quat::IDENTITY,
            }),
            spin: Spin::Clockwise,
            command,
            diameter: 0.24,
            inertia,
            thrust: CoefficientSpec::Constant(0.1),
            power: CoefficientSpec::Table(power),
            drive: RotorDrive::Motor {
                motor: Motor { current_limit: Some(limit), ..motor() },
                battery: 0,
            },
        });
        let airspeed = next(-10.0, 20.0);
        builder.options.wind = Vec3::new(0.0, 0.0, -airspeed);
        let model = builder.build::<T>().unwrap();
        let mut state = State::new(&model);
        let start = next(0.0, 1200.0);
        let wanted = if by_speed { next(1.0, 1500.0) } else { next(0.0, 1.0) };
        state.rotors[0].speed = T::from_f64(start);
        state.controls[0] = T::from_f64(wanted);
        let step = 10.0_f64.powf(next(-4.0, -1.0));
        let (speed, voltage, current) = advance(&model, &state, &BodyMotion::default(), step);
        assert!(speed >= 0.0 && voltage > 0.0 && voltage <= 16.0 && current >= 0.0);
        // The speeds belong to the voltage before its last correction, which is at most
        // this large.
        let correction = T::EPSILON.sqrt().to_f64() * 16.0;
        let slack = correction * (1.0 + resistance / 0.12);
        assert!((voltage + resistance * current - 16.0).abs() <= slack, "{case}");
        // The voltage of the step before is only where the search begins. Power that
        // jumps up and down with the speed can balance at two voltages, though.
        if case % 4 < 2 {
            state.batteries[0].voltage = T::from_f64(next(0.0, 16.0));
            let again = advance(&model, &state, &BodyMotion::default(), step);
            assert!((again.1 - voltage).abs() <= 2.0 * correction, "{case}: {again:?}");
            assert!((again.0 - speed).abs() <= 2.0 * 96.0 * correction, "{case}: {again:?}");
        }
        // At rest, friction holds the rotor with less than its largest torque.
        if speed == 0.0 {
            continue;
        }
        let of = |value: f64| T::from_f64(value);
        let load = propeller_load(&model, &model.rotors()[0], of(speed), of(airspeed));
        let emf = 1.0 / 96.0;
        let torque = inertia * (speed - start) / step + load.torque.to_f64();
        let amps = torque / emf + 0.6;
        // Differences of large numbers: the speeds at both ends of a short step.
        let largest = (inertia * speed.max(start) / step + load.torque.to_f64().abs()) / emf;
        let rounding = 20.0 * T::EPSILON.to_f64() * (largest + 200.0);
        let error = rounding + 2.0 * correction / 0.12;
        if current == 0.0 {
            coasted += 1;
            assert!(amps.abs() < error, "{case}: {amps}");
            let least = if by_speed { wanted } else { wanted * 16.0 * 96.0 };
            assert!(speed > least - error, "{case}: {speed} {least}");
            continue;
        }
        assert!(amps > -error && amps < limit + error, "{case}: {amps}");
        let motor_voltage = 0.12 * amps + emf * speed;
        let (ours, expected) = (voltage * current, amps * motor_voltage);
        // The power is a product of the current and at most 16 V, some of which grow
        // with the current.
        let limit_of_power = error * (16.0 + 2.0 * 0.12 * limit) + 2.0 * correction * current;
        assert!((ours - expected).abs() < limit_of_power, "{case}: {ours} {expected}");
        let most = if by_speed { voltage } else { voltage * wanted };
        assert!(motor_voltage < most + error, "{case}");
        if (amps - limit).abs() < error {
            limited += 1;
        } else if by_speed && (speed - wanted).abs() <= 4.0 * T::EPSILON.to_f64() * wanted {
            reached += 1;
        } else {
            // Nothing else may hold the rotor back.
            full += 1;
            assert!((motor_voltage - most).abs() < error, "{case}: {motor_voltage} {most}");
        }
    }
    // Every way in which a step can end was seen.
    assert!([limited, full, reached, coasted].iter().all(|&count| count > 100));
}

#[test]
fn every_step_solves_the_equations_of_motor_and_battery() {
    steps_solve_the_equations::<f64>();
}

#[test]
fn every_step_solves_the_equations_of_motor_and_battery_in_32_bit() {
    steps_solve_the_equations::<f32>();
}

/// The implicit integrator needs the derivatives of the forces: they are compared
/// with central differences.
#[test]
fn damping_is_the_derivative_of_the_force() {
    let model = builder(RotorCommand::Speed).build::<f64>().unwrap();
    let mut state = State::new(&model);
    state.rotors[0].speed = 600.0;
    let force = |stage: &dyn ForceStage<f64>, velocity: SpatialMotion<f64>, damping: bool| {
        let bodies = [BodyMotion::default(), BodyMotion { velocity, ..BodyMotion::default() }];
        let input = StageInput {
            model: &model,
            state: &state,
            bodies: &bodies,
            rotor_accelerations: &[0.0],
        };
        let mut forces = Forces::new(&model);
        forces.reset(damping);
        stage.apply(&input, &mut forces);
        forces.bodies()[1]
    };
    let velocity = SpatialMotion::new(Vec3::new(0.5, -1.5, 0.8), Vec3::new(3.0, -4.0, 6.0));
    let rotors = Propulsion::new(&model).unwrap();
    let drag = AreaDrag::new(&model).unwrap();
    for (stage, is_rotor) in [(&rotors as &dyn ForceStage<f64>, true), (&drag, false)] {
        let load = force(stage, velocity, true);
        assert_eq!(load.force, force(stage, velocity, false).force);
        for axis in 0..6 {
            let mut change = [0.0; 6];
            change[axis] = 1e-5;
            let [a, b, c, d, e, f] = change;
            let change = SpatialMotion::new(Vec3::new(a, b, c), Vec3::new(d, e, f));
            let ahead = force(stage, velocity + change, false).force;
            let behind = force(stage, velocity - change, false).force;
            let slope = (ahead - behind) * (0.5 / 1e-5);
            let ours = load.damping * change * (1.0 / 1e-5);
            // The torque of the air is left out on purpose for rotors.
            let limit = if is_rotor { 2e-3 } else { 1e-8 };
            assert!((slope.linear + ours.linear).norm() < 1e-8, "{axis}: {slope:?} {ours:?}");
            assert!((slope.angular + ours.angular).norm() < limit, "{axis}: {slope:?} {ours:?}");
        }
    }
}

/// A copy with factors is the same as a model that was written with other numbers. Only what a
/// commanded thrust means stays that of the model, so this commands a speed and a throttle.
#[test]
fn a_varied_copy_flies_like_another_model() {
    let factors = RotorVariation { thrust: 0.9, torque: 1.2, speed_constant: 1.1, resistance: 0.8 };
    let pack = BatteryVariation { voltage: 0.95, capacity: 0.7, resistance: 1.5 };
    let (density, area, wind) = (0.85, 1.3, Vec3::new(2.0, -1.0, 0.5));
    for (command, control) in [(RotorCommand::Speed, 700.0), (RotorCommand::Throttle, 0.6)] {
        let varied = builder(command);
        let mut written = varied.clone();
        written.options.wind = wind;
        written.options.air_density *= density;
        let scaled = |table: &CoefficientSpec, factor: f64| match table {
            CoefficientSpec::Table(points) => {
                CoefficientSpec::Table(points.iter().map(|[x, y]| [*x, y * factor]).collect())
            }
            CoefficientSpec::Constant(value) => CoefficientSpec::Constant(value * factor),
        };
        for rotor in written.rotors_mut() {
            rotor.thrust = scaled(&rotor.thrust, factors.thrust);
            rotor.power = scaled(&rotor.power, factors.torque);
            let RotorDrive::Motor { motor, .. } = &mut rotor.drive else { unreachable!() };
            motor.speed_constant *= factors.speed_constant;
            motor.resistance *= factors.resistance;
        }
        for battery in written.batteries_mut() {
            battery.full_voltage *= pack.voltage;
            battery.empty_voltage *= pack.voltage;
            battery.capacity *= pack.capacity;
            battery.resistance *= pack.resistance;
        }
        let (varied, written) = (varied.build::<f64>().unwrap(), written.build::<f64>().unwrap());
        let mut state = State::new(&varied);
        state.controls[0] = control;
        state.rotors[0].speed = 500.0;
        state.batteries[0].charge_used = 1500.0;
        let plain = state.clone();
        state.variation = Variation {
            wind,
            density,
            rotors: vec![factors],
            batteries: vec![pack],
            drags: vec![area],
            sensor_delays: Vec::new(),
        };
        let velocity = SpatialMotion::new(Vec3::new(0.5, -1.5, 0.8), Vec3::new(3.0, -4.0, 6.0));
        let motion = BodyMotion { velocity, ..BodyMotion::default() };
        let ours = advance(&varied, &state, &motion, 0.002);
        let expected = advance(&written, &plain, &motion, 0.002);
        close(ours.0, expected.0, 1e-12);
        close(ours.1, expected.1, 1e-12);
        close(ours.2, expected.2, 1e-9);
        // It is not what the model alone would do.
        assert!((ours.0 - advance(&varied, &plain, &motion, 0.002).0).abs() > 0.1);

        let bodies = [BodyMotion::default(), motion];
        let force = |stage: &dyn ForceStage<f64>, model: &Model<f64>, state: &State<f64>| {
            let input = StageInput { model, state, bodies: &bodies, rotor_accelerations: &[0.0] };
            let mut forces = Forces::new(model);
            forces.reset(false);
            stage.apply(&input, &mut forces);
            forces.bodies()[1].force
        };
        let ours = force(&Propulsion::new(&varied).unwrap(), &varied, &state);
        let expected = force(&Propulsion::new(&written).unwrap(), &written, &plain);
        assert!((ours.linear - expected.linear).norm() < 1e-12 * expected.linear.norm());
        assert!((ours.angular - expected.angular).norm() < 1e-12 * expected.angular.norm());
        // Drag grows with the area.
        let ours = force(&AreaDrag::new(&varied).unwrap(), &varied, &state);
        let expected = force(&AreaDrag::new(&written).unwrap(), &written, &plain).linear * area;
        assert!((ours.linear - expected).norm() < 1e-12 * expected.norm());
    }
}

/// Whoever commands a thrust gets it only from a rotor like that of the model.
#[test]
fn a_commanded_thrust_counts_for_the_rotor_of_the_model() {
    let model = builder(RotorCommand::Thrust).build::<f64>().unwrap();
    let mut state = State::new(&model);
    state.controls[0] = 3.0;
    let still = BodyMotion::default();
    let mut speed_after = |factor: f64| {
        state.variation.rotors[0].thrust = factor;
        state.rotors[0].speed = 0.0;
        for _ in 0..500 {
            state.rotors[0].speed = advance(&model, &state, &still, 0.002).0;
        }
        state.rotors[0].speed
    };
    let speed = speed_after(1.0);
    close(propeller_load(&model, &model.rotors()[0], speed, 0.0).thrust, 3.0, 1e-9);
    close(speed_after(0.8), speed, 1e-9);
}
