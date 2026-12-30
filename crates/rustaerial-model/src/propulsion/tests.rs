use rustaerial_math::{MINIMUM, Quat, Real, Vec3};

use super::*;
use crate::{
    ActuatorSpec, BatchState, BodySpec, Element, ModelBuilder, State, StateError, TargetSpec,
};

/// A clockwise rotor that replaces an actuator at a turned site, one with its own
/// place, a battery and a drag area.
pub(crate) fn add_parts(builder: &mut ModelBuilder) {
    let body = builder.bodies().next().map_or(BodyHandle::WORLD, |(body, _)| body);
    let site = MountSpec {
        body,
        position: Vec3::new(0.1, 0.2, 0.3),
        // z of the site points along y of the body.
        attitude: Quat::from_rotation_vector(Vec3::new(-std::f64::consts::FRAC_PI_2, 0.0, 0.0)),
    };
    let replaced = builder.add_actuator(ActuatorSpec {
        target: TargetSpec::Site { site, reference: None },
        gear: [0.0, 0.0, 2.0, 0.0, 0.0, 0.03],
        ..ActuatorSpec::default()
    });
    let alone = builder.add_actuator(ActuatorSpec::default());
    let battery = builder.add_battery(BatterySpec {
        name: "pack".into(),
        full_voltage: 16.8,
        empty_voltage: 12.8,
        capacity: 5400.0,
        resistance: 0.012,
    });
    let motor = Motor {
        speed_constant: 96.0,
        resistance: 0.12,
        no_load_current: 0.6,
        current_limit: Some(30.0),
    };
    let rotor = RotorSpec {
        name: "replacing".into(),
        actuator: replaced,
        place: None,
        spin: Spin::Clockwise,
        command: RotorCommand::Thrust,
        diameter: 0.24,
        inertia: 4e-5,
        thrust: CoefficientSpec::Constant(0.11),
        power: CoefficientSpec::Table(vec![[-0.1, 0.05], [0.1, 0.04], [0.8, 0.01]]),
        drive: RotorDrive::Motor { motor, battery },
    };
    builder.add_rotor(rotor.clone());
    builder.add_rotor(RotorSpec {
        name: "alone".into(),
        actuator: alone,
        place: Some(site),
        spin: Spin::Counterclockwise,
        command: RotorCommand::Speed,
        drive: RotorDrive::Lag(0.05),
        ..rotor
    });
    builder.add_drag(DragSpec { body, area: Vec3::new(1.0, 2.0, 3.0), coefficient: 0.5 });
}

fn builder() -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.add_body(BodyHandle::WORLD, BodySpec::default());
    add_parts(&mut builder);
    builder
}

#[test]
fn rotors_are_compiled_with_their_place_and_curves() {
    let model = builder().build::<f64>().unwrap();
    let [replacing, alone] = model.rotors() else { panic!("there are two rotors") };
    for rotor in [replacing, alone] {
        assert_eq!((rotor.body, rotor.position), (1, Vec3::new(0.1, 0.2, 0.3)));
        assert!((rotor.axis - Vec3::new(0.0, 1.0, 0.0)).norm() < MINIMUM);
        assert_eq!(rotor.power.len(), 3);
        assert_eq!(model.curve_points()[rotor.power.start].ratio, -0.1);
        assert_eq!(rotor.still_thrust, 0.11);
    }
    assert_eq!((replacing.spin, replacing.gear), (-1.0, 2.0));
    assert_eq!((alone.spin, alone.gear), (1.0, 1.0));
    assert!(model.actuators().iter().all(|actuator| actuator.commands_rotor));
    assert_eq!((model.rotor_name(1), model.rotor_named("replacing")), ("alone", Some(0)));
    assert_eq!((model.battery_name(0), model.battery_named("")), ("pack", None));
    assert_eq!(model.drags()[0].area, Vec3::new(0.5, 1.0, 1.5));
    let state = State::new(&model);
    assert_eq!((state.rotors[1].speed, state.rotors[1].effectiveness), (0.0, 1.0));
    assert_eq!(state.batteries[0].voltage, 16.8);
}

#[test]
fn coefficients_in_still_air_are_on_the_table() {
    let still = |points: &[[f64; 2]]| CoefficientSpec::Table(points.to_vec()).in_still_air();
    assert_eq!(still(&[]), None);
    assert_eq!(still(&[[0.0, 3.0], [1.0, 4.0]]), Some(3.0));
    assert_eq!(still(&[[0.2, 3.0], [1.0, 4.0]]), Some(3.0));
    assert_eq!(still(&[[-2.0, 3.0], [-1.0, 4.0]]), Some(4.0));
    assert_eq!(still(&[[-1.0, 3.0], [3.0, 5.0]]), Some(3.5));
    assert_eq!(CoefficientSpec::Constant(0.1).in_still_air(), Some(0.1));
}

#[test]
fn a_battery_loses_voltage_with_its_charge() {
    let model = builder().build::<f64>().unwrap();
    let battery = model.batteries()[0];
    for (used, left, voltage) in [
        (-5.0, 1.0, 16.8),
        (0.0, 1.0, 16.8),
        (2700.0, 0.5, 14.8),
        (5400.0, 0.0, 0.0),
        (9e9, 0.0, 0.0),
    ] {
        let state = BatteryState { charge_used: used, ..BatteryState::default() };
        assert!((battery.charge_left(&state) - left).abs() < 1e-15);
        assert!((battery.open_voltage(&state) - voltage).abs() < 1e-14);
    }
}

/// 1 A for an hour at 2 ms. A plain sum in 32 bit is off by several percent.
#[test]
fn charge_stays_accurate_in_32_bit() {
    let mut battery = BatteryState { charge_used: 5000.0_f32, ..BatteryState::default() };
    for _ in 0..1_800_000 {
        battery.take(0.002);
    }
    assert!((battery.charge_used - 8600.0).abs() < 0.001, "{}", battery.charge_used);
}

#[test]
fn one_rotor_or_battery_can_be_changed() {
    let model = builder().build::<f32>().unwrap();
    let mut batch = BatchState::new(&model, 10).unwrap();
    let mut copy = batch.copy_mut(4).unwrap();
    let rotor = RotorState { speed: 5.0, effectiveness: 0.5, steps_outside: 2.0 };
    copy.set_rotor(1, &rotor).unwrap();
    let battery = BatteryState { charge_used: 9.0, ..BatteryState::default() };
    copy.set_battery(0, &battery).unwrap();
    let missing = StateError::NoSuchRotor { rotor: 2, rotors: 2 };
    assert_eq!(copy.set_rotor(2, &rotor), Err(missing));
    let missing = StateError::NoSuchBattery { battery: usize::MAX, batteries: 1 };
    assert_eq!(copy.set_battery(usize::MAX, &battery), Err(missing));
    let copy = batch.copy(4).unwrap();
    assert_eq!((copy.rotor(1), copy.battery(0)), (Some(rotor), Some(battery)));
    assert_eq!((copy.rotor(0), copy.rotor(2)), (Some(RotorState::default()), None));
    assert_eq!(batch.copy(5).unwrap().rotor(1), Some(RotorState::default()));
}

fn problem<T: Real>(builder: &ModelBuilder) -> (Element, String) {
    let error = builder.build::<T>().unwrap_err();
    (error.element(), error.to_string())
}

#[test]
fn bad_rotors_are_named() {
    type Change = fn(&mut RotorSpec);
    fn motor(rotor: &mut RotorSpec) -> &mut Motor<f64> {
        match &mut rotor.drive {
            RotorDrive::Motor { motor, .. } => motor,
            RotorDrive::Lag(_) => panic!("it has a motor"),
        }
    }
    let table = |points: &[[f64; 2]]| CoefficientSpec::Table(points.to_vec());
    let changes: [(&str, Change); 21] = [
        ("same name", |r| r.name = "alone".into()),
        ("no such actuator", |r| r.actuator = 9),
        ("replaces this actuator already", |_| {}),
        ("acts on a site", |r| r.actuator = 1),
        ("the wrong way", |r| r.spin = Spin::Counterclockwise),
        ("without a target", |r| {
            let (position, attitude) = (Vec3::ZERO, Quat::IDENTITY);
            r.place = Some(MountSpec { body: BodyHandle::WORLD, position, attitude });
        }),
        ("no such body", |r| {
            let (position, attitude) = (Vec3::ZERO, Quat::IDENTITY);
            r.place = Some(MountSpec { body: BodyHandle(9), position, attitude });
        }),
        ("diameter", |r| r.diameter = 0.0),
        ("diameter", |r| r.diameter = f64::NAN),
        ("inertia", |r| r.inertia = -1.0),
        ("an inertia above zero", |r| r.inertia = 0.0),
        ("thrust coefficient in still air", |r| r.thrust = CoefficientSpec::Constant(0.0)),
        ("power coefficient in still air", |r| r.power = CoefficientSpec::Constant(-0.1)),
        ("time constant", |r| r.drive = RotorDrive::Lag(-1.0)),
        ("needs a motor", |r| {
            (r.command, r.drive) = (RotorCommand::Throttle, RotorDrive::Lag(1.0));
        }),
        ("speed constant", |r| motor(r).speed_constant = 0.0),
        ("resistance", |r| motor(r).resistance = f64::INFINITY),
        ("no-load current", |r| motor(r).no_load_current = -1.0),
        ("current limit", |r| motor(r).current_limit = Some(0.0)),
        ("no such battery", |r| {
            let motor = *motor(r);
            r.drive = RotorDrive::Motor { motor, battery: 1 };
        }),
        ("must be finite", |r| r.power = CoefficientSpec::Constant(f64::NAN)),
    ];
    for (text, change) in changes {
        let mut builder = builder();
        let mut spec = builder.rotors()[0].clone();
        spec.name = "third".into();
        if !text.contains("already") {
            // Not the first in the place of this actuator otherwise.
            let site = builder.actuators()[0].clone();
            spec.actuator = builder.add_actuator(site);
        }
        change(&mut spec);
        let number = builder.add_rotor(spec);
        let (element, message) = problem::<f64>(&builder);
        assert_eq!(element, Element::Rotor(number), "{message}");
        assert!(message.contains(text), "{text}: {message}");
    }
    for (points, text) in [
        (table(&[]), "no points"),
        (table(&[[0.0, 1.0], [0.0, 2.0]]), "must grow"),
        (table(&[[0.5, 1.0], [0.0, 2.0]]), "must grow"),
        (table(&[[0.0, 1.0], [f64::NAN, 2.0]]), "must be finite"),
    ] {
        let mut builder = builder();
        builder.rotors_mut()[1].power = points;
        let (element, message) = problem::<f64>(&builder);
        assert_eq!(element, Element::Rotor(1));
        assert!(message.contains(text), "{message}");
    }
    // What 64 bit can hold and 32 bit cannot.
    let mut builder = builder();
    builder.rotors_mut()[1].thrust = CoefficientSpec::Constant(1e-60);
    assert!(builder.build::<f64>().is_ok());
    assert_eq!(problem::<f32>(&builder).0, Element::Rotor(1));
}

#[test]
fn bad_batteries_and_drag_areas_are_named() {
    type Change = fn(&mut BatterySpec);
    let changes: [(&str, Change); 5] = [
        ("same name", |b| b.name = "pack".into()),
        ("capacity", |b| b.capacity = 0.0),
        ("voltages", |b| b.empty_voltage = 20.0),
        ("voltages", |b| b.empty_voltage = 0.0),
        ("resistance", |b| b.resistance = -1.0),
    ];
    for (text, change) in changes {
        let mut builder = builder();
        let mut spec = builder.batteries()[0].clone();
        spec.name = "second".into();
        change(&mut spec);
        builder.add_battery(spec);
        let (element, message) = problem::<f64>(&builder);
        assert_eq!(element, Element::Battery(1), "{message}");
        assert!(message.contains(text), "{message}");
    }
    let area = Vec3::splat(1.0);
    for (text, spec) in [
        ("no such body", DragSpec { body: BodyHandle(7), area, coefficient: 1.0 }),
        ("not negative", DragSpec { body: BodyHandle(1), area: -area, coefficient: 1.0 }),
        ("finite", DragSpec { body: BodyHandle(1), area, coefficient: f64::NAN }),
    ] {
        let mut builder = builder();
        builder.add_drag(spec);
        let (element, message) = problem::<f64>(&builder);
        assert_eq!(element, Element::Drag(1), "{message}");
        assert!(message.contains(text), "{message}");
    }
    let mut builder = builder();
    builder.options.air_density = -1.0;
    assert_eq!(problem::<f64>(&builder).0, Element::Options);
}
