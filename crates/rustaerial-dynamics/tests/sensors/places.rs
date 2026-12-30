//! What accelerometers and gyroscopes measure, wherever they are.

use rustaerial_dynamics::measure;
use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, Integrator, JointKind, JointSpec, Limit, MassProperties, ModelBuilder,
    MountSpec, Range, SensorKind, ShapeSpec, Solid, Stages,
};

use crate::{Copy, numbers, origin, sensor, stored, wheel};

fn heavy() -> MassProperties<f64> {
    MassProperties {
        mass: 1.2,
        center: Vec3::new(0.02, -0.01, 0.03),
        principal: Vec3::new(0.01, 0.02, 0.025),
        attitude: Quat::IDENTITY,
    }
}

fn small() -> MassProperties<f64> {
    MassProperties {
        mass: 0.3,
        center: Vec3::new(0.05, 0.0, -0.02),
        principal: Vec3::new(0.002, 0.003, 0.004),
        attitude: Quat::IDENTITY,
    }
}

fn joint(kind: JointKind, axis: [f64; 3], anchor: [f64; 3], damping: f64) -> JointSpec {
    JointSpec {
        kind,
        axis: Vec3::from_array(axis),
        anchor: Vec3::from_array(anchor),
        damping,
        ..JointSpec::default()
    }
}

/// The models of `sensors.py`: what they are made of, and the velocities and forces.
fn model(name: &str) -> (ModelBuilder, Vec<f64>, Vec<f64>) {
    let mut builder = ModelBuilder::new();
    let free = |damping| joint(JointKind::Free, [0.0, 0.0, 1.0], [0.0; 3], damping);
    let mut add = |parent, position, attitude: [f64; 4], mass, joints| {
        let position = Vec3::from_array(position);
        let attitude = Quat::from_array(attitude);
        builder
            .add_body(parent, BodySpec { position, attitude, mass, joints, ..Default::default() })
    };
    let (world, straight) = (BodyHandle::WORLD, [1.0, 0.0, 0.0, 0.0]);
    let (bodies, velocities, forces) = match name {
        "free" => {
            let body = add(world, [0.0, 0.0, 1.0], straight, heavy(), vec![free(0.3)]);
            let forces = vec![1.0, 2.0, 15.0, 0.1, -0.2, 0.3];
            (vec![body], vec![0.5, -1.0, 2.0, 3.0, -4.0, 5.0], forces)
        }
        "tree" => {
            let a = add(world, [0.0, 0.0, 1.0], straight, heavy(), vec![free(0.0)]);
            let hinge = joint(JointKind::Hinge, [0.0, 1.0, 0.0], [0.0, 0.0, 0.05], 0.05);
            let slide = joint(JointKind::Slide, [1.0, 0.0, 0.0], [0.0; 3], 2.0);
            let b = add(a, [0.3, 0.0, 0.1], [0.8, 0.6, 0.0, 0.0], small(), vec![hinge, slide]);
            let ball = joint(JointKind::Ball, [0.0, 0.0, 1.0], [0.0, -0.1, 0.0], 0.02);
            let c = add(b, [0.0, 0.2, 0.0], straight, small(), vec![ball]);
            let d = add(a, [0.0, 0.0, 0.3], straight, small(), vec![]);
            let velocities = vec![0.5, -1.0, 2.0, 3.0, -4.0, 5.0, 6.0, 0.7, -2.0, 1.0, 3.0];
            let forces = vec![1.0, 2.0, 15.0, 0.1, -0.2, 0.3, 0.2, 1.0, 0.01, 0.02, -0.03];
            (vec![world, a, b, c, d], velocities, forces)
        }
        "limit" => {
            let mut hinge = joint(JointKind::Hinge, [0.0, 1.0, 0.0], [0.0; 3], 0.2);
            hinge.limit = Some(Limit::new(Range { lower: -0.2, upper: 0.3 }));
            (vec![add(world, [0.0; 3], straight, heavy(), vec![hinge])], vec![2.0], vec![3.0])
        }
        _ => {
            let body = add(world, [0.0, 0.0, 0.099], straight, heavy(), vec![free(0.0)]);
            let _ = builder.add_shape(ShapeSpec::default());
            let solid = Solid::Sphere { radius: 0.1 };
            let _ = builder.add_shape(ShapeSpec { body, solid, ..ShapeSpec::default() });
            (vec![body], vec![1.0, 0.5, 0.0, 1.0, 2.0, 3.0], vec![0.0; 6])
        }
    };
    for body in bodies {
        let position = Vec3::new(0.1, -0.05, 0.2);
        let site = MountSpec { body, position, attitude: Quat::new(0.5, 0.1, -0.7, 0.3) };
        for kind in [SensorKind::Accelerometer, SensorKind::Gyroscope] {
            builder.add_sensor(sensor(kind, site));
        }
    }
    (builder, velocities, forces)
}

/// The largest difference to MuJoCo, relative to numbers above one.
fn difference<T: Real>(steps: usize) -> f64 {
    let stored = stored();
    let mut largest = 0.0;
    for case in stored["places"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let (mut builder, velocities, forces) = model(name);
        builder.options.integrator = match case["integrator"].as_str().unwrap() {
            "Euler" => Integrator::Euler,
            "RK4" => Integrator::RungeKutta4,
            _ => Integrator::ImplicitFast,
        };
        let mut copy = Copy::<T>::new(&builder);
        copy.state.velocities = velocities.into_iter().map(T::from_f64).collect();
        copy.state.joint_forces = forces.into_iter().map(T::from_f64).collect();
        if name == "limit" {
            copy.state.positions[0] = T::from_f64(0.35);
        }
        for row in &case["rows"].as_array().unwrap()[..steps] {
            // What is true before a step is what the sensors show after it.
            let Copy { model, state, workspace } = &mut copy;
            let truth = measure(model, &Stages::new(), state, workspace).unwrap().to_vec();
            let found = copy.step();
            assert_eq!(found.len(), numbers(row).len());
            for ((found, truth), expected) in found.iter().zip(truth).zip(numbers(row)) {
                let scale = expected.abs().max(1.0);
                largest = f64::max(largest, (found.to_f64() - expected).abs() / scale);
                assert!((*found - truth).to_f64().abs() / scale < 1e3 * T::EPSILON.to_f64());
            }
        }
    }
    largest
}

#[test]
fn readings_are_those_of_mujoco() {
    let error = difference::<f64>(5);
    assert!(error < 1e-9, "{error:e}");
    // In 32 bit the start is enough: afterwards the motion itself differs.
    let error = difference::<f32>(1);
    assert!(error < 1e-4, "{error:e}");
}

#[test]
fn at_rest_an_accelerometer_shows_gravity_upwards() {
    let mut builder = ModelBuilder::new();
    let ground = MountSpec { attitude: Quat::IDENTITY, ..origin(BodyHandle::WORLD) };
    builder.add_sensor(sensor(SensorKind::Accelerometer, ground));
    let mut copy = Copy::<f64>::new(&builder);
    assert_eq!(copy.step(), [0.0, 0.0, 9.81]);
}

#[test]
fn away_from_the_axis_an_accelerometer_feels_the_turn() {
    let (mut builder, body) = wheel(0.0, 0.002);
    let site = MountSpec { position: Vec3::new(0.1, 0.0, 0.0), ..origin(body) };
    builder.add_sensor(sensor(SensorKind::Accelerometer, site));
    let mut copy = Copy::<f64>::new(&builder);
    copy.state.velocities[0] = 7.0;
    for _ in 0..100 {
        let found = copy.step();
        // The square of the rate times the distance, inwards.
        assert!((found[0] + 4.9).abs() < 1e-9 && found[1].abs() < 1e-9, "{found:?}");
    }
}
