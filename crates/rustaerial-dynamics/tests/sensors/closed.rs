//! Sensors that MuJoCo does not have, and cases whose result is known without a program.

use rustaerial_dynamics::{Workspace, step};
use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, ContactFields, ContactReading, ContactReduction, ForceStage, Forces,
    JointKind, JointSpec, MassProperties, ModelBuilder, MountSpec, Range, SensorErrors, SensorKind,
    SensorObjectSpec, SensorSpec, SensorTargetSpec, ShapeSpec, Solid, StageInput, StageKind,
    Stages, State,
};

use crate::{Copy, origin, sensor};

/// A free body, whose centre of mass is not at its origin.
fn vehicle(height: f64) -> (ModelBuilder, BodyHandle) {
    let mut builder = ModelBuilder::new();
    let mass = MassProperties {
        mass: 1.2,
        center: Vec3::new(0.01, -0.02, 0.01),
        principal: Vec3::new(0.01, 0.02, 0.025),
        ..MassProperties::default()
    };
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    let position = Vec3::new(0.0, 0.0, height);
    let body = BodySpec { position, mass, joints, ..BodySpec::default() };
    let body = builder.add_body(BodyHandle::WORLD, body);
    (builder, body)
}

/// With its z axis down, its x axis along that of the body.
fn downwards(body: BodyHandle) -> MountSpec {
    MountSpec { attitude: Quat::new(0.0, 1.0, 0.0, 0.0), ..origin(body) }
}

fn assert_close(found: &[f64], expected: &[f64], limit: f64) {
    assert_eq!(found.len(), expected.len());
    let is_close = found.iter().zip(expected).all(|(a, b)| (a - b).abs() <= limit);
    assert!(is_close, "{found:?} instead of {expected:?}");
}

#[test]
fn a_drone_at_rest_on_the_floor_feels_gravity_upwards() {
    let (mut builder, body) = vehicle(0.05);
    // Otherwise it stands a little tilted on the soft floor.
    builder.body_mut(body).unwrap().mass.center = Vec3::new(0.0, 0.0, 0.01);
    builder.add_shape(ShapeSpec::default());
    let solid = Solid::Box { half_lengths: Vec3::new(0.15, 0.1, 0.05) };
    builder.add_shape(ShapeSpec { body, solid, ..ShapeSpec::default() });
    // In a corner, where every turn would show.
    let site = MountSpec { position: Vec3::new(0.1, -0.08, 0.04), ..origin(body) };
    builder.add_sensor(sensor(SensorKind::Accelerometer, site));
    let mut copy = Copy::<f64>::new(&builder);
    for _ in 0..2000 {
        copy.step();
    }
    assert_close(copy.step(), &[0.0, 0.0, 9.81], 1e-6);
    let mut copy = Copy::<f32>::new(&builder);
    for _ in 0..2000 {
        copy.step();
    }
    let found: Vec<f64> = copy.step().iter().map(|value| value.to_f64()).collect();
    assert_close(&found, &[0.0, 0.0, 9.81], 2e-2);
}

#[test]
fn a_vehicle_knows_its_place_and_its_speed_through_the_air() {
    let (mut builder, body) = vehicle(3.0);
    builder.options.wind = Vec3::new(4.0, -2.0, 0.0);
    let site = MountSpec { position: Vec3::new(0.5, 0.0, 0.0), ..origin(body) };
    for kind in [SensorKind::Airspeed, SensorKind::GpsPosition, SensorKind::GpsVelocity] {
        builder.add_sensor(sensor(kind, site));
    }
    let mut copy = Copy::<f64>::new(&builder);
    // The nose points along y, and the vehicle turns to the left with 2 rad/s.
    let half = std::f64::consts::FRAC_1_SQRT_2;
    copy.state.positions = vec![10.0, 20.0, 3.0, half, 0.0, 0.0, half];
    copy.state.velocities = vec![1.0, 7.0, 0.5, 0.0, 0.0, 2.0];
    // At the site the turn adds 2 * 0.5 towards -x. Through the air it is 7 + 2 along y.
    let expected = [9.0, 10.0, 20.5, 3.0, 0.0, 7.0, 0.5];
    assert_close(copy.step(), &expected, 1e-12);
    // Wind from behind, faster than the vehicle.
    copy.state.positions = vec![10.0, 20.0, 3.0, half, 0.0, 0.0, half];
    copy.state.velocities = vec![0.0, -3.0, 0.0, 0.0, 0.0, 0.0];
    assert!((copy.step()[0] + 1.0).abs() < 1e-12);
}

#[test]
fn the_ground_moves_past_an_optical_flow_sensor() {
    let (mut builder, body) = vehicle(2.0);
    builder.add_shape(ShapeSpec::default());
    builder.add_sensor(sensor(SensorKind::OpticalFlow, downwards(body)));
    let mut copy = Copy::<f64>::new(&builder);
    let mut flow = |velocities: [f64; 6]| {
        copy.state = State::new(&copy.model);
        copy.state.velocities = velocities.to_vec();
        copy.step().to_vec()
    };
    // The ground goes back at the speed over the height. The y axis of the sensor points to
    // the right.
    assert_close(&flow([3.0, 0.5, 0.0, 0.0, 0.0, 0.0]), &[-1.5, 0.25], 1e-12);
    // Without motion it is the rate itself: with the nose going down, the ground goes ahead.
    assert_close(&flow([0.0, 0.0, 0.0, 0.0, 0.7, 0.0]), &[0.7, 0.0], 1e-12);
    // Neither a climb nor a turn about the line of sight moves its middle.
    assert_close(&flow([0.0, 0.0, 5.0, 0.0, 0.0, 4.0]), &[0.0, 0.0], 1e-12);
    // On the ground there is nothing to see.
    copy.state.positions[2] = 0.0005;
    assert_eq!(copy.step(), [0.0, 0.0]);
}

/// Whatever the errors are, minus one says that nothing is in sight.
#[test]
fn errors_leave_a_range_finder_without_a_hit_alone() {
    let (mut builder, body) = vehicle(2.0);
    builder.add_shape(ShapeSpec::default());
    let errors = SensorErrors {
        scale: Vec3::splat(1.5),
        bias: Vec3::splat(0.25),
        noise: Vec3::splat(1e-9),
        range: Some(Range { lower: 0.1, upper: 3.0 }),
        ..SensorErrors::default()
    };
    for site in [downwards(body), origin(body)] {
        builder.add_sensor(SensorSpec { errors, ..sensor(SensorKind::RangeFinder, site) });
    }
    builder.add_sensor(sensor(SensorKind::OpticalFlow, origin(body)));
    let mut copy = Copy::<f64>::new(&builder);
    copy.state.positions[2] = 1.0;
    let found = copy.step().to_vec();
    assert_close(&found, &[1.75, -1.0, 0.0, 0.0], 1e-7);
    assert_eq!(found[1], -1.0);
    copy.state.positions[2] = 2.9;
    assert_eq!(copy.step()[..2], [3.0, -1.0]);
}

#[test]
fn a_contact_tells_how_fast_a_ball_slides() {
    let (mut builder, body) = vehicle(0.099);
    let floor = builder.add_shape(ShapeSpec::default());
    let solid = Solid::Sphere { radius: 0.1 };
    let ball = builder.add_shape(ShapeSpec { body, solid, ..ShapeSpec::default() });
    let reading = ContactReading {
        fields: ContactFields {
            found: true,
            velocity: true,
            angular_velocity: true,
            ..ContactFields::default()
        },
        count: 1,
        reduction: ContactReduction::Nearest,
    };
    for [first, second] in [[floor, ball], [ball, floor]] {
        let [first, second] = [first, second].map(SensorObjectSpec::Shape);
        let target = SensorTargetSpec::Contact { first, second };
        let kind = SensorKind::Contact(reading);
        builder.add_sensor(SensorSpec { target, ..sensor(kind, origin(body)) });
    }
    let mut copy = Copy::<f64>::new(&builder);
    copy.state.velocities = vec![1.0, 0.5, 0.0, 1.0, 2.0, 3.0];
    // The point is 0.0995 under the middle of the ball. The normal is z, and the tangents
    // are y and -x.
    let expected = [1.0, 0.0, 0.5995, -0.801, 3.0, 2.0, -1.0];
    let turned = [1.0, 0.0, 0.5995, 0.801, 3.0, 2.0, 1.0];
    assert_close(copy.step(), &[expected, turned].concat(), 1e-12);
}

/// Pulls a body up.
struct Lift;

impl<T: Real> ForceStage<T> for Lift {
    fn apply(&self, _: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let force = Vec3::new(T::ZERO, T::ZERO, T::from_f64(5.0));
        forces.bodies_mut()[1].add_force(force, Vec3::new(T::ONE, T::ZERO, T::ZERO));
    }
}

/// An arm that holds a motor carries its weight less its thrust.
#[test]
fn a_load_cell_shows_what_the_mount_carries() {
    let mut builder = ModelBuilder::new();
    let mass = MassProperties {
        mass: 0.5,
        center: Vec3::new(0.2, 0.0, 0.0),
        principal: Vec3::splat(0.01),
        ..MassProperties::default()
    };
    let body = builder.add_body(BodyHandle::WORLD, BodySpec { mass, ..BodySpec::default() });
    for kind in [SensorKind::Force, SensorKind::Torque] {
        builder.add_sensor(sensor(kind, origin(body)));
    }
    let model = builder.build::<f64>().unwrap();
    let mut stages = Stages::new();
    stages.add(StageKind::Aerodynamics, Lift);
    let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
    step(&model, &stages, &mut state, &mut workspace).unwrap();
    let weight = 0.5 * 9.81;
    // About the mount, a force up at x turns towards -y.
    let expected = [0.0, 0.0, weight - 5.0, 0.0, 5.0 - weight * 0.2, 0.0];
    assert_close(&state.sensor_values, &expected, 1e-12);
}

/// The pressure comes from a stage that knows the air, and whoever steps without it must
/// get an answer too.
#[test]
fn a_barometer_without_air_shows_nothing() {
    let (mut builder, body) = vehicle(3.0);
    builder.add_sensor(sensor(SensorKind::Barometer, origin(body)));
    let mut copy = Copy::<f64>::new(&builder);
    assert_eq!(copy.step(), &[0.0]);
    assert_eq!(copy.samples(0), 1);
}
