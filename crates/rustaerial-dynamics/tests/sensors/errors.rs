//! Errors that are not random, and steps that fail.

use rustaerial_dynamics::{Workspace, step};
use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{
    MountSpec, Quantity, Range, SensorErrors, SensorFault, SensorKind, SensorSpec, Stages,
    StateError,
};

use crate::{Copy, origin, sensor, wheel};

/// What a gyroscope shows that turns with 2 rad/s about z, after the first step.
fn shown(errors: SensorErrors) -> [f64; 3] {
    let (mut builder, body) = wheel(0.0, 0.002);
    builder.add_sensor(SensorSpec { errors, ..sensor(SensorKind::Gyroscope, origin(body)) });
    let mut copy = Copy::<f64>::new(&builder);
    copy.state.velocities[0] = 2.0;
    copy.step().try_into().unwrap()
}

fn assert_close(found: [f64; 3], expected: [f64; 3]) {
    let error = (Vec3::from_array(found) - Vec3::from_array(expected)).norm();
    assert!(error < 1e-14, "{found:?} instead of {expected:?}");
}

#[test]
fn errors_act_one_after_the_other() {
    let none = SensorErrors::default();
    assert_eq!(shown(none), [0.0, 0.0, 2.0]);
    let bias = Vec3::new(0.1, -0.2, 0.3);
    assert_close(shown(SensorErrors { bias, ..none }), [0.1, -0.2, 2.3]);
    // The bias comes after the scale.
    let scale = Vec3::new(5.0, 6.0, 1.5);
    assert_close(shown(SensorErrors { bias, scale, ..none }), [0.1, -0.2, 3.3]);
    // Turned by 30 degrees about its x axis, the y axis of the sensor points up a little.
    let misalignment = Vec3::new(std::f64::consts::FRAC_PI_6, 0.0, 0.0);
    let turned = [0.0, 1.0, 3.0_f64.sqrt()];
    assert_close(shown(SensorErrors { misalignment, ..none }), turned);
    // Each axis of the sensor has its own scale.
    let scale = Vec3::new(1.0, 3.0, 1.0);
    let turned = [0.0, 3.0, 3.0_f64.sqrt()];
    assert_close(shown(SensorErrors { misalignment, scale, ..none }), turned);
    // The nearest multiple.
    let resolution = 0.25;
    assert_eq!(shown(SensorErrors { bias, resolution, ..none }), [0.0, -0.25, 2.25]);
    let range = Some(Range { lower: -0.15, upper: 1.9 });
    assert_eq!(shown(SensorErrors { bias, range, ..none }), [0.1, -0.15, 1.9]);
    // Rounding does not leave the range, and too fine steps do nothing.
    assert_eq!(shown(SensorErrors { bias, range, resolution, ..none }), [0.0, -0.15, 1.9]);
    let fine = SensorErrors { bias, resolution: 1e-310, ..none };
    assert_close(shown(fine), [0.1, -0.2, 2.3]);
}

#[test]
fn a_misaligned_sensor_is_like_one_that_is_mounted_so() {
    let turn = Vec3::new(0.3, -0.2, 0.5);
    let (mut builder, body) = wheel(0.0, 0.002);
    let mut wrong = sensor(SensorKind::Gyroscope, origin(body));
    wrong.errors.misalignment = turn;
    let site = MountSpec { attitude: Quat::from_rotation_vector(turn), ..origin(body) };
    builder.add_sensor(wrong);
    builder.add_sensor(sensor(SensorKind::Gyroscope, site));
    let mut copy = Copy::<f64>::new(&builder);
    copy.state.velocities[0] = 2.0;
    let shown = copy.step();
    assert_close(shown[..3].try_into().unwrap(), shown[3..].try_into().unwrap());
}

#[test]
fn each_copy_can_have_its_own_bias() {
    let (mut builder, body) = wheel(0.0, 0.002);
    builder.add_sensor(sensor(SensorKind::Gyroscope, origin(body)));
    let mut copy = Copy::<f64>::new(&builder);
    let bias = copy.model.sensors()[0].bias();
    copy.state.sensor_memory[bias].copy_from_slice(&[1.0, 2.0, 3.0]);
    assert_eq!(copy.step(), [1.0, 2.0, 3.0]);
}

#[test]
fn a_step_that_fails_leaves_sensors_as_they_were() {
    let (mut builder, body) = wheel(0.0, 0.002);
    let mut spec = sensor(SensorKind::Gyroscope, origin(body));
    spec.errors.drift = Vec3::splat(1.0);
    spec.errors.instability = Vec3::splat(1.0);
    spec.timing.delay = 0.01;
    builder.add_sensor(spec);
    let mut copy = Copy::<f64>::new(&builder);
    for _ in 0..10 {
        copy.step();
    }
    let good = copy.state.clone();
    // The motion, a fault and the memory can each be the reason.
    let mut bad = [good.clone(), good.clone(), good.clone()];
    bad[0].joint_forces[0] = f64::MAX;
    bad[1].sensor_faults[0] = SensorFault::Biased(Vec3::splat(1e30));
    bad[2].sensor_memory[7] = f64::NAN;
    let quantities = [Quantity::Velocities, Quantity::SensorValues, Quantity::SensorMemory];
    for (mut state, quantity) in bad.into_iter().zip(quantities) {
        let before = format!("{state:?}");
        let mut workspace = Workspace::new(&copy.model);
        let result = step(&copy.model, &Stages::new(), &mut state, &mut workspace);
        assert_eq!(result, Err(StateError::NotFinite { quantity }));
        assert_eq!(format!("{state:?}"), before);
    }
}

/// Huge errors turn an attitude or a direction by a huge angle, whose square can be too
/// large for the number type.
fn turns_stay_finite<T: Real>() {
    let (mut builder, body) = wheel(0.0, 0.002);
    let kinds = [SensorKind::FrameAttitude, SensorKind::FrameXAxis];
    for kind in kinds {
        builder.add_sensor(sensor(kind, origin(body)));
        let mut noisy = sensor(kind, origin(body));
        // With this period the noise is ten billion times as large.
        noisy.errors.noise_density = Vec3::splat(1e12);
        noisy.errors.bias = Vec3::splat(-1e12);
        builder.add_sensor(noisy);
    }
    builder.options.timestep = 1e-20;
    let mut copy = Copy::<T>::new(&builder);
    for fault in [0.0, 1e12, 1e20, -1e25] {
        let bias = SensorFault::Biased(Vec3::splat(T::from_f64(fault)));
        copy.state.sensor_faults.fill(bias);
        let shown = copy.step();
        for vector in [&shown[..4], &shown[4..8], &shown[8..11], &shown[11..]] {
            let square: f64 = vector.iter().map(|value| value.to_f64().powi(2)).sum();
            assert!((square - 1.0).abs() < 1e-5, "{fault}: {vector:?}");
        }
    }
}

#[test]
fn huge_errors_of_an_attitude_or_direction_give_no_undefined_numbers() {
    turns_stay_finite::<f64>();
    turns_stay_finite::<f32>();
}

#[test]
fn a_bias_that_is_too_large_stops_the_step() {
    for kind in [SensorKind::Gyroscope, SensorKind::FrameAttitude] {
        let (mut builder, body) = wheel(0.0, 0.002);
        builder.add_sensor(sensor(kind, origin(body)));
        let mut copy = Copy::<f64>::new(&builder);
        let bias = copy.model.sensors()[0].bias();
        copy.state.sensor_memory[bias.start] = 1e160;
        let mut workspace = Workspace::new(&copy.model);
        let result = step(&copy.model, &Stages::new(), &mut copy.state, &mut workspace);
        let quantity = Quantity::SensorValues;
        assert_eq!(result, Err(StateError::NotFinite { quantity }), "{kind:?}");
    }
}
