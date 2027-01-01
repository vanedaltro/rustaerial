use rustaerial_math::{Frame, Mat3, Quat, SpatialMotion};
use rustaerial_model::air::{AtmosphereSpec, ProfileSpec};
use rustaerial_model::{
    BodyLoad, BodyMotion, ForceStage, Forces, Model, ModelBuilder, Place, RotorCommand,
    SensorErrors, SensorKind, SensorSpec, SensorTargetSpec, SensorTiming, State,
};

use super::*;
use crate::rotor_tests::builder;
use crate::{AreaDrag, Propulsion, SimpleFluid, Surroundings, rotor_loads, standard_atmosphere};

const LOG: ProfileSpec = ProfileSpec::Logarithmic { height: 10.0, roughness: 0.03 };

/// A rotor and a drag area on a body that moves, and a second state of it elsewhere.
fn motion(height: f64) -> BodyMotion<f64> {
    BodyMotion {
        pose: Frame::new(Quat::new(0.9, 0.1, -0.2, 0.3).normalized(), Vec3::new(3.0, 4.0, height)),
        velocity: SpatialMotion::new(Vec3::new(0.5, -1.5, 0.8), Vec3::new(3.0, -4.0, 6.0)),
    }
}

fn with_input<R>(
    model: &Model<f64>,
    height: f64,
    work: impl FnOnce(&StageInput<'_, f64>) -> R,
) -> R {
    let mut state = State::new(model);
    state.rotors[0].speed = 600.0;
    let bodies = [BodyMotion::default(), motion(height)];
    work(&StageInput { model, state: &state, bodies: &bodies, rotor_accelerations: &[0.0] })
}

fn load(stage: &dyn ForceStage<f64>, model: &Model<f64>, height: f64) -> BodyLoad<f64> {
    with_input(model, height, |input| {
        let mut forces = Forces::new(model);
        forces.reset(true);
        stage.apply(input, &mut forces);
        forces.bodies()[1]
    })
}

/// Where the centre of the rotor of [`builder`] is above the ground.
fn rotor_height(model: &Model<f64>, height: f64) -> f64 {
    motion(height).pose.point_to_parent(model.rotors()[0].position).z
}

/// The scenario of the specification: 5 m/s at 10 m over grass.
#[test]
fn a_rotor_feels_the_wind_at_its_height() {
    let mut low = builder(RotorCommand::Speed);
    low.options.wind = Vec3::new(5.0, 0.0, 0.0);
    low.air.profile = LOG;
    let model = low.build::<f64>().unwrap();
    for height in [0.5, 2.0, 10.0, 60.0] {
        let hub = rotor_height(&model, height);
        let speed = 5.0 * log_at(hub);
        // A rotor at the same place where this is the wind everywhere.
        let mut same = builder(RotorCommand::Speed);
        same.options.wind = Vec3::new(speed, 0.0, 0.0);
        let same = same.build::<f64>().unwrap();
        let thrust = |model: &Model<f64>| {
            with_input(model, height, |input| rotor_loads(input).next().unwrap().thrust)
        };
        let (ours, expected) = (thrust(&model), thrust(&same));
        assert!((ours - expected).abs() < 1e-12 * expected.abs(), "{ours} {expected}");
        // It matters: with the wind at 10 m the thrust would be another one.
        if height < 9.0 {
            same_as_reference_differs(height, ours);
        }
        // The shown value is the same wind.
        let shown = with_input(&model, height, |input| {
            let place = motion(height).pose.point_to_parent(model.rotors()[0].position);
            air_at(input, 1, place).velocity
        });
        assert!((shown - Vec3::new(speed, 0.0, 0.0)).norm() < 1e-13, "{shown:?}");
    }
}

/// The thrust is not that in the wind at the reference height.
fn same_as_reference_differs(height: f64, ours: f64) {
    let mut uniform = builder(RotorCommand::Speed);
    uniform.options.wind = Vec3::new(5.0, 0.0, 0.0);
    let uniform = uniform.build::<f64>().unwrap();
    let thrust = with_input(&uniform, height, |input| rotor_loads(input).next().unwrap().thrust);
    assert!((ours - thrust).abs() > 1e-3, "{ours} {thrust}");
}

/// Each of them has the wind at its own place: the drag area at the centre of mass, and the box of
/// the simple fluid too.
#[test]
fn drag_and_the_simple_fluid_feel_the_wind_at_their_height() {
    let height = 2.0;
    let center = builder(RotorCommand::Speed).build::<f64>().unwrap().bodies()[1].mass.center;
    let z = motion(height).pose.point_to_parent(center).z;
    let describe = |has_drag: bool| {
        let mut builder = builder(RotorCommand::Speed);
        (builder.options.density, builder.options.viscosity) = (1.2, 1.8e-5);
        if !has_drag {
            builder.drags_mut()[0].body = rustaerial_model::BodyHandle::WORLD;
        }
        builder
    };
    for has_drag in [true, false] {
        let mut ours = describe(has_drag);
        ours.options.wind = Vec3::new(3.0, -4.0, 0.0);
        ours.air.profile = LOG;
        let mut same = describe(has_drag);
        same.options.wind = ours.options.wind * log_at(z);
        let (ours, same) = (ours.build::<f64>().unwrap(), same.build::<f64>().unwrap());
        let stage = |model: &Model<f64>| -> Box<dyn ForceStage<f64>> {
            if has_drag {
                Box::new(AreaDrag::new(model).unwrap())
            } else {
                Box::new(SimpleFluid::new(model).unwrap())
            }
        };
        let (found, expected) =
            (load(&*stage(&ours), &ours, height), load(&*stage(&same), &same, height));
        assert!(expected.force.linear.norm() > 1e-3);
        let error = (found.force.linear - expected.force.linear).norm();
        assert!(error < 1e-12 * expected.force.linear.norm(), "{has_drag} {error}");
    }
}

/// The factor of [`LOG`].
fn log_at(height: f64) -> f64 {
    (height / 0.03).ln() / (10.0_f64 / 0.03).ln()
}

/// Without `air` in the description, every place has the wind of the state to the last bit.
#[test]
fn uniform_wind_is_that_of_the_state() {
    let mut builder = builder(RotorCommand::Speed);
    builder.options.wind = Vec3::new(0.1, 0.7, -0.3);
    let model = builder.build::<f64>().unwrap();
    let mut state = State::new(&model);
    state.variation.wind = Vec3::new(0.2, 1e-9, 0.1);
    state.variation.density = 0.97;
    let bodies = [BodyMotion::default(), motion(-3.0)];
    let input =
        StageInput { model: &model, state: &state, bodies: &bodies, rotor_accelerations: &[0.0] };
    let here = air_at(&input, 1, Vec3::new(5.0, 6.0, -7.0));
    assert_eq!(here.velocity, state.wind(&model));
    assert_eq!((here.turning, here.rotor_density), (Vec3::ZERO, 1.225 * 0.97));
    let expected = standard_atmosphere(-7.0_f64);
    assert_eq!(here.air, Air { density: expected.density * 0.97, ..expected });
}

/// Thrust, torque and drag are proportional to the density, which is that of the printed table
/// then.
#[test]
fn an_atmosphere_makes_the_density_follow_the_altitude() {
    let describe = |is_followed: bool| {
        let mut builder = builder(RotorCommand::Speed);
        builder.options.place = Some(Place { altitude: 1000.0, ..Place::default() });
        builder.air.atmosphere = is_followed.then(AtmosphereSpec::default);
        // Only the density of the simple fluid is on.
        builder.options.density = 1.225;
        builder
    };
    let (ours, constant) =
        (describe(true).build::<f64>().unwrap(), describe(false).build::<f64>().unwrap());
    let share = 1.0581 / 1.225;
    let drag = |model: &Model<f64>| load(&AreaDrag::new(model).unwrap(), model, 500.0);
    let rotor = |model: &Model<f64>| load(&Propulsion::new(model).unwrap(), model, 500.0);
    let mut without_drag = [describe(true), describe(false)];
    for builder in &mut without_drag {
        builder.drags_mut()[0].body = rustaerial_model::BodyHandle::WORLD;
    }
    let [fluid, constant_fluid] = without_drag.map(|builder| {
        let model = builder.build::<f64>().unwrap();
        load(&SimpleFluid::new(&model).unwrap(), &model, 500.0)
    });
    for (name, found, usual) in [
        ("drag", drag(&ours), drag(&constant)),
        ("rotor", rotor(&ours), rotor(&constant)),
        ("fluid", fluid, constant_fluid),
    ] {
        let ratio = found.force.linear.norm() / usual.force.linear.norm();
        // The table has five digits, and the parts are up to 0.2 m from this altitude.
        assert!((ratio / share - 1.0).abs() < 6e-5, "{name}: {ratio} {share}");
    }
    // Viscosity was off and stays so.
    with_input(&ours, 500.0, |input| {
        assert_eq!(Flow::new(input).fluid(1, Vec3::ZERO).viscosity.to_bits(), 0.0_f64.to_bits());
    });
    // A barometer and an aircraft have this air anyway.
    let here =
        |model| with_input(model, 500.0, |input| air_at(input, 1, Vec3::new(0.0, 0.0, 500.0)));
    assert_eq!(here(&ours).air, here(&constant).air);
    assert_eq!(here(&ours).rotor_density, here(&ours).air.density);
}

/// The force of the simple fluid on a slow body is proportional to the viscosity, which is that of
/// the standard at its altitude.
#[test]
fn an_atmosphere_makes_the_viscosity_follow_the_altitude() {
    let [ours, constant] = [true, false].map(|is_followed| {
        let mut builder = builder(RotorCommand::Speed);
        builder.air.atmosphere = is_followed.then(AtmosphereSpec::default);
        (builder.options.density, builder.options.viscosity) = (0.0, 1.8e-5);
        builder.drags_mut()[0].body = rustaerial_model::BodyHandle::WORLD;
        builder.build::<f64>().unwrap()
    });
    let center = ours.bodies()[1].mass.center;
    for height in [0.0, 11_000.0] {
        let force = |model| load(&SimpleFluid::new(model).unwrap(), model, height).force.linear;
        let altitude = motion(height).pose.point_to_parent(center).z;
        let share = standard_atmosphere(altitude).viscosity / 1.8e-5;
        let (found, usual) = (force(&ours), force(&constant));
        assert!((found - usual * share).norm() < 1e-12 * usual.norm(), "{height}: {found:?}");
        assert!(height == 0.0 || share < 0.8);
    }
}

/// Each axis has its own, and the density is proportional to the pressure at sea level.
#[test]
fn the_pressure_grows_along_its_gradient() {
    let mut builder = builder(RotorCommand::Speed);
    let pressure_gradient = [0.5, -0.2];
    builder.air.atmosphere =
        Some(AtmosphereSpec { pressure_gradient, ..AtmosphereSpec::default() });
    let model = builder.build::<f64>().unwrap();
    let air = |x, y| with_input(&model, 0.0, |input| air_at(input, 1, Vec3::new(x, y, 700.0)).air);
    let middle = air(0.0, 0.0);
    for (x, y) in [(10_000.0, 0.0), (0.0, 10_000.0), (-3_000.0, 8_000.0)] {
        let share = 1.0 + (0.5 * x - 0.2 * y) / 101_325.0;
        let here = air(x, y);
        assert!((here.pressure / middle.pressure - share).abs() < 1e-12, "{x} {y}");
        assert!((here.density / middle.density - share).abs() < 1e-12, "{x} {y}");
        assert!((here.temperature - middle.temperature).abs() < 1e-12);
    }
}

fn airspeed(builder: &ModelBuilder, height: f64) -> Option<f64> {
    let mut builder = builder.clone();
    let site = rustaerial_model::MountSpec {
        body: builder.bodies().next().unwrap().0,
        position: Vec3::new(0.3, 0.0, 0.2),
        attitude: Quat::IDENTITY,
    };
    builder.add_sensor(SensorSpec {
        name: String::new(),
        kind: SensorKind::Airspeed,
        target: SensorTargetSpec::Site { site, reference: None },
        errors: SensorErrors::default(),
        timing: SensorTiming::default(),
    });
    let model = builder.build::<f64>().unwrap();
    with_input(&model, height, |input| {
        let mut values = [0.0];
        let stage = Surroundings::new(&model)?;
        stage.measure(input, &model.sensors()[0], &mut values).then_some(values[0])
    })
}

#[test]
fn an_airspeed_sensor_feels_the_wind_at_its_height() {
    let mut builder = builder(RotorCommand::Speed);
    builder.options.wind = Vec3::new(3.0, -4.0, 0.0);
    // The dynamics do it where the wind is uniform.
    assert_eq!(airspeed(&builder, 2.0), None);
    builder.air.profile = ProfileSpec::Power { height: 10.0, exponent: 0.2 };
    let BodyMotion { pose, velocity } = motion(2.0);
    let point = Vec3::new(0.3, 0.0, 0.2);
    let z = pose.point_to_parent(point).z;
    let wind = Vec3::new(3.0, -4.0, 0.0) * (z / 10.0).powf(0.2);
    let rotation: Mat3<f64> = pose.rotation;
    let expected = (velocity.at_point(point) - rotation.transpose_mul(wind)).x;
    let found = airspeed(&builder, 2.0).unwrap();
    assert!((found - expected).abs() < 1e-13, "{found} {expected}");
}
