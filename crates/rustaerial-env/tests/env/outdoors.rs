//! Turbulence, gusts and weather in tasks.

use rustaerial_env::{EnvBatch, EnvError, ResetMode, Task, TermSpec};
use rustaerial_flight::air_at;
use rustaerial_math::{Frame, Quat, Real, Vec3};
use rustaerial_model::air::GustMemory;
use rustaerial_model::{BodyMotion, ModelBuilder, StageInput, State};

use crate::common::{average, batch, options, results, short_hover, vehicle};

fn task(random: Vec<TermSpec>) -> Task {
    let mut task = short_hover();
    (task.time_limit, task.sensors) = (1.0, false);
    task.ends.clear();
    task.random = random;
    task
}

fn new<T: Real>(random: Vec<TermSpec>, threads: usize) -> EnvBatch<T> {
    batch(&task(random), &options(64, threads, ResetMode::SameStep)).unwrap()
}

/// The velocity of the air and its density 10 m above the ground in each environment.
fn air(batch: &EnvBatch<f64>) -> Vec<(Vec3<f64>, f64)> {
    let model = &batch.setup().model;
    let mut state = State::new(model);
    let bodies = vec![BodyMotion::default(); model.bodies().len()];
    let of = |env| {
        batch.states().copy(env).unwrap().load(&mut state);
        let input = StageInput { model, state: &state, bodies: &bodies, rotor_accelerations: &[] };
        let air = air_at(&input, 1, Vec3::new(0.0, 0.0, 10.0));
        (air.velocity, air.rotor_density)
    };
    (0..batch.envs()).map(of).collect()
}

/// The model of the task has none of this, and gets it from the terms.
#[test]
fn a_gust_comes_at_its_time_in_any_model() {
    let gust = TermSpec::new("gust")
        .with("speed", [2.0, 4.0])
        .with("climb", 1.0)
        .with("time", 0.1)
        .with("rise", 0.1)
        .with("hold", 0.1)
        .with("fall", 0.1);
    let mut batch = new::<f64>(vec![gust], 2);
    let mut speeds = Vec::new();
    // Twice, to see that it comes again in the next episode. That begins in the step which ends
    // this one.
    for call in 1..=200 {
        batch.step().unwrap();
        if [10, 20, 25, 40, 100, 120].contains(&(call % 100)) || call % 100 == 0 {
            speeds.push(air(&batch).iter().map(|(wind, _)| *wind).collect::<Vec<_>>());
        }
    }
    let [before, rising, full, after, start, ..] = &speeds[..] else { unreachable!() };
    assert!([before, after, start].into_iter().flatten().all(|wind| wind.norm() < 1e-12));
    assert!(full.iter().all(|wind| (wind.z - 1.0).abs() < 1e-12));
    let flat: Vec<f64> = full.iter().map(|wind| wind.x.hypot(wind.y)).collect();
    assert!(flat.iter().all(|speed| (2.0..=4.0).contains(speed)), "{flat:?}");
    assert!((average(&flat) - 3.0).abs() < 5.0 * 2.0 / (12.0_f64 * 64.0).sqrt());
    assert!(rising.iter().zip(full).all(|(now, most)| (*now - *most).norm() < 1e-9));
    // All sides of the compass.
    for side in [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)] {
        assert!(full.iter().any(|wind| wind.dot(side) > 1.0));
        assert!(full.iter().any(|wind| wind.dot(side) < -1.0));
    }
    // The second episode has its own.
    assert!(speeds[7].iter().zip(full).all(|(second, first)| second != first));
}

/// Stronger wind makes stronger turbulence, and each environment has its own.
#[test]
fn turbulence_shakes_every_environment_in_its_own_way() {
    let shaken = |speed: f64| {
        let turbulence = TermSpec::new("turbulence").with("wind_speed", speed);
        let mut batch = new::<f64>(vec![turbulence], 2);
        for _ in 0..20 {
            batch.step().unwrap();
        }
        air(&batch).iter().map(|(wind, _)| *wind).collect::<Vec<_>>()
    };
    let (weak, strong) = (shaken(2.0), shaken(10.0));
    let size = |winds: &[Vec3<f64>]| {
        average(&winds.iter().map(|wind| wind.dot(*wind)).collect::<Vec<_>>()).sqrt()
    };
    assert!(size(&strong) > 3.0 * size(&weak) && size(&weak) > 0.1);
    assert!(strong.windows(2).all(|pair| pair[0] != pair[1]));
    assert!(shaken(0.0).iter().all(|wind| wind.norm() < 1e-12));
}

/// Warm air and low pressure are thin: the gas law says by how much.
#[test]
fn the_density_follows_the_weather() {
    let of = |temperature: f64, pressure: f64| {
        let weather = TermSpec::new("weather")
            .with("temperature_offset", temperature)
            .with("sea_level_pressure", pressure);
        air(&new::<f64>(vec![weather], 1))[0].1
    };
    let (standard, hot) = (of(0.0, 101_325.0), of(20.0, 98_000.0));
    // 10 m above the sea. What warmth does to the pressure is below 1e-4 there.
    let expected = 98_000.0 / 101_325.0 * 288.085 / 308.085;
    assert!((hot / standard / expected - 1.0).abs() < 2e-4, "{}", hot / standard);
}

#[test]
fn outdoors_is_the_same_for_any_number_of_threads() {
    let random = || {
        vec![
            TermSpec::new("wind"),
            TermSpec::new("turbulence"),
            TermSpec::new("gust").with("time", [0.0, 0.5]),
            TermSpec::new("gust").named("second").with("number", 2.0).with("time", [0.0, 0.5]),
            TermSpec::new("weather"),
        ]
    };
    let (mut one, mut many) = (new::<f32>(random(), 1), new::<f32>(random(), 5));
    assert_eq!(one.setup().model.air().gusts.len(), 2);
    for call in 0..120 {
        one.step().unwrap();
        many.step().unwrap();
        assert_eq!(results(&one), results(&many), "call {call}");
    }
    assert!(one.reasons().iter().all(|reason| *reason != 2));
}

/// A vehicle whose model has this wind.
fn in_wind(wind: &str) -> ModelBuilder {
    vehicle(&format!(
        "<mujoco><aerial version='1'><wind>{wind}</wind>\
        <drag body='drone' area='1 1 1' cd='1'/></aerial><worldbody><body name='drone' \
        pos='0 0 5'><freejoint/><inertial pos='0 0 0' mass='1' diaginertia='0.01 0.01 0.01'/>\
        <site name='hub'/></body></worldbody><actuator><motor site='hub' gear='0 0 1 0 0 0' \
        ctrlrange='0 20'/></actuator></mujoco>"
    ))
}

fn new_in_wind(wind: &str, random: Vec<TermSpec>) -> Result<EnvBatch<f64>, EnvError> {
    let options = options(1, 1, ResetMode::SameStep);
    EnvBatch::new(&task(random), &in_wind(wind), &options, rustaerial_env::Registry::default())
}

/// The sides of the term are those of the world, whatever axes the gust of the model has.
#[test]
fn a_gust_of_a_turned_vehicle_has_the_axes_of_the_world() {
    let wind = "<gust velocity='9 0 0' axes='body' rise='1' begin='waits'/>";
    let gust = TermSpec::new("gust").with("speed", 3.0).with("climb", 2.0);
    let batch = new_in_wind(wind, vec![gust]).unwrap();
    let model = &batch.setup().model;
    let mut state = State::new(model);
    batch.states().copy(0).unwrap().load(&mut state);
    // As if it blew already, at its strongest.
    let numbers = &mut state.air[model.air().gusts[0].place()..];
    (numbers[GustMemory::RUNS], numbers[GustMemory::TIME]) = (1.0, numbers[GustMemory::RISE]);
    let mut bodies = vec![BodyMotion::default(); model.bodies().len()];
    bodies[1].pose = Frame::new(Quat::new(0.5, 0.5, 0.5, 0.5), Vec3::ZERO);
    let input = StageInput { model, state: &state, bodies: &bodies, rotor_accelerations: &[] };
    let wind = air_at(&input, 1, Vec3::ZERO).velocity;
    assert!((wind.z - 2.0).abs() < 1e-12, "{wind:?}");
    assert!((wind.x.hypot(wind.y) - 3.0).abs() < 1e-12, "{wind:?}");
}

/// What the model has stays, such as its kind of turbulence and its own gusts.
#[test]
fn the_air_of_a_model_is_kept() {
    let wind = "<turbulence model='von_karman' wind_speed='3 m/s' span='2 m'/>\
        <gust name='own' velocity='0 0 9' rise='1'/>";
    let random = vec![
        TermSpec::new("turbulence").with("wind_speed", 7.0),
        TermSpec::new("gust").with("number", 2.0),
    ];
    let batch = new_in_wind(wind, random).unwrap();
    let mut state = State::new(&batch.setup().model);
    batch.states().copy(0).unwrap().load(&mut state);
    let air = batch.setup().model.air();
    let turbulence = air.turbulence.as_ref().unwrap();
    let settings = turbulence.settings(&state.air);
    assert_eq!(settings.kind, rustaerial_model::air::TurbulenceKind::VonKarman);
    assert_eq!((settings.wind_speed, air.gusts.len()), (7.0, 2));
    let first = &state.air[air.gusts[0].place()..];
    assert_eq!(first[GustMemory::SPEED], 9.0);
}

#[test]
fn impossible_air_is_refused_with_its_setting() {
    let refused = |term: TermSpec, words: [&str; 2]| {
        let result = batch::<f64>(&task(vec![term]), &options(1, 1, ResetMode::SameStep));
        let Err(error @ EnvError::Task { .. }) = result else { panic!("{words:?}") };
        let error = error.to_string();
        assert!(words.iter().all(|word| error.contains(word)), "{error}");
    };
    refused(TermSpec::new("turbulence").with("severity", 8.0), ["turbulence", "severity"]);
    refused(
        TermSpec::new("turbulence").with("wind_speed", [-1.0, 1.0]),
        ["turbulence", "wind_speed"],
    );
    // Culp's turbulence has neither of these settings.
    let culp = new_in_wind("<turbulence model='culp'/>", vec![TermSpec::new("turbulence")]);
    let error = culp.err().unwrap().to_string();
    assert!(error.contains("turbulence") && error.contains("'dryden'"), "{error}");
    refused(TermSpec::new("gust").with("rise", -1.0), ["gust", "rise"]);
    for number in [0.0, 1.5, 17.0, 1e300, -1.0] {
        refused(TermSpec::new("gust").with("number", number), ["gust", "number"]);
    }
    let twice = vec![TermSpec::new("gust"), TermSpec::new("gust").named("second")];
    let result = batch::<f64>(&task(twice), &options(1, 1, ResetMode::SameStep));
    let error = result.err().unwrap().to_string();
    assert!(error.contains("'second'") && error.contains("another 'number'"), "{error}");
    let pressure = TermSpec::new("weather").with("sea_level_pressure", 0.0);
    refused(pressure, ["weather", "sea_level_pressure"]);
}
