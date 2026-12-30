//! Sensors from files: which there are, what they show, and how they err.

use std::sync::Arc;

use rustaerial_format::{LoadError, Loaded, Loader, Memory};
use rustaerial_math::Vec3;
use rustaerial_model::{Place, SensorKind, SensorSpec, SensorTargetSpec, State};
use rustaerial_sim::Simulation;

use crate::compare::{self, Expected, number};

/// How much a reading may differ from that of MuJoCo, as the specification says: this
/// part of its size, or for values below one this much.
const READING: f64 = 1e-6;

/// Whether MuJoCo has no such sensor.
fn is_aerial(kind: SensorKind) -> bool {
    use SensorKind::{
        Airspeed, Barometer, BatteryCharge, BatteryCurrent, BatteryVoltage, GpsPosition,
        GpsVelocity, OpticalFlow, RotorSpeed,
    };
    matches!(
        kind,
        Barometer
            | Airspeed
            | GpsPosition
            | GpsVelocity
            | OpticalFlow
            | RotorSpeed
            | BatteryVoltage
            | BatteryCurrent
            | BatteryCharge
    )
}

/// Compares names, places and readings of all sensors.
pub fn compare(loaded: &Loaded, expected: &mut Expected<'_>) {
    let model = &loaded.model;
    let sensors = model.sensors();
    // Those of the aerial block come behind all others.
    let count = sensors.iter().filter(|sensor| !is_aerial(sensor.kind)).count();
    assert!(sensors[count..].iter().all(|sensor| is_aerial(sensor.kind)));
    let sensors = &sensors[..count];
    expected.names("sensor", (0..count).map(|sensor| model.sensor_name(sensor)));
    expected.same("sensor_dim", sensors.iter().map(|sensor| number(sensor.values.len())));
    expected.same("sensor_adr", sensors.iter().map(|sensor| number(sensor.values.start)));
    // With rotors, it flies in another way than in MuJoCo.
    if sensors.is_empty() || !model.rotors().is_empty() {
        return;
    }
    let mut state = State::new(model);
    if let Some(key) = loaded.scene.keyframes.first() {
        state.time = key.time;
        state.positions.clone_from(&key.positions);
        state.velocities.clone_from(&key.velocities);
        state.controls.clone_from(&key.controls);
        state.activations.clone_from(&key.activations);
    }
    let mut simulation = Simulation::new(Arc::new(model.clone()), 1).unwrap();
    simulation.states_mut().store(0, &state).unwrap();
    let mut step = 0;
    for next in [1, 40] {
        simulation.step(next - step).unwrap();
        step = next;
        simulation.states().load(0, &mut state).unwrap();
        let theirs = expected.numbers(&format!("readings_{step}"));
        for (index, sensor) in sensors.iter().enumerate() {
            let place = sensor.values.clone();
            let what =
                format!("reading of {index} '{}' after {step} steps", model.sensor_name(index));
            let (theirs, ours) = (&theirs[place.clone()], &state.sensor_values[place]);
            expected.close_near(READING, &what, theirs, ours);
        }
    }
}

#[test]
fn sensors_are_those_of_mujoco() {
    compare::folder("sensors");
}

/// A drone with a hinge and some sensors, and this in its aerial block.
fn with_block(block: &str) -> Result<Loaded, LoadError> {
    let text = format!(
        "<mujoco><aerial version='1'>{block}</aerial><worldbody><body name='hull'><freejoint/>\
         <inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/><site name='s'/><site name='nose'/>\
         <body><joint name='hinge'/><inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/></body>\
         </body></worldbody><actuator><motor name='m' site='s' gear='0 0 1'/></actuator><sensor>\
         <gyro name='gyro' site='s'/><accelerometer name='accel' site='s'/>\
         <jointpos name='hinge' joint='hinge' nsample='4' interval='.004' delay='.002'/>\
         <magnetometer name='compass' site='s'/></sensor></mujoco>"
    );
    Loader::new().with_files(&Memory::new()).load_text(&text, "")
}

fn sensor<'l>(loaded: &'l Loaded, name: &str) -> &'l SensorSpec {
    loaded.builder.sensors().iter().find(|sensor| sensor.name == name).unwrap()
}

/// As far as the rounding of one or two products goes.
fn assert_near(found: Vec3<f64>, expected: [f64; 3]) {
    for (found, expected) in found.to_array().into_iter().zip(expected) {
        assert!((found - expected).abs() <= 1e-12 * expected.abs(), "{found} {expected}");
    }
}

#[test]
fn errors_have_units_and_defaults() {
    let loaded = with_block(
        "<default><sensor_errors rate='100 Hz'/><default class='low'>\
         <sensor_errors noise='0.18 deg/s' delay='4 ms'/></default></default>\
         <sensor_errors sensor='gyro' class='low' scale='1.5' bias='18 -36 0 deg/s' \
          bias_deviation='3 rpm' instability='648000 deg/h' drift='180 deg/s/sqrt(s)' \
          misalignment='0 0 90 deg' range='-180 180 deg/s' resolution='0.18 deg/s'/>\
         <sensor_errors sensor='accel' noise_density='1000 ug/sqrt(Hz)'/>\
         <sensor_errors sensor='hinge' noise='1.8 deg'/>\
         <sensor_errors sensor='compass' noise='0.5'/>",
    )
    .unwrap();
    assert!(loaded.warnings.is_empty(), "{}", loaded.warnings);
    // Computed by hand: 180 degrees are pi.
    let pi = std::f64::consts::PI;
    let SensorSpec { errors, timing, .. } = sensor(&loaded, "gyro");
    assert_near(errors.scale, [1.5; 3]);
    assert_near(errors.bias, [pi / 10.0, -pi / 5.0, 0.0]);
    assert_near(errors.bias_deviation, [pi / 10.0; 3]);
    assert_near(errors.instability, [pi; 3]);
    assert_near(errors.drift, [pi; 3]);
    assert_near(errors.misalignment, [0.0, 0.0, pi / 2.0]);
    let noise = errors.noise;
    assert_near(noise, [pi / 1000.0; 3]);
    let range = errors.range.unwrap();
    assert_near(Vec3::new(range.lower, range.upper, errors.resolution), [-pi, pi, pi / 1000.0]);
    assert_eq!((timing.period, timing.delay), (0.01, 0.004));

    let SensorSpec { errors, timing, .. } = sensor(&loaded, "accel");
    let density = errors.noise_density;
    assert_near(density, [9.80665e-3; 3]);
    assert_eq!((timing.period, timing.delay), (0.01, 0.0));

    // Only the rate replaces what MuJoCo's attributes say.
    let SensorSpec { errors, timing, .. } = sensor(&loaded, "hinge");
    assert_eq!(errors.noise, Vec3::splat(1.8 * (pi / 180.0)));
    assert_eq!((timing.period, timing.phase, timing.delay), (0.01, 0.0, 0.002));

    // The field of the MuJoCo option has no unit.
    let SensorSpec { errors, .. } = sensor(&loaded, "compass");
    assert_eq!(errors.noise, Vec3::splat(0.5));
}

#[test]
fn single_values_of_a_part_can_be_changed() {
    let loaded = with_block(
        "<default><default class='imu'><sensor_errors part='bmi088' bias='1 mg'/></default>\
         </default><sensor_errors sensor='accel' class='imu' range='-3 3 g'/>\
         <sensor_errors sensor='gyro' part='icm42688p'/>",
    )
    .unwrap();
    let errors = &sensor(&loaded, "accel").errors;
    let range = errors.range.unwrap();
    assert_near(Vec3::new(range.lower, range.upper, 1.0), [-29.41995, 29.41995, 1.0]);
    assert_near(errors.bias, [9.80665e-3; 3]);
    // 160 and 190 ug/sqrt(Hz) of the BMI088, over the root of 2 as for all sheets.
    let root = std::f64::consts::SQRT_2;
    let density = errors.noise_density;
    assert_near(density, [1.569064e-3 / root, 1.569064e-3 / root, 1.8632635e-3 / root]);
    // 0.0028 degrees/s/sqrt(Hz) of the ICM-42688-P.
    let errors = &sensor(&loaded, "gyro").errors;
    let density = errors.noise_density;
    assert_near(density, [0.0028 * std::f64::consts::PI / 180.0 / root; 3]);
    assert_eq!(errors.scale, Vec3::splat(1.0));

    // A nearer part begins anew, so that nothing of another part stays.
    let loaded = with_block(
        "<default><sensor_errors part='bmi088' bias='1 mg' rate='50'/></default>\
         <sensor_errors sensor='accel' part='bmi270'/>",
    )
    .unwrap();
    let SensorSpec { errors, timing, .. } = sensor(&loaded, "accel");
    assert_eq!((errors.bias, timing.period), (Vec3::ZERO, 0.02));
}

#[test]
fn a_file_can_say_where_on_earth_it_is() {
    let loaded = with_block(
        "<place latitude='45 deg' longitude='-90 deg' altitude='1000 ft' heading='180 deg' \
         year='2026.5'/><sensor_errors sensor='compass' noise='2 mG'/>",
    )
    .unwrap();
    let pi = std::f64::consts::PI;
    let Place { latitude, longitude, altitude, heading, year } =
        loaded.builder.options.place.unwrap();
    assert_near(Vec3::new(latitude, longitude, heading), [pi / 4.0, -pi / 2.0, pi]);
    assert_eq!((altitude, year), (304.8, Some(2026.5)));
    // With a date it shows the real field, in tesla.
    let errors = &sensor(&loaded, "compass").errors;
    let noise = errors.noise;
    assert_near(noise, [2e-7; 3]);
}

/// Those of the block stand behind MuJoCo's, one kind after the other as written.
#[test]
fn sensors_of_the_block_come_last_in_their_order() {
    let loaded = with_block(
        "<battery_voltage name='volts' battery='pack'/><barometer name='baro' site='nose'/>\
         <rotor_speed name='turns' rotor='r'/><airspeed site='nose'/>\
         <sensor_errors sensor='baro' noise='1 hPa' rate='50 Hz'/>\
         <battery name='pack' cells='4' capacity='1 Ah'/>\
         <rotor name='r' actuator='m' spin='cw' diameter='.2' ct='.1' cp='.05'/>",
    )
    .unwrap();
    let kinds: Vec<_> = loaded.builder.sensors().iter().map(|sensor| sensor.kind).collect();
    let expected = [
        SensorKind::Gyroscope,
        SensorKind::Accelerometer,
        SensorKind::JointPosition,
        SensorKind::Magnetometer,
        SensorKind::BatteryVoltage,
        SensorKind::Barometer,
        SensorKind::RotorSpeed,
        SensorKind::Airspeed,
    ];
    assert_eq!(kinds, expected);
    let SensorSpec { errors, timing, target, .. } = sensor(&loaded, "baro");
    assert_eq!(errors.noise, Vec3::splat(100.0));
    assert_eq!(timing.period, 0.02);
    assert!(matches!(target, SensorTargetSpec::Site { reference: None, .. }));
    assert_eq!(sensor(&loaded, "volts").target, SensorTargetSpec::Battery(0));
    assert_eq!(sensor(&loaded, "turns").target, SensorTargetSpec::Rotor(0));
}

/// Each copy of a vehicle has its own sensors, with the errors of the original.
#[test]
fn copies_have_their_own_sensors_and_errors() {
    let vehicle = "<mujoco><aerial version='1'><battery name='pack' body='hull' cells='4' \
        capacity='1'/><rotor name='r' site='s' spin='cw' diameter='.2' ct='.1' cp='.05'/>\
        <barometer name='baro' site='s'/><rotor_speed name='turns' rotor='r'/>\
        <battery_charge name='charge' battery='pack'/><sensor_errors sensor='gyro' noise='1'/>\
        <sensor_errors sensor='baro' noise='2'/></aerial><worldbody><body name='hull'>\
        <inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/><freejoint/><site name='s'/></body>\
        </worldbody><sensor><gyro name='gyro' site='s'/></sensor></mujoco>";
    let main = "<mujoco><asset><model name='v' file='v.xml'/></asset><worldbody>\
        <replicate count='2' offset='1 0 0' sep='_'><frame><attach model='v' prefix='a/'/></frame>\
        </replicate></worldbody></mujoco>";
    let files = Memory::new().with("m/v.xml", vehicle).with("m/main.xml", main);
    let loaded = Loader::new().with_files(&files).load_file("m/main.xml").unwrap();
    let sensors = loaded.builder.sensors();
    let names: Vec<_> = sensors.iter().map(|sensor| sensor.name.as_str()).collect();
    let expected = [
        "a/gyro_0",
        "a/gyro_1",
        "a/baro_0",
        "a/baro_1",
        "a/turns_0",
        "a/turns_1",
        "a/charge_0",
        "a/charge_1",
    ];
    assert_eq!(names, expected);
    for (index, sensor) in sensors.iter().enumerate() {
        let noise = [1.0, 2.0, 0.0, 0.0][index / 2];
        assert_eq!(sensor.errors.noise, Vec3::splat(noise));
    }
    for (index, sensor) in sensors[4..].iter().enumerate() {
        let target = [SensorTargetSpec::Rotor, SensorTargetSpec::Battery][index / 2](index % 2);
        assert_eq!(sensor.target, target);
    }
}

/// A disabled flag leaves all sensors out, but their mistakes are still told.
#[test]
fn sensors_can_be_switched_off() {
    let load = |sensors: &str| {
        let text = format!(
            "<mujoco><option><flag sensor='disable'/></option><worldbody><site name='s'/>\
             </worldbody><sensor>{sensors}</sensor></mujoco>"
        );
        Loader::new().with_files(&Memory::new()).load_text(&text, "main.xml")
    };
    assert_eq!(load("<gyro site='s'/>").unwrap().model.sensors(), []);
    assert!(load("<gyro site='t'/>").is_err());
}

/// The inertial sensors of the example differ from the truth by what the sheet says.
#[test]
fn the_sensors_of_the_example_have_the_errors_of_their_part() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
    let loaded = rustaerial_format::load_file(path).unwrap();
    let mut simulation = Simulation::new(Arc::new(loaded.model), 1).unwrap().with_seed(7);
    // A step measures what is true at its start.
    let truth = simulation.true_sensor_values(0).unwrap().to_vec();
    simulation.step(1).unwrap();
    let mut state = State::new(simulation.model());
    simulation.states().load(0, &mut state).unwrap();
    assert_eq!(truth.len(), 7);
    for (index, (reading, truth)) in state.sensor_values.iter().zip(&truth).enumerate() {
        let error = (reading - truth).abs();
        // Five standard deviations of the bias, 20 mg and 0.5 degrees/s, with a little for
        // noise and resolution. The barometer has none.
        let most = [1.1, 0.05, 0.0][index / 3];
        assert!(error <= most && (error > 0.0) == (index < 6), "{index}: {reading} {truth}");
    }
}

/// The drone takes off, flies a curve, falls and lands. The script `tests/data/flight.py`
/// stores the commands and what MuJoCo shows.
#[test]
fn a_recorded_flight_has_the_readings_of_mujoco() {
    let recorded: serde_json::Value =
        serde_json::from_str(include_str!("../flight/recorded.json")).unwrap();
    let text = include_str!("../flight/quadrotor.xml");
    let loaded = Loader::new().load_text(text, "quadrotor.xml").unwrap();
    let model = Arc::new(loaded.model);
    let rows =
        |name: &str| -> Vec<Vec<f64>> { serde_json::from_value(recorded[name].clone()).unwrap() };
    let count = |name: &str| usize::try_from(recorded[name].as_u64().unwrap()).unwrap();
    let (commands, readings) = (rows("commands"), rows("readings"));
    let (hold, every) = (count("hold"), count("every"));
    let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
    let mut state = State::new(&model);
    // Sensors that show something else than zero at some time.
    let mut active = vec![false; model.sensors().len()];
    let mut wrong = Vec::new();
    for step in 0..commands.len() * hold {
        if step % hold == 0 {
            simulation.states().load(0, &mut state).unwrap();
            state.controls.clone_from(&commands[step / hold]);
            simulation.states_mut().store(0, &state).unwrap();
        }
        simulation.step(1).unwrap();
        if (step + 1) % every != 0 {
            continue;
        }
        simulation.states().load(0, &mut state).unwrap();
        let theirs = &readings[(step + 1) / every - 1];
        assert_eq!(theirs.len(), state.sensor_values.len());
        for (index, sensor) in model.sensors().iter().enumerate() {
            let theirs = &theirs[sensor.values.clone()];
            let mut ours = state.sensor_values[sensor.values.clone()].to_vec();
            active[index] |= ours.iter().any(|value| *value != 0.0);
            // Each attitude has two quaternions, and which one it is depends on how the
            // attitude in the file was read.
            let product: f64 = ours.iter().zip(theirs).map(|(a, b)| a * b).sum();
            if sensor.kind == SensorKind::FrameAttitude && product < 0.0 {
                for value in &mut ours {
                    *value = -*value;
                }
            }
            let size = theirs.iter().fold(1.0_f64, |size, value| size.max(value.abs()));
            // Not a number is wrong too.
            let is_close = |(a, b): (&f64, &f64)| (a - b).abs() <= READING * size;
            if !ours.iter().zip(theirs).all(is_close) {
                let name = model.sensor_name(index);
                wrong.push(format!("{name} after {} steps: {ours:?}, {theirs:?}", step + 1));
            }
        }
    }
    assert!(wrong.is_empty(), "{} are wrong, first {}", wrong.len(), wrong[0]);
    assert!(readings.len() > 80 && active.iter().all(|is_active| *is_active), "{active:?}");
}
