//! Rotors, batteries and drag areas from files, and how they fly.

use std::f64::consts::{PI, TAU};
use std::fmt::Write as _;
use std::sync::Arc;

use rustaerial_format::{LoadError, Loaded, Loader, Memory, load_file};
use rustaerial_model::{CoefficientSpec, Model, RotorDrive, State};
use rustaerial_sim::Simulation;

use crate::compare;

const EXAMPLE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");

fn load(files: &Memory) -> Result<Loaded, LoadError> {
    Loader::new().with_files(files).load_file("m/main.xml")
}

/// A drone with two motors and this in its aerial block.
fn with_block(block: &str) -> Memory {
    let text = format!(
        "<mujoco><aerial version='1'>{block}</aerial><worldbody><body name='hull'><freejoint/>\
         <inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/><site name='a'/><site name='b'/>\
         </body></worldbody><actuator><motor name='a' site='a' gear='0 0 1'/>\
         <motor name='b' site='b' gear='0 0 1'/></actuator></mujoco>"
    );
    Memory::new().with("m/main.xml", text)
}

/// The state after some steps with these control values, beginning in flight.
fn fly(model: Model<f64>, controls: &[f64], steps: usize) -> State<f64> {
    let model = Arc::new(model);
    let mut state = State::new(&model);
    state.controls.copy_from_slice(controls);
    let mut simulation = Simulation::new(model, 1).unwrap();
    simulation.states_mut().store(0, &state).unwrap();
    simulation.settle_rotors().unwrap();
    simulation.step(steps).unwrap();
    simulation.states().load(0, &mut state).unwrap();
    state
}

/// `tests/data/saved.py` does the same in MuJoCo.
#[test]
fn the_example_hovers_with_a_quarter_of_its_weight_on_each_motor() {
    let model = load_file(EXAMPLE).unwrap().model;
    assert_eq!((model.rotors().len(), model.options().timestep), (4, 0.002));
    let weight = 1.2 * 9.81;
    let state = fly(model, &[weight / 4.0; 4], 2500);
    // The limit of the specification.
    assert!((state.positions[2] - 1.0).abs() < 1e-3, "{:?}", state.positions);
    assert!((state.time - 5.0).abs() < 1e-9);
    // The battery gave charge, so this was not the plain thrust of the motors. By hand:
    let turns = (weight / 4.0 / (0.11 * 1.225 * 0.24_f64.powi(4))).sqrt();
    let torque = weight / 4.0 * 0.24 * 0.045 / (TAU * 0.11);
    let constant = 920.0 * PI / 30.0;
    let current = torque * constant + 0.6;
    let power = current * (0.12 * current + turns * TAU / constant);
    // Four motors at the 16.8 V of a full battery. Less than 1 % of the voltage is lost
    // by its charge and by 7 A through 12 mOhm.
    let expected = 4.0 * power / 16.8 * 5.0;
    let charge = state.batteries[0].charge_used;
    assert!((charge / expected - 1.0).abs() < 0.01, "{charge} C, not {expected} C");
}

/// A different thrust of the pairs turns the drone, by the torque of the propellers.
#[test]
fn the_example_turns_with_the_torque_of_its_propellers() {
    let state = fly(load_file(EXAMPLE).unwrap().model, &[2.993, 2.893, 2.993, 2.893], 2000);
    // Power is torque times speed, so the torque for each newton is D CP / (2 pi CT).
    let torque = 0.2 * 0.24 * 0.045 / (TAU * 0.11);
    // Without the current that turns the drone, the rotors keep their speed. 0.02 kg m2.
    let expected = torque / 0.02 * 4.0;
    let turning = state.velocities[5];
    // 2000 steps with a rounding of a few 1e-16.
    assert!((turning - expected).abs() < 1e-11, "{turning} {expected}");
    assert!((state.positions[2] - 1.0).abs() < 1e-11, "{:?}", state.positions);
}

#[test]
fn models_with_rotors_are_those_of_mujoco() {
    compare::folder("rotors");
}

#[test]
fn tables_and_motors_of_a_file_are_used() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/models/rotors/vtol.xml");
    let loaded = load_file(path).unwrap();
    assert!(loaded.warnings.is_empty(), "{}", loaded.warnings);
    assert_eq!(loaded.model.options().air_density, 1.1);
    let [left, _, tail, nose] = loaded.builder.rotors() else { panic!() };
    // 6000 rpm are the nearest to 5600.
    let points = [[0.0, 0.12], [0.2, 0.106], [0.4, 0.076], [0.6, 0.035], [0.7, -0.001]];
    assert_eq!(left.thrust, CoefficientSpec::Table(points.to_vec()));
    let CoefficientSpec::Table(power) = &tail.power else { panic!("{tail:?}") };
    assert_eq!(power[..], [[0.0, 0.06], [0.4, 0.05], [0.8, 0.02]]);
    assert_eq!(
        (&nose.power, tail.drive),
        (&CoefficientSpec::Constant(0.05), RotorDrive::Lag(0.04))
    );

    // Two control values follow those of MuJoCo, which a keyframe cannot set.
    let model = &loaded.model;
    let controls = ["left", "right", "tilt", "tail", "nose"];
    assert_eq!(controls.map(|name| model.actuator_named(name)), [0, 1, 2, 3, 4].map(Some));
    assert_eq!(loaded.scene.keyframes[0].controls, [5.0, 5.0, 0.1, 0.0, 0.0]);
    let state = fly(loaded.model, &[5.0, 5.0, 0.1, 700.0, 0.3], 100);
    let speeds: Vec<_> = state.rotors.iter().map(|rotor| rotor.speed).collect();
    // T = CT rho n^2 D^4 in still air.
    let expected = TAU * (5.0 / (0.12 * 1.1 * 0.254_f64.powi(4))).sqrt();
    assert!((speeds[0] - expected).abs() < 1e-9 * expected, "{speeds:?} {expected}");
    assert!((speeds[2] - 700.0).abs() < 1e-9 && speeds[3] > 300.0, "{speeds:?}");
}

/// Without a density, MuJoCo has no air, but propellers have some all the same.
#[test]
fn rotors_have_air_without_a_density() {
    let text = "<mujoco><option OPTION/></mujoco>";
    for (option, expected) in [("", 1.225), ("density='0'", 1.225), ("density='0.9'", 0.9)] {
        let loaded = Loader::new().load_text(&text.replace("OPTION", option), "").unwrap();
        assert_eq!(loaded.model.options().air_density, expected);
    }
}

#[test]
fn the_speed_chooses_a_table_of_a_file() {
    let mut data = String::new();
    for speed in 1..=3 {
        writeln!(data, "PROP RPM = {speed}000\nV J CT CP\n0 0 0.{speed} 0.05").unwrap();
    }
    let load = |speed: &str| {
        let block = format!(
            "<rotor actuator='a' spin='cw' diameter='1' cp='1'>\
             <table name='C_THRUST' file='p.dat' {speed}/></rotor>"
        );
        let loaded = load(&with_block(&block).with("m/p.dat", data.clone()));
        loaded.map(|loaded| match &loaded.builder.rotors()[0].thrust {
            CoefficientSpec::Table(points) => points[0][1],
            CoefficientSpec::Constant(value) => panic!("{value}"),
        })
    };
    for (speed, expected) in [("1000 rpm", 0.1), ("1600 rpm", 0.2), ("3000 rpm", 0.3)] {
        assert_eq!(load(&format!("speed='{speed}'")).unwrap(), expected);
    }
    // The same in rad/s.
    assert_eq!(load(&format!("speed='{}'", 2100.0 * PI / 30.0)).unwrap(), 0.2);
    for (speed, expected) in [
        ("", "has 3 tables, from 1000 to 3000 rpm; say with 'speed' which one to use"),
        ("speed='900 rpm'", "has tables only from 1000 to 3000 rpm"),
        ("speed='3000'", "has tables only from 1000 to 3000 rpm"),
    ] {
        let error = load(speed).unwrap_err().to_string();
        assert!(
            error.ends_with(&format!("error: <table>: the file 'm/p.dat' {expected}")),
            "{error}"
        );
    }
}

/// Many rotors can use one table, but the copies of it must fit into memory.
#[test]
fn tables_are_read_once_and_have_a_limit() {
    let start = std::time::Instant::now();
    let mut rows = String::new();
    for row in 0..1000 {
        writeln!(rows, "{row} 1").unwrap();
    }
    let block = "<default><rotor spin='cw' diameter='1' cp='1'><table name='C_THRUST' \
                 file='p.csv'/></rotor></default><rotor site='s'/>";
    let model = format!(
        "<mujoco><aerial version='1'>{block}</aerial><worldbody><replicate count='20'>\
         <site name='s'/></replicate></worldbody></mujoco>"
    );
    let files = Memory::new().with("m/main.xml", &*model).with("m/p.csv", rows);
    assert_eq!(load(&files).unwrap().model.curve_points().len(), 20 * (1000 + 1));
    let files = files.with("m/main.xml", model.replace("'20'", "'5000'"));
    let error = load(&files).unwrap_err().to_string();
    assert!(error.contains("the tables of all rotors have more than 4194304 rows"), "{error}");
    // Some hundred milliseconds in a debug build.
    assert!(start.elapsed().as_secs() < 30, "{:?}", start.elapsed());
}

/// Without room, no rotor may copy a large table again.
#[test]
fn many_rotors_with_a_large_table_are_one_mistake() {
    let start = std::time::Instant::now();
    let mut rows = String::new();
    for row in 0..200_000 {
        writeln!(rows, "{row} 1").unwrap();
    }
    let tables = "<table name='C_THRUST' file='p.csv'/><table name='C_POWER' file='p.csv'/>";
    // Rotors without a place are never built, but their tables are read.
    for rotor in ["<rotor actuator='a'/>", "<rotor/>"] {
        let block = format!(
            "<default><rotor spin='cw' diameter='1'>{tables}</rotor></default>{}",
            rotor.repeat(5000)
        );
        let error = load(&with_block(&block).with("m/p.csv", &*rows)).unwrap_err().to_string();
        assert_eq!(error.matches("the tables of all rotors have more").count(), 1, "{error}");
    }
    // Copying all would take minutes in a debug build.
    assert!(start.elapsed().as_secs() < 30, "{:?}", start.elapsed());
}

/// A stronger limit of the current would be lost without a word if a default gives the
/// motor a time constant.
#[test]
fn a_time_constant_does_not_hide_values_of_a_data_sheet() {
    let load = |default: &str, motor: &str| {
        let block = format!(
            "<default><rotor><motor {default}/></rotor></default>\
             <battery name='p' cells='4' capacity='1 Ah'/>\
             <rotor actuator='a' spin='cw' diameter='1' ct='0.1' cp='0.1' inertia='1' battery='p'>\
             <motor {motor}/></rotor>"
        );
        load(&with_block(&block))
    };
    for name in ["current_limit", "no_load_current"] {
        let error = load("time_constant='0.05'", &format!("{name}='10'")).unwrap_err().to_string();
        let text = format!("error: <motor>: '{name}' has no effect without 'kv' and 'resistance'");
        assert!(error.contains(&text) && error.matches("error:").count() == 1, "{error}");
        // What is weaker does not count.
        let loaded = load(&format!("{name}='10'"), "time_constant='0.05'").unwrap();
        assert_eq!(loaded.model.rotors()[0].drive, RotorDrive::Lag(0.05));
        // And `kv` decides anew.
        let motor = format!("{name}='10' kv='90' resistance='0.1'");
        let loaded = load("time_constant='0.05'", &motor).unwrap();
        assert!(matches!(loaded.model.rotors()[0].drive, RotorDrive::Motor { .. }));
    }
}

/// A mistake in a default is one message, not one more for each rotor.
#[test]
fn mistakes_in_defaults_are_told_once() {
    let rotors = "<rotor actuator='a'/><rotor actuator='b'/>";
    for (rotor, expected) in [
        ("diameter='x' ct='1' cp='1'>", "'diameter' needs one number"),
        ("diameter='1' cp='1'><table name='C_THRUST' file='p.csv'/>", "'x' is not a number"),
        ("diameter='1' cp='1'><table name='C_THRUST' file='q.csv'/>", "there is no file"),
        ("diameter='1' ct='1' cp='1'><motor time_constant='-1'/>", "must not be negative"),
    ] {
        let block = format!("<default><rotor spin='cw' {rotor}</rotor></default>{rotors}");
        let error = load(&with_block(&block).with("m/p.csv", "0 x")).unwrap_err().to_string();
        assert!(error.contains(expected) && error.lines().count() == 1, "{error}");
    }
}

/// Values that are possible in a file but not on this earth.
#[test]
fn huge_values_are_refused_or_stop_the_copy() {
    let rotor = "<battery name='p' cells='4' capacity='1 Ah'/><rotor actuator='a' spin='cw' \
                 diameter='1' ct='0.1' cp='0.1' inertia='1' battery='p'><motor kv='1' \
                 resistance='1'/></rotor><drag body='hull' area='1 1 1' cd='1'/>";
    for (name, value) in [
        ("diameter='1'", "diameter='VALUE'"),
        ("ct='0.1'", "ct='VALUE'"),
        ("cp='0.1'", "cp='VALUE'"),
        ("inertia='1'", "inertia='VALUE'"),
        ("kv='1'", "kv='VALUE'"),
        ("resistance='1'", "resistance='VALUE'"),
        ("capacity='1 Ah'", "capacity='VALUE'"),
        ("area='1 1 1'", "area='1 VALUE 1'"),
        ("cd='1'", "cd='VALUE'"),
    ] {
        for size in ["1e-320", "1e-300", "1e-40", "1e40", "1e300"] {
            let block = rotor.replace(name, &value.replace("VALUE", size));
            let loaded = match load(&with_block(&block)) {
                Ok(loaded) => loaded,
                Err(error) => {
                    let error = error.to_string();
                    assert!(error.starts_with("m/main.xml:1:") && error.contains("error: <"));
                    continue;
                }
            };
            let _ = loaded.builder.build::<f32>();
            let mut simulation = Simulation::new(Arc::new(loaded.model), 1).unwrap();
            let mut state = State::new(simulation.model());
            state.controls.fill(1.0);
            simulation.states_mut().store(0, &state).unwrap();
            simulation.settle_rotors().unwrap();
            // It may say that a copy failed.
            let _ = simulation.step(10);
        }
    }
}
