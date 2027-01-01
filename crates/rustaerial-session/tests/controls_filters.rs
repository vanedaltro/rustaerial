//! Filters, controllers, actuators and sensors of control systems in a session.
//! `conformance/references/controls_with_jsbsim.py` compares them with JSBSim step by step. Here
//! they also run in many copies and again after a reset, and sensors measure a flight.

mod common;

use std::fmt::Write as _;
use std::path::Path;
use std::sync::Arc;

use common::systems::{COPIES, aircraft, in_aircraft, systems_work_in_copies};
use common::{load, number, set};
use rustaerial::flight::EarthField;
use rustaerial::format::load_file;
use rustaerial::math::{Real, Vec3};
use rustaerial::model::State;
use rustaerial::sim::Simulation;
use rustaerial_session::{LoadRequest, Session};
use tempfile::tempdir;

const CONFORMANCE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../conformance/jsbsim");

fn channel(components: &str, copies: usize) -> Session {
    let text = format!(
        "<flight_control><property value='2'>own/a</property><channel name='c'>{components}
        </channel></flight_control>"
    );
    aircraft(&text, copies)
}

#[test]
fn copies_are_alike_and_a_reset_begins_anew() {
    systems_work_in_copies(|name| name.starts_with("b-") || name == "actuators.xml");
}

/// What all numbers of an aircraft are after a second, in this number type.
fn flown<T: Real>(path: &Path) -> Vec<f64> {
    let model = load_file(path).unwrap().builder.build::<T>().unwrap();
    let mut simulation = Simulation::new(Arc::new(model), 1).unwrap();
    simulation.step(120).unwrap();
    let mut state = State::new(simulation.model());
    simulation.states().load(0, &mut state).unwrap();
    state.properties.iter().map(|number| number.to_f64()).collect()
}

/// Nothing in them needs the digits that only 64 bits have.
#[test]
fn numbers_with_32_bits_are_enough() {
    let folder = tempdir().unwrap();
    for name in ["b-filters", "b-controllers", "b-linear-actuators", "actuators"] {
        let text = std::fs::read_to_string(format!("{CONFORMANCE}/controls/{name}.xml")).unwrap();
        let path = folder.path().join("a.xml");
        std::fs::write(&path, in_aircraft(text.split_once("?>").unwrap().1)).unwrap();
        let (single, double) = (flown::<f32>(&path), flown::<f64>(&path));
        for (number, (single, double)) in single.into_iter().zip(double).enumerate() {
            let limit = 1e-4 * double.abs().max(1.0);
            assert!((single - double).abs() < limit, "{name}, {number}: {single} {double}");
        }
    }
}

/// The order of a controller goes to a servo that can only give a part of it.
#[test]
fn an_integral_stops_while_the_servo_is_at_its_end() {
    let mut session = channel(
        "<pid name='own/order'><input>own/a</input><kp>0.1</kp><ki>1</ki>
            <trigger>own/servo/saturated</trigger></pid>
        <actuator name='own/servo'><input>own/order</input>
            <clipto><min>-1</min><max>1</max></clipto></actuator>",
        1,
    );
    let integral = |session: &Session| number(session, "own/order/initial-integrator-value", 0);
    session.step(120).unwrap();
    assert_eq!(number(&session, "own/servo", 0), 1.0);
    let stopped = integral(&session);
    for _ in 0..600 {
        session.step(1).unwrap();
        assert_eq!(integral(&session), stopped);
    }
    // It comes back as soon as the input turns. An integral that went on would be at 11 by now.
    session.change(&[set("own/a", "-2", None)]).unwrap();
    session.step(2).unwrap();
    assert!(number(&session, "own/servo", 0) < 1.0);
    // Whoever writes the integral sets it. One step adds -2 times its 1/120 s.
    session.change(&[set("own/order/initial-integrator-value", "0.5", None)]).unwrap();
    session.step(1).unwrap();
    assert!((integral(&session) - (0.5 - 2.0 / 120.0)).abs() < 1e-12);
}

#[test]
fn a_broken_sensor_shows_it() {
    let sensor = "<sensor name='own/s'><input>own/a</input><drift_rate>1</drift_rate></sensor>";
    let mut session = channel(sensor, 2);
    session.step(3).unwrap();
    // Three steps and the two runs at the start.
    let value = 2.0 + 5.0 / 120.0;
    assert!((number(&session, "own/s", 0) - value).abs() < 1e-12);
    for (fault, shown) in [("fail_low", -1e38), ("fail_high", 1e38)] {
        let name = format!("own/s/malfunction/{fault}");
        session.change(&[set(&name, "1", Some(1))]).unwrap();
        assert_eq!(session.step(1).unwrap().failures.len(), 0);
        assert_eq!(number(&session, "own/s", 1), shown);
        session.change(&[set(&name, "0", Some(1))]).unwrap();
    }
    session.step(1).unwrap();
    let before = number(&session, "own/s", 1);
    assert_eq!(number(&session, "own/s", 0), before);
    session.change(&[set("own/s/malfunction/fail_stuck", "1", Some(1))]).unwrap();
    session.step(30).unwrap();
    assert_eq!(number(&session, "own/s", 1), before);
    assert!((number(&session, "own/s", 0) - before - 0.25).abs() < 1e-12);
}

/// The random numbers themselves are not those of JSBSim, so this compares what is known of their
/// distribution.
#[test]
fn noise_has_its_distribution() {
    let sensor = |name: &str, variation: &str, distribution: &str| {
        format!(
            "<sensor name='own/{name}'><input>own/a</input>
            <noise variation='{variation}' distribution='{distribution}'>0.5</noise></sensor>"
        )
    };
    let text = sensor("even", "ABSOLUTE", "UNIFORM")
        + &sensor("normal", "ABSOLUTE", "GAUSSIAN")
        + &sensor("share", "PERCENT", "GAUSSIAN");
    let mut session = channel(&text, COPIES);
    let names = ["own/even", "own/normal", "own/share"];
    let mut values = [const { Vec::new() }; 3];
    for _ in 0..2000 {
        session.step(1).unwrap();
        for (values, name) in values.iter_mut().zip(names) {
            values.extend((0..COPIES).map(|copy| number(&session, name, copy) - 2.0));
        }
    }
    // The second moment of a uniform number from -1 to 1 is 1/3 and the fourth one 1/5, and those
    // of a normal one are 1 and 3. A share of 0.5 is 1 if the value is 2.
    for (values, name, size, [second, fourth]) in [
        (&values[0], names[0], 0.5, [1.0 / 3.0, 0.2]),
        (&values[1], names[1], 0.5, [1.0, 3.0]),
        (&values[2], names[2], 1.0, [1.0, 3.0]),
    ] {
        assert_eq!(values.len(), 22_000);
        let moment = |power: i32| {
            values.iter().map(|value| (value / size).powi(power)).sum::<f64>() / 22_000.0
        };
        // The fourth power of a normal number has a standard deviation of 9.8, and the mean of
        // 22,000 of them one of 0.07.
        assert!(moment(1).abs() < 0.03, "{name}: {}", moment(1));
        assert!((moment(2) - second).abs() < 0.04, "{name}: {}", moment(2));
        assert!((moment(4) - fourth).abs() < 0.1 * fourth, "{name}: {}", moment(4));
        // No two copies have the same numbers, and no two steps.
        assert_ne!(values[0], values[1], "{name}");
        assert_ne!(values[0], values[COPIES], "{name}");
    }
    assert!(values[0].iter().all(|value| value.abs() <= 0.5));
    assert!(values[1][0] * 2.0 != values[2][0], "two sensors have the same noise");
}

/// Turns a vector from axes into those that are turned from them by yaw, pitch and roll.
fn turned([roll, pitch, yaw]: [f64; 3], Vec3 { x, y, z }: Vec3<f64>) -> Vec3<f64> {
    let (sin, cos) = yaw.sin_cos();
    let (x, y) = (x * cos + y * sin, y * cos - x * sin);
    let (sin, cos) = pitch.sin_cos();
    let (x, z) = (x * cos - z * sin, z * cos + x * sin);
    let (sin, cos) = roll.sin_cos();
    Vec3::new(x, y * cos + z * sin, z * cos - y * sin)
}

/// The values of the flight that the sensors below follow from, in the axes of JSBSim: x forward,
/// y right and z down. Summers show them to the test as old as sensors see them.
const SEEN: [&str; 16] = [
    "forces/fbx-total-lbs",
    "forces/fby-total-lbs",
    "forces/fbz-total-lbs",
    "inertia/cg-x-in",
    "inertia/cg-y-in",
    "inertia/cg-z-in",
    "accelerations/pidot-rad_sec2",
    "accelerations/qidot-rad_sec2",
    "accelerations/ridot-rad_sec2",
    "velocities/pi-rad_sec",
    "velocities/qi-rad_sec",
    "velocities/ri-rad_sec",
    "attitude/phi-rad",
    "attitude/theta-rad",
    "attitude/psi-rad",
    "inertia/mass-slugs",
];

/// JSBSim 1.3.3 follows the same formulas to the last digits in the same flight.
#[test]
fn sensors_measure_the_flight() {
    // Roll, pitch and yaw of each sensor, and how it is written.
    let mounts = [
        ([0.0; 3], ""),
        (
            [20.0, -35.0, 110.0],
            "<orientation unit='DEG'><roll>20</roll><pitch>-35</pitch><yaw>110</yaw></orientation>",
        ),
    ];
    let numbers = SEEN.iter().enumerate();
    let mut sensors: Vec<_> = numbers
        .map(|(number, name)| {
            format!("<summer name='see/v{number}'><input>{name}</input></summer>")
        })
        .collect();
    for (mount, (_, orientation)) in mounts.iter().enumerate() {
        for axis in ["X", "Y", "Z"] {
            let own = format!("<axis>{axis}</axis>{orientation}");
            let place = "<location unit='M'><x>0.1</x><y>2</y><z>-0.4</z></location>";
            sensors.push(format!(
                "<gyro name='own/gyro{mount}{axis}'>{own}</gyro>
                <accelerometer name='own/felt{mount}{axis}'>{own}{place}</accelerometer>
                <magnetometer name='own/field{mount}{axis}'>{own}<location/></magnetometer>"
            ));
        }
    }
    let text = std::fs::read_to_string(format!("{CONFORMANCE}/aircraft/mule/mule.xml")).unwrap();
    let text = text.replace(
        "</flight_control>",
        &format!("<channel name='sensors'>{}</channel></flight_control>", sensors.concat()),
    );
    let folder = tempdir().unwrap();
    let system = folder.path().join("systems/trim.xml");
    std::fs::create_dir_all(system.parent().unwrap()).unwrap();
    std::fs::copy(format!("{CONFORMANCE}/systems/trim.xml"), system).unwrap();
    let path = folder.path().join("aircraft/mule/mule.xml");
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    std::fs::write(&path, text).unwrap();

    let mut session = load(&LoadRequest::file(&path));
    assert!(session.warnings().is_empty(), "{:?}", session.warnings());
    session
        .change(&[
            set("body/mule/angular_velocity", "0.3 -0.4 0.5", None),
            set("body/mule/velocity", "25 2 -1", None),
            set("position/h-sl-ft", "3000", None),
            set("fcs/elevator-cmd-norm", "0.5", None),
        ])
        .unwrap();
    for (year, steps) in [(2025.0, 40), (2027.5, 3)] {
        session.change(&[set("earth/year", &year.to_string(), None)]).unwrap();
        // The place of the aircraft is at latitude and longitude zero.
        let location = rustaerial::model::Location { altitude: 914.4, ..Default::default() };
        let field = EarthField::new(year).at(&location) * 1e9;
        for step in 0..steps {
            session.step(1).unwrap();
            let seen = |number: usize| common::number(&session, &format!("see/v{number}"), 0);
            let vector = |first: usize| Vec3::new(seen(first), seen(first + 1), seen(first + 2));
            let [force, center, turning, angular, attitude] = [0, 3, 6, 9, 12].map(vector);
            // From the centre of mass to the sensor, in ft. The drawing has x aft and z up.
            let arm = (Vec3::new(0.1, 2.0, -0.4) * (1.0 / 0.0254) - center) * (1.0 / 12.0);
            let arm = Vec3::new(-arm.x, arm.y, -arm.z);
            let felt =
                force * (1.0 / seen(15)) + turning.cross(arm) + angular.cross(angular.cross(arm));
            let field = turned(attitude.to_array(), field);
            for (mount, (angles, _)) in mounts.iter().enumerate() {
                let angles = angles.map(f64::to_radians);
                for (name, expected, limit) in [
                    ("gyro", angular, 1e-12),
                    ("felt", felt, 1e-10),
                    // The aircraft flies up to 20 m, in which the field changes by less.
                    ("field", field, 2.0),
                ] {
                    let shown = ["X", "Y", "Z"].map(|axis| {
                        common::number(&session, &format!("own/{name}{mount}{axis}"), 0)
                    });
                    let off =
                        (Vec3::new(shown[0], shown[1], shown[2]) - turned(angles, expected)).norm();
                    assert!(off < limit, "{name}{mount} in step {step} of {year}: {off}");
                }
            }
            assert!(angular.norm() > 0.1 && felt.norm() > 1.0);
        }
    }
}

/// A delay in seconds lasts as long with every timestep, although each has another number of
/// steps to remember.
#[test]
fn a_delay_lasts_as_long_with_another_timestep() {
    let text = in_aircraft(
        "<flight_control><property>own/a</property><channel name='c'>
         <actuator name='own/late'><input>own/a</input><delay>0.1</delay></actuator>
         <summer name='own/after'><input>own/late</input></summer></channel></flight_control>",
    );
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.xml");
    std::fs::write(&path, text).unwrap();
    for rate in [60_u32, 120, 480, 960] {
        let step = 1.0 / f64::from(rate);
        // Also when it is changed later and back again.
        let mut session = load(&LoadRequest::file(&path));
        for other in [0.01, step] {
            session.change(&[set("simulation/timestep", &other.to_string(), None)]).unwrap();
        }
        session.step(1).unwrap();
        session.change(&[set("own/a", "1", None)]).unwrap();
        let steps = (1..=rate).find(|_| {
            session.step(1).unwrap();
            number(&session, "own/after", 0) != 0.0
        });
        assert_eq!(steps, Some(rate / 10), "{rate}");
        assert_eq!(number(&session, "own/late", 0), 1.0);
    }
    // Many at once, and those in steps stay as they are. Each has to keep its own memory.
    let mut delays = String::new();
    for number in 1..=40_u32 {
        let (kind, delay) = if number % 4 == 0 {
            ("frames", f64::from(number))
        } else {
            ("time", 0.01 * f64::from(41 - number))
        };
        write!(
            delays,
            "<actuator name='own/d{number}'><input>own/a</input>
             <delay type='{kind}'>{delay}</delay></actuator>"
        )
        .unwrap();
    }
    let many = in_aircraft(&format!(
        "<flight_control><property>own/a</property><channel name='c'>{delays}</channel>
         </flight_control>"
    ));
    let file = folder.path().join("b.xml");
    std::fs::write(&file, many).unwrap();
    let mut session = load(&LoadRequest::file(&file));
    // A little less than 5 ms, so that rounding leaves no delay one step short.
    session.change(&[set("simulation/timestep", "0.00499999", None)]).unwrap();
    session.step(1).unwrap();
    session.change(&[set("own/a", "1", None)]).unwrap();
    let mut first = [0; 41];
    for step in 1..=100 {
        session.step(1).unwrap();
        for (index, first) in (1..).zip(&mut first[1..]) {
            if *first == 0 && number(&session, &format!("own/d{index}"), 0) != 0.0 {
                *first = step;
            }
        }
    }
    for (index, first) in (1..).zip(&first[1..]) {
        let steps = if index % 4 == 0 { index } else { 2 * (41 - index) };
        assert_eq!(*first, steps, "delay {index}");
    }
    // No step is so short that it takes all memory.
    let mut session = load(&LoadRequest::file(&path));
    let error = session.change(&[set("simulation/timestep", "1e-9", None)]).unwrap_err();
    let text = error.to_string();
    assert!(text.contains("the delays of its control system would need"), "{text}");
    session.step(1).unwrap();
}
