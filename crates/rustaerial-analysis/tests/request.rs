//! Requests by names are the same as what a Rust program writes.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use rustaerial_analysis::linear::{Linearization, Linearizer};
use rustaerial_analysis::modes::Mode;
use rustaerial_analysis::request::{
    AxisRequest, Kind, LinearRequest, Prefer, SweepRequest, TrimRequest, Wanted,
};
use rustaerial_analysis::{
    Control, Evaluator, Flight, Found, Measure, Number, Preference, Trim, TrimError, Trimmer,
};
use rustaerial_format::{Loaded, Loader};
use rustaerial_model::State;
use rustaerial_model::aircraft::AircraftSpec;

const COMMANDS: &str = include_str!("../../../conformance/references/trim_cases/commands.xml");

fn path(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name)
}

struct Vehicle {
    evaluator: Evaluator<f64>,
    loaded: Loaded,
    start: State<f64>,
}

impl Vehicle {
    fn new(loaded: Loaded, height: f64) -> Self {
        let model = Arc::new(loaded.builder.build().expect("it builds"));
        let mut start = State::new(&*model);
        start.positions[2] = height;
        let evaluator = Evaluator::new(model).with_names(loaded.builder.aircraft());
        Self { evaluator, loaded, start }
    }

    fn load(name: &str, height: f64) -> Self {
        Self::new(Loader::new().load_file(path(name)).expect("it loads"), height)
    }

    fn spec(&self) -> &AircraftSpec {
        &self.loaded.builder.aircraft()[0]
    }

    fn solve(&self, trim: &Trim) -> Found {
        let trimmer = Trimmer::with_evaluator(self.evaluator.clone(), trim);
        trimmer.expect("it is possible").find(&self.start).expect("the start is right")
    }

    fn ask(&self, request: &TrimRequest) -> Found {
        self.solve(&request.trim(&self.evaluator, &self.start).expect("the names are right"))
    }

    fn refuse(&self, request: &TrimRequest) -> String {
        let trim = request.trim(&self.evaluator, &self.start);
        let asked = |trim: Trim| Trimmer::with_evaluator(self.evaluator.clone(), &trim).map(drop);
        trim.and_then(asked).expect_err("it is wrong").to_string()
    }
}

fn same(one: &Found, other: &Found) {
    assert!(one.is_steady(), "{one}");
    assert_eq!((&one.unknowns, &one.state), (&other.unknowns, &other.state));
}

fn given<const N: usize>(numbers: [(&str, f64); N]) -> [(&str, Wanted); N] {
    numbers.map(|(name, value)| (name, Wanted::Given(value)))
}

#[test]
fn a_multirotor_hovers_flies_and_turns_by_names() {
    let drone = Vehicle::load("quadrotor.xml", 1.0);
    let model = drone.evaluator.model();
    let flights = [
        (TrimRequest::default(), Flight::hover()),
        (TrimRequest::flight(given([("speed", 8.0)])), Flight::level(8.0)),
        (
            TrimRequest::flight(given([("speed", 8.0), ("climb_angle", 0.1)])),
            Flight::climb(8.0, 0.1),
        ),
        (
            TrimRequest::flight(given([("speed", 8.0), ("bank", 0.3)])),
            Flight::banked_turn(8.0, 0.3),
        ),
        (TrimRequest::flight(given([("speed", 8.0), ("turn-rate", 0.3)])), Flight::turn(8.0, 0.3)),
    ];
    for (request, flight) in flights {
        same(&drone.ask(&request), &drone.solve(&Trim::new(model, 1, flight)));
    }
}

#[test]
fn joints_servos_and_the_least_power_have_names() {
    let plane = Vehicle::load("tilt_rotor.xml", 20.0);
    let model = plane.evaluator.model();
    let numbers = [("speed", Wanted::Given(7.0)), ("tilt_servo", Wanted::Between(-0.3, 1.5))];
    let request = TrimRequest { prefer: Prefer::Power, ..TrimRequest::flight(numbers) };
    let least = plane.ask(&request);
    let mut trim = Trim::new(model, 1, Flight::level(7.0));
    let servo = trim.controls.last_mut().expect("there are five");
    servo.value = Number::free(0.0, -0.3, 1.5);
    trim.preference = Preference::Least(Measure::Power);
    same(&least, &plane.solve(&trim));
    assert!(least.is_best && least.power < plane.ask(&TrimRequest::flight([numbers[0]])).power);

    // Something holds the joint instead, by either of its names.
    let tilt = least.value("joint tilt").expect("it rests");
    for name in ["tilt", "joint tilt"] {
        let held = plane.ask(&TrimRequest::flight(given([("speed", 7.0), (name, tilt)])));
        assert!(held.is_steady() && held.value("force on joint tilt").is_some(), "{held}");
        assert!((held.power - least.power).abs() < 0.01 * least.power, "{}", held.power);
    }
}

#[test]
fn aircraft_move_the_commands_that_nothing_else_writes() {
    // Without a control system these are the surfaces themselves.
    let sailplane = Vehicle::load("aircraft/sailplane/sailplane.xml", 300.0);
    let glide = TrimRequest { kind: Kind::Glide, ..TrimRequest::flight(given([("speed", 25.0)])) };
    let found = sailplane.ask(&glide);
    assert!(found.is_steady(), "{found}");
    for name in ["fcs/elevator-pos-rad", "fcs/left-aileron-pos-rad", "fcs/rudder-pos-rad"] {
        assert!(found.value(name).is_some(), "{name}: {found:?}");
    }

    // The autopilot moves all surfaces, so it is told what to hold, and finds them by itself.
    let courier = Vehicle::load("aircraft/courier/courier.xml", 100.0);
    let holds = [
        ("speed", Wanted::Given(16.0)),
        ("sideslip", Wanted::Between(-0.2, 0.2)),
        ("hold/pitch-rad", Wanted::Between(-1.0, 1.0)),
        ("hold/roll-rad", Wanted::Between(-1.0, 1.0)),
        ("hold/speed-fps", Wanted::Between(0.0, 100.0)),
        ("hold/throttle/initial-integrator-value", Wanted::Between(0.0, 1.0)),
    ];
    let found = courier.ask(&TrimRequest::flight(holds));
    assert!(found.is_steady(), "{found}");
    assert!(found.value("fcs/elevator-pos-rad").is_none());
    assert!((found.value("hold/speed-fps").expect("it is free") - 16.0 / 0.3048).abs() < 1e-3);
}

/// Our aircraft with surfaces that follow the commands of a pilot.
fn commanded() -> Vehicle {
    let path = path("aircraft/courier/courier.xml");
    let text = std::fs::read_to_string(&path).expect("it is there");
    let (before, rest) = text.split_once("<flight_control").expect("it has one");
    let rest = rest.split_once("</flight_control>").expect("it has an end").1;
    let text = format!("{before}{COMMANDS}{rest}");
    let loaded = Loader::new().load_text(&text, path.to_str().expect("it is text"));
    Vehicle::new(loaded.expect("it loads"), 300.0)
}

#[test]
fn modes_of_jsbsim_begin_with_the_given_flight() {
    let plane = commanded();
    let model = plane.evaluator.model();
    // By the commands of the pilot, with all four of them found.
    let level = plane.ask(&TrimRequest::flight(given([("speed", 18.0)])));
    assert!(level.is_steady(), "{level}");
    for name in ["elevator", "aileron", "rudder", "throttle"] {
        assert!(level.value(&format!("fcs/{name}-cmd-norm")).is_some(), "{level:?}");
    }

    let mut flying = plane.start.clone();
    flying.velocities[0] = 18.0;
    for (kind, mode) in [(Kind::Longitudinal, Mode::Longitudinal), (Kind::Full, Mode::Full)] {
        let request = TrimRequest { kind, ..TrimRequest::flight(given([("speed", 18.0)])) };
        let trim = mode.trim(model, 0, plane.spec(), &flying).expect("it fits");
        let (named, direct) = (plane.ask(&request), plane.solve(&trim));
        assert!(named.is_steady() && direct.is_steady(), "{named}");
        for (one, other) in named.unknowns.iter().zip(&direct.unknowns) {
            assert_eq!(one.name, other.name);
            assert!((one.value - other.value).abs() < 1e-6, "{} {}", one.value, other.value);
        }
    }
    let turn = TrimRequest {
        kind: Kind::Turn,
        ..TrimRequest::flight(given([("speed", 18.0), ("bank", 0.3)]))
    };
    let turn = plane.ask(&turn);
    assert!(turn.is_steady() && turn.state.velocities[5] < -0.05, "{turn}");
    let pull = TrimRequest {
        kind: Kind::PullUp,
        ..TrimRequest::flight(given([("speed", 18.0), ("load factor", 1.5)]))
    };
    let pull = plane.ask(&pull);
    assert!(pull.is_steady(), "{pull}");
    let mut evaluator = plane.evaluator.clone();
    evaluator.accelerations(&pull.state).expect("it fits");
    let load = evaluator.measure(&pull.state, 1, &Measure::LoadFactor);
    assert!((load - 1.5).abs() < 0.02, "{load}");
}

#[test]
fn a_vehicle_stands_on_the_ground() {
    let drone = Vehicle::load("quadrotor.xml", 0.2);
    let found = drone.ask(&TrimRequest { kind: Kind::Ground, ..TrimRequest::default() });
    assert!(found.is_steady(), "{found}");
    assert!(found.state.controls.iter().all(|control| *control == 0.0));
    assert!(found.value("height").is_some_and(|height| height < 0.1), "{found:?}");
}

#[test]
fn the_speed_can_be_that_of_an_instrument_or_above_the_ground() {
    let mut glider = Vehicle::load("aircraft/sailplane/sailplane.xml", 3000.0);
    glider.start.variation.wind.x = -5.0;
    let speed = |speed_of: &str| {
        let text =
            format!(r#"{{"kind": "glide", "numbers": {{"speed": 25}}, "speed_of": "{speed_of}"}}"#);
        let found = glider.ask(&serde_json::from_str(&text).expect("it is a request"));
        assert!(found.is_steady(), "{found}");
        let mut evaluator = glider.evaluator.clone();
        evaluator.accelerations(&found.state).expect("it fits");
        [Measure::Airspeed, Measure::GroundSpeed]
            .map(|own| evaluator.measure(&found.state, 1, &own))
    };
    let [air, _] = speed("air");
    assert!((air - 25.0).abs() < 1e-9, "{air}");
    let [air, ground] = speed("ground");
    assert!((ground - 25.0).abs() < 1e-9 && air > 29.0, "{air} {ground}");
    // By hand with the density of the standard atmosphere at 3000 m, and hardly any Mach number.
    let [air, _] = speed("calibrated-air");
    let by_hand = 25.0 * (1.225_f64 / 0.909_12).sqrt();
    assert!((air - by_hand).abs() < 2e-3 * by_hand, "{air} {by_hand}");
}

#[test]
fn a_request_is_plain_data() {
    let text =
        r#"{"kind": "flight", "numbers": {"speed": 7, "tilt_servo": [0, 1.5]}, "prefer": "power"}"#;
    let request: TrimRequest = serde_json::from_str(text).expect("it is a request");
    let numbers = [("speed", Wanted::Given(7.0)), ("tilt_servo", Wanted::Between(0.0, 1.5))];
    let expected = TrimRequest { prefer: Prefer::Power, ..TrimRequest::flight(numbers) };
    assert_eq!(request, expected);
    let again = serde_json::to_string(&request).expect("it is data");
    assert_eq!(serde_json::from_str::<TrimRequest>(&again).expect("it is one"), request);
    assert!(serde_json::from_str::<TrimRequest>(r#"{"speed": 7}"#).is_err());
}

#[test]
fn wrong_requests_say_what_there_is() {
    let plane = Vehicle::load("tilt_rotor.xml", 20.0);
    let flight = |name, wanted| TrimRequest::flight([(name, wanted)]);
    let text = plane.refuse(&flight("sped", Wanted::Given(1.0)));
    for name in
        ["'sped'", "speed", "climb angle", "front_left", "joint tilt", "value of the aircraft"]
    {
        assert!(text.contains(name), "{name}: {text}");
    }
    assert!(plane.refuse(&flight("speed", Wanted::Given(-3.0))).contains("never negative"));
    assert!(plane.refuse(&flight("speed", Wanted::Given(f64::NAN))).contains("'speed'"));
    assert!(plane.refuse(&flight("speed", Wanted::Between(3.0, 1.0))).contains("'speed'"));
    assert!(plane.refuse(&flight("tilt_servo", Wanted::Between(f64::NAN, 1.0))).contains("tilt"));
    let other = TrimRequest { vehicle: "arm".into(), ..TrimRequest::default() };
    assert!(plane.refuse(&other).contains("there are: hull"));
    let pull = TrimRequest { kind: Kind::PullUp, ..flight("speed", Wanted::Given(9.0)) };
    assert!(plane.refuse(&pull).contains("load factor"));
    let drone = Vehicle::load("quadrotor.xml", 1.0);
    let mode = TrimRequest { kind: Kind::Full, ..flight("speed", Wanted::Given(9.0)) };
    assert!(drone.refuse(&mode).contains("modes of JSBSim"));
}

#[test]
fn linear_models_choose_by_names() {
    let drone = Vehicle::load("quadrotor.xml", 1.0);
    let trim = TrimRequest::default().trim(&drone.evaluator, &drone.start).expect("it is right");
    let found = drone.solve(&trim);
    let ask = |request: &LinearRequest| request.run(&drone.evaluator, Some(&trim), &found.state);
    let whole = ask(&LinearRequest::default()).expect("it has one");
    let model = drone.evaluator.model();
    let direct = Linearizer::new(Arc::clone(model), &Linearization::new(model));
    let direct = direct.expect("it is right").at(&found.state).expect("it has one");
    assert_eq!(whole, direct);

    let words = |names: &[&str]| names.iter().map(|name| (*name).to_owned()).collect::<Vec<_>>();
    let request = LinearRequest {
        states: words(&["tilt up", "pitch rate"]),
        inputs: words(&["m1"]),
        outputs: words(&["pitch", "pitch rate"]),
        ..LinearRequest::default()
    };
    let part = ask(&request).expect("the names are right");
    assert_eq!((part.a.rows(), part.b.columns(), part.c.rows()), (2, 1, 2));
    assert!((part.c[(0, 0)] - 1.0).abs() < 1e-9 && part.c[(1, 1)] == 1.0, "{:?}", part.c);
    // Over steps it has what is remembered too, and that can be chosen.
    let steps = LinearRequest { steps: 5, ..LinearRequest::default() };
    let steps = ask(&steps).expect("it has one");
    assert_eq!(steps.timestep, Some(5.0 * model.options().timestep));
    let rotors = steps.states.iter().filter(|state| state.name.starts_with("speed of rotor"));
    assert_eq!(rotors.count(), 4);

    for (request, name) in [
        (LinearRequest { states: words(&["tilt"]), ..LinearRequest::default() }, "'tilt'"),
        (LinearRequest { inputs: words(&["m9"]), ..LinearRequest::default() }, "'m9'"),
        (LinearRequest { outputs: words(&["pich"]), ..LinearRequest::default() }, "'pich'"),
    ] {
        let text = ask(&request).expect_err("there is no such name").to_string();
        assert!(text.contains(name) && text.contains("there are: "), "{text}");
    }
}

#[test]
fn integrals_of_an_autopilot_that_is_off_are_left_out() {
    let courier = Vehicle::load("aircraft/courier/courier.xml", 100.0);
    let ask = |is_on: f64| {
        let mut state = courier.start.clone();
        state.velocities[0] = 16.0;
        for name in ["hold/pitch-is-on", "hold/speed-is-on"] {
            let switch = Control::property(courier.evaluator.model(), 0, courier.spec(), name);
            switch.expect("it is there").write(&mut state, is_on);
        }
        let request = LinearRequest::default();
        let linear = request.run(&courier.evaluator, None, &state).expect("it has one");
        linear.states.iter().filter(|state| state.name.contains("integrator")).count()
    };
    assert_eq!((ask(1.0), ask(0.0)), (2, 0));
}

fn axis(name: &str, values: impl IntoIterator<Item = f64>) -> AxisRequest {
    AxisRequest { name: name.into(), values: values.into_iter().collect() }
}

#[test]
fn a_sweep_by_names_has_the_trims_of_its_points() {
    let drone = Vehicle::load("quadrotor.xml", 1.0);
    let request = SweepRequest {
        // The axis counts, by whatever name.
        trim: TrimRequest::flight(given([("turn rate", 0.2), ("speed", 99.0)])),
        axes: vec![axis("speed", [0.0, 2.0, 4.0]), axis("climb_angle", [0.0, 0.1])],
    };
    let map = request.run(&drone.evaluator, 3, &drone.start).expect("it runs");
    assert_eq!(map.points().len(), 6);
    assert_eq!(map.axes()[1].name, "climb angle");
    for point in map.points() {
        let numbers =
            [("speed", point.values[0]), ("climb angle", point.values[1]), ("turn rate", 0.2)];
        let alone = drone.ask(&TrimRequest::flight(given(numbers)));
        assert!(point.found.is_steady() && alone.is_steady(), "{}", point.found);
        for (one, other) in point.found.unknowns.iter().zip(&alone.unknowns) {
            assert!((one.value - other.value).abs() < 1e-6, "{one:?} {other:?}");
        }
    }
    let refuse = |axes: Vec<AxisRequest>| {
        let request = SweepRequest { axes, ..SweepRequest::default() };
        request.run(&drone.evaluator, 1, &drone.start).expect_err("it is wrong").to_string()
    };
    assert!(refuse(Vec::new()).contains("at least one number"));
    assert!(refuse(vec![axis("turn rate", [0.0]), axis("turn-rate", [1.0])]).contains("twice"));
    assert!(refuse(vec![axis("sped", [0.0])]).contains("at sped 0: no number is called 'sped'"));
}

#[test]
fn a_number_has_one_value_whatever_its_name() {
    let plane = Vehicle::load("tilt_rotor.xml", 20.0);
    let tilts = [0.0, 0.3];
    // The axis replaces the same number by either name.
    let sweep = |common: &str, over: &str| {
        let request = SweepRequest {
            trim: TrimRequest::flight(given([("speed", 7.0), (common, 0.9)])),
            axes: vec![axis(over, tilts)],
        };
        let map = request.run(&plane.evaluator, 2, &plane.start).expect("it runs");
        map.points().iter().map(|point| point.found.power).collect::<Vec<_>>()
    };
    let alone = tilts.map(|tilt| {
        plane.ask(&TrimRequest::flight(given([("speed", 7.0), ("joint tilt", tilt)]))).power
    });
    for powers in [sweep("joint tilt", "tilt"), sweep("tilt", "joint tilt"), sweep("tilt", "tilt")]
    {
        for (power, alone) in powers.iter().zip(alone) {
            assert!((power - alone).abs() < 1e-6 * alone, "{powers:?} {alone}");
        }
    }
    let text = plane.refuse(&TrimRequest::flight(given([("joint tilt", 0.3), ("tilt", 0.9)])));
    assert!(text.contains("'joint tilt' and 'tilt' are two names"), "{text}");
    let text = plane.refuse(&TrimRequest::flight(given([("turn rate", 0.3), ("turn-rate", 0.9)])));
    assert!(text.contains("two names for the same number"), "{text}");
    let twice = SweepRequest {
        axes: vec![axis("joint tilt", tilts), axis("tilt", tilts)],
        ..SweepRequest::default()
    };
    let error = twice.run(&plane.evaluator, 1, &plane.start).expect_err("it is wrong");
    assert!(error.to_string().contains("two names for the same number"), "{error}");
}

#[test]
fn modes_need_one_value_for_what_they_keep() {
    let plane = commanded();
    let ask = |name, wanted| {
        let numbers = [("speed", Wanted::Given(18.0)), (name, wanted)];
        plane.refuse(&TrimRequest { kind: Kind::Longitudinal, ..TrimRequest::flight(numbers) })
    };
    let text = ask("speed", Wanted::Between(15.0, 20.0));
    assert!(text.contains("does not look for 'speed'"), "{text}");
    let text = ask("bank", Wanted::Between(-0.1, 0.1));
    assert!(text.contains("does not look for 'bank'"), "{text}");
}

#[test]
fn a_model_over_steps_that_is_too_large_says_what_to_do() {
    let body = |number: usize| {
        format!(
            r#"<body pos="0 {number} 1"><freejoint/><inertial pos="0 0 0" mass="1"
               diaginertia="1 1 1"/></body>"#
        )
    };
    let bodies: String = (0..51).map(body).collect();
    let text = format!("<mujoco><worldbody>{bodies}</worldbody></mujoco>");
    let many = Vehicle::new(Loader::new().load_text(&text, "many.xml").expect("it loads"), 1.0);
    let request =
        LinearRequest { steps: 1, states: vec!["height".into()], ..LinearRequest::default() };
    let error = request.run(&many.evaluator, None, &many.start).expect_err("it is too large");
    let error = error.to_string();
    assert!(
        error.contains("all 612 of the whole model") && error.contains("continuous time"),
        "{error}"
    );
}

type Work<'a> = Box<dyn Fn(&Evaluator<f64>) -> Result<(), TrimError> + 'a>;

#[test]
fn no_point_of_a_sweep_needs_more_power_than_a_trim_alone() {
    // With little speed the wing helps most just before the stall, and beyond it there is another
    // best place, which gets worse and worse with more speed.
    let plane = Vehicle::load("tilt_rotor.xml", 20.0);
    let speeds = (0..=20).map(f64::from);
    let trim = TrimRequest {
        prefer: Prefer::Power,
        ..TrimRequest::flight([("tilt_servo", Wanted::Between(0.0, 1.6))])
    };
    let sweep = SweepRequest { trim: trim.clone(), axes: vec![axis("speed", speeds)] };
    let map = sweep.run(&plane.evaluator, 4, &plane.start).expect("it runs");
    for point in map.points() {
        let mut alone = trim.clone();
        alone.numbers.insert("speed".into(), Wanted::Given(point.values[0]));
        let alone = plane.ask(&alone);
        assert!(point.found.is_steady() && alone.is_steady(), "{:?}", point.values);
        let (power, alone) = (point.found.power, alone.power);
        assert!(power < 1.0001 * alone, "{:?}: {power} and {alone}", point.values);
    }
}

#[test]
fn everything_ends_when_it_is_told_to() {
    let plane = Vehicle::load("tilt_rotor.xml", 20.0);
    let trim = TrimRequest::flight(given([("speed", 7.0)]));
    let sweep = SweepRequest { trim: trim.clone(), axes: vec![axis("speed", [5.0, 7.0, 9.0])] };
    let found = plane.ask(&trim);
    let [continuous, steps] =
        [0, 50].map(|steps| LinearRequest { steps, ..LinearRequest::default() });
    let work: [Work<'_>; 4] = [
        Box::new(|evaluator| {
            let trim = trim.trim(evaluator, &plane.start)?;
            Trimmer::with_evaluator(evaluator.clone(), &trim)?.find(&plane.start).map(drop)
        }),
        Box::new(|evaluator| sweep.run(evaluator, 2, &plane.start).map(drop)),
        Box::new(|evaluator| continuous.run(evaluator, None, &found.state).map(drop)),
        Box::new(|evaluator| steps.run(evaluator, None, &found.state).map(drop)),
    ];
    for work in work {
        for most in [0, 5] {
            let asked = Arc::new(AtomicUsize::new(0));
            let counted = Arc::clone(&asked);
            let mut evaluator = plane.evaluator.clone();
            evaluator.stop_when(move || counted.fetch_add(1, Ordering::Relaxed) >= most);
            let error = work(&evaluator).expect_err("it was stopped");
            assert!(error.is_stop(), "{error}");
        }
        let mut evaluator = plane.evaluator.clone();
        evaluator.stop_when(|| false);
        work(&evaluator).expect("nothing stops it");
    }
}
