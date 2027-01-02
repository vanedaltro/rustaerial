//! The modes of JSBSim as settings of our trim.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use rustaerial_analysis::modes::{Mode, Move, Vanish};
use rustaerial_analysis::{
    Axes, Control, Evaluator, Flight, Found, Measure, Number, Outcome, Preference, SpeedOf, Trim,
    Trimmer,
};
use rustaerial_format::{Loaded, Loader, load_file};
use rustaerial_math::{Quat, Vec3};
use rustaerial_model::{Model, State};

/// What moves the surfaces by the commands that the modes move.
const COMMANDS: &str = include_str!("../../../conformance/references/trim_cases/commands.xml");

fn path(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(name)
}

/// One of our aircraft with surfaces that follow the commands, whatever control system it had.
fn commanded(name: &str) -> Loaded {
    let path = path(&format!("examples/aircraft/{name}/{name}.xml"));
    let text = std::fs::read_to_string(&path).expect("it is there");
    let (before, rest) = match text.split_once("<flight_control") {
        Some((before, rest)) => {
            (before, rest.split_once("</flight_control>").expect("it has an end").1)
        }
        None => text.split_at(text.find("<aerodynamics>").expect("it flies")),
    };
    let text = format!("{before}{COMMANDS}{rest}");
    Loader::new().load_text(&text, path.to_str().expect("it is text")).expect("it loads")
}

struct Aircraft {
    model: Arc<Model<f64>>,
    loaded: Loaded,
}

impl Aircraft {
    fn new(loaded: Loaded) -> Self {
        Self { model: Arc::new(loaded.builder.build().expect("it builds")), loaded }
    }

    /// Flies along x with this speed, climb, angle of attack and bank.
    fn flying(&self, [speed, climb, attack, bank]: [f64; 4]) -> State<f64> {
        let mut state = State::new(&self.model);
        let about = |x, y, angle| Quat::from_axis_angle(Vec3::new(x, y, 0.0), angle);
        let attitude = about(0.0, 1.0, -climb - attack) * about(1.0, 0.0, bank);
        state.positions[2] = 300.0;
        state.positions[3..7].copy_from_slice(&attitude.to_array());
        state.velocities[0] = speed * climb.cos();
        state.velocities[2] = speed * climb.sin();
        state
    }

    fn ask(&self, mode: &Mode, start: &State<f64>) -> Found {
        let spec = &self.loaded.builder.aircraft()[0];
        let trim = mode.trim(&self.model, 0, spec, start).expect("the mode fits");
        let mut trimmer = Trimmer::new(Arc::clone(&self.model), &trim).expect("it is possible");
        trimmer.find(start).expect("the start is right")
    }

    fn refuse(&self, mode: &Mode, start: &State<f64>) -> String {
        let spec = &self.loaded.builder.aircraft()[0];
        mode.trim(&self.model, 0, spec, start).expect_err("it is wrong").to_string()
    }

    fn measure(&self, found: &Found, measure: &Measure) -> f64 {
        let mut evaluator = Evaluator::new(Arc::clone(&self.model));
        evaluator.accelerations(&found.state).expect("it fits");
        evaluator.measure(&found.state, 1, measure)
    }

    fn property(&self, found: &Found, name: &str) -> f64 {
        let spec = &self.loaded.builder.aircraft()[0];
        self.measure(found, &Measure::property(0, spec, name).expect("it has this"))
    }
}

fn near(value: f64, right: f64, by: f64) {
    assert!((value - right).abs() <= by, "{value} instead of {right}");
}

fn largest(found: &Found) -> f64 {
    found.left.iter().fold(0.0, |most, left| most.max(left.value.abs()))
}

#[test]
fn a_flight_is_read_from_a_state() {
    let courier = Aircraft::new(commanded("courier"));
    for [speed, climb, track, attack, sideslip, bank] in [
        [16.0, 0.2, 2.5, 0.1, -0.15, 0.7],
        [16.0, -1.2, -3.0, -0.3, 0.2, -2.0],
        // Hanging on its propeller, and upright as well.
        [0.0, 0.0, 1.0, 1.4, 0.0, 0.3],
        [0.0, 0.0, -2.0, -0.2, 0.0, 0.0],
    ] {
        let numbers = [speed, climb, track, attack, sideslip, bank].map(Number::Given);
        let [speed, climb, track, angle_of_attack, sideslip, bank] = numbers;
        let level = Flight::level(0.0);
        let asked = Flight { speed, climb, track, angle_of_attack, sideslip, bank, ..level };
        // A trim writes the flight that it is given, also if nothing can balance it.
        let mut trim = Trim::new(&courier.model, 1, asked);
        trim.axes = Axes { up: true, ..Axes::NONE };
        let mut trimmer = Trimmer::new(Arc::clone(&courier.model), &trim).expect("it is possible");
        let found = trimmer.find(&State::new(&courier.model)).expect("the start is right");
        let seen = Flight::of(&courier.model, &found.state, 1).expect("it flies");
        let pairs = [
            (seen.speed, asked.speed),
            (seen.climb, asked.climb),
            (seen.track, asked.track),
            (seen.angle_of_attack, asked.angle_of_attack),
            (seen.sideslip, asked.sideslip),
            (seen.bank, asked.bank),
        ];
        for (seen, asked) in pairs {
            let (Number::Given(seen), Number::Given(asked)) = (seen, asked) else {
                panic!("{seen:?} is not given")
            };
            near(seen, asked, 1e-12);
        }
    }
    assert!(Flight::of(&courier.model, &State::new(&courier.model), 0).is_err());
    assert!(Flight::of(&courier.model, &State::new(&courier.model), 2).is_err());
}

#[test]
fn straight_flight_is_steady_in_both_modes() {
    let courier = Aircraft::new(commanded("courier"));
    let start = courier.flying([17.0, 0.1, 0.0, 0.0]);
    let long = courier.ask(&Mode::Longitudinal, &start);
    let full = courier.ask(&Mode::Full, &start);
    for found in [&long, &full] {
        assert!(found.is_steady(), "{found}");
        assert!(largest(found) < 1e-8);
        near(courier.measure(found, &Measure::Airspeed), 17.0, 1e-12);
        near(courier.measure(found, &Measure::ClimbRate), 17.0 * 0.1_f64.sin(), 1e-12);
    }
    assert_eq!((long.left.len(), full.left.len()), (3, 6));
    // The motor turns the aircraft, which only the full mode sees.
    assert!(courier.property(&long, "accelerations/pdot-rad_sec2").abs() > 0.1);
    assert!(courier.property(&full, "accelerations/pdot-rad_sec2").abs() < 1e-8);
    let name = "fcs/throttle-cmd-norm";
    near(full.value(name).expect("it moves"), long.value(name).expect("it moves"), 0.01);
    near(courier.property(&full, "aero/beta-rad"), 0.0, 1e-12);
}

#[test]
fn too_slow_for_its_wing_names_what_is_in_the_way() {
    let courier = Aircraft::new(commanded("courier"));
    // Below 8 m/s the wing does not carry it at any angle, and the lift has its most at 0.27.
    let start = courier.flying([6.5, 0.0, 0.1, 0.0]);
    let found = courier.ask(&Mode::Longitudinal, &start);
    assert_eq!(found.outcome, Outcome::NotFound, "{found}");
    let limiting = found.limiting().expect("there is one");
    assert_eq!((limiting.name.as_str(), limiting.limit), ("angle of attack", None), "{found}");
    near(limiting.value, 0.27, 0.01);
    assert!(limiting.peak > 0.0);
    assert!(found.to_string().contains("with the angle of attack at 0.27"), "{found}");
    // It falls by what the lift does not carry.
    let up = found.left.iter().find(|left| left.name == "upward acceleration").expect("it is");
    assert!(up.value < -2.0 && up.value > -5.0, "{}", up.value);

    // A limit before that is named as one.
    let spec = &courier.loaded.builder.aircraft()[0];
    let mut trim = Mode::Longitudinal.trim(&courier.model, 0, spec, &start).expect("it fits");
    trim.flight.angle_of_attack = Number::free(0.1, -0.1, 0.2);
    let mut trimmer = Trimmer::new(Arc::clone(&courier.model), &trim).expect("it is possible");
    let found = trimmer.find(&start).expect("the start is right");
    assert_eq!(found.outcome, Outcome::NotFound, "{found}");
    let limiting = found.limiting().expect("there is one");
    assert_eq!((limiting.name.as_str(), limiting.limit), ("angle of attack", Some(true)));
    assert!(found.to_string().contains("the angle of attack at its upper limit of 0.2"), "{found}");
}

/// The courier with its commands, at a height with wind.
fn cruise(speed: f64, speed_of: SpeedOf, height: f64, wind: Vec3<f64>) -> (Aircraft, Found) {
    let mut loaded = commanded("courier");
    loaded.builder.options.wind = wind;
    let courier = Aircraft::new(loaded);
    let mut start = courier.flying([speed, 0.0, 0.0, 0.0]);
    start.positions[2] = height;
    let spec = &courier.loaded.builder.aircraft()[0];
    let mut trim = Mode::Full.trim(&courier.model, 0, spec, &start).expect("the mode fits");
    trim.flight = Flight { speed: Number::Given(speed), speed_of, ..Flight::level(speed) };
    let mut trimmer = Trimmer::new(Arc::clone(&courier.model), &trim).expect("it is possible");
    let found = trimmer.find(&start).expect("the start is right");
    assert!(found.is_steady() && largest(&found) < 1e-8, "{found}");
    (courier, found)
}

#[test]
fn steady_wind_and_altitude_change_what_they_should() {
    let speed = 16.0;
    let throttle = "fcs/throttle-cmd-norm";
    let (courier, calm) = cruise(speed, SpeedOf::Air, 100.0, Vec3::ZERO);
    // The air does not know that it moves.
    let (_, windy) = cruise(speed, SpeedOf::Air, 100.0, Vec3::new(-5.0, 3.0, 0.0));
    for (calm, windy) in calm.unknowns.iter().zip(&windy.unknowns) {
        near(windy.value, calm.value, 1e-9);
    }
    near(windy.state.velocities[0], speed - 5.0, 1e-9);
    near(windy.state.velocities[1], 3.0, 1e-9);
    // Against the ground it is another flight, with the wind from the front.
    let (_, ground) = cruise(speed - 5.0, SpeedOf::Ground, 100.0, Vec3::new(-5.0, 0.0, 0.0));
    for (calm, ground) in calm.unknowns.iter().zip(&ground.unknowns) {
        near(ground.value, calm.value, 1e-9);
    }

    // High up, the same true speed needs more lift from the wing.
    let (_, high) = cruise(speed, SpeedOf::Air, 2500.0, Vec3::ZERO);
    let attack = |found: &Found| found.value("angle of attack").expect("it is free");
    assert!(attack(&high) > attack(&calm) + 0.01, "{} {}", attack(&high), attack(&calm));
    // At the same calibrated speed the pressure of the air is the same, and so the attitude, but
    // it flies faster and needs more power.
    let (_, low) = cruise(speed, SpeedOf::CalibratedAir, 100.0, Vec3::ZERO);
    let (high_up, high) = cruise(speed, SpeedOf::CalibratedAir, 2500.0, Vec3::ZERO);
    near(attack(&high), attack(&low), 1e-3);
    let density =
        |aircraft: &Aircraft, found: &Found| aircraft.property(found, "atmosphere/rho-slugs_ft3");
    let thinner = density(&high_up, &high) / density(&courier, &low);
    let true_speed = high_up.measure(&high, &Measure::Airspeed);
    let slower = courier.measure(&low, &Measure::Airspeed);
    near(true_speed / slower, 1.0 / thinner.sqrt(), 1e-3);
    assert!(high.power > low.power && high.value(throttle) > low.value(throttle));
}

#[test]
fn a_turn_keeps_its_bank_and_a_pull_up_its_load() {
    let courier = Aircraft::new(commanded("courier"));
    let gravity = courier.model.options().gravity.norm();
    for bank in [0.6, -0.6] {
        let found = courier.ask(&Mode::Turn, &courier.flying([20.0, 0.0, 0.05, bank]));
        assert!(found.is_steady() && largest(&found) < 1e-8, "{found}");
        near(courier.measure(&found, &Measure::Roll), bank, 1e-8);
        // The same as JSBSim sets, positive to the right.
        let rate = courier.property(&found, "velocities/psidot-rad_sec");
        near(rate, gravity * bank.tan() / 20.0, 1e-8);
        let load = courier.property(&found, "forces/load-factor");
        near(load, 1.0 / bank.cos(), 0.05);
    }
    let found = courier.ask(&Mode::PullUp(2.0), &courier.flying([20.0, 0.0, 0.05, 0.0]));
    assert!(found.is_steady() && largest(&found) < 1e-8, "{found}");
    // What the lift does not carry is the part of the thrust.
    near(courier.property(&found, "forces/load-factor"), 2.0, 0.05);
    near(courier.measure(&found, &Measure::Rate(1)).abs(), gravity / 20.0, 1e-3);
    near(courier.measure(&found, &Measure::Heading), 0.0, 1e-9);
}

#[test]
fn an_aircraft_without_an_engine_glides() {
    let sailplane = Aircraft::new(commanded("sailplane"));
    let start = sailplane.flying([25.0, 0.0, 0.0, 0.0]);
    let found = sailplane.ask(&Mode::Longitudinal, &start);
    assert!(found.is_steady(), "{found}");
    let climb = found.value("climb angle").expect("it takes the place of the throttle");
    near(climb, -1.0 / sailplane.property(&found, "forces/lod-norm"), 1e-4);
    let found = sailplane.ask(&Mode::Turn, &sailplane.flying([25.0, 0.0, 0.05, 0.5]));
    assert!(found.is_steady(), "{found}");
    assert!(found.value("climb angle").is_some_and(|turning| turning < climb), "{found}");
}

#[test]
fn own_pairs_are_a_mode_too() {
    let courier = Aircraft::new(commanded("courier"));
    let start = courier.flying([17.0, 0.0, 0.0, 0.0]);
    let given = courier.ask(&Mode::Longitudinal, &start);
    let same = courier.ask(&Mode::Custom(Mode::Longitudinal.pairs()), &start);
    assert_eq!(given.unknowns, same.unknowns);
    // With the elevator, and with a path for the throttle that there is.
    let pairs = vec![
        (Vanish::LoadFactor(1.0), Move::AngleOfAttack),
        (Vanish::Forward, Move::PathAngle),
        (Vanish::Pitch, Move::Elevator),
        (Vanish::HeadingToPath, Move::Sideslip),
        (Vanish::Side, Move::Bank),
        (Vanish::Roll, Move::RollTrim),
        (Vanish::Yaw, Move::YawTrim),
    ];
    // That of level flight, so the path is level again, but for the part of the thrust in the lift.
    let throttle_now = given.value("fcs/throttle-cmd-norm").expect("it moves");
    let mut start = start;
    let throttle = courier.loaded.builder.aircraft()[0].clone();
    let throttle = Control::property(&courier.model, 0, &throttle, "fcs/throttle-cmd-norm");
    throttle.expect("it has one").write(&mut start, throttle_now);
    let found = courier.ask(&Mode::Custom(pairs), &start);
    assert!(found.is_steady(), "{found}");
    near(courier.property(&found, "forces/load-factor"), 1.0, 1e-8);
    near(courier.property(&found, "fcs/throttle-cmd-norm"), throttle_now, 0.0);
    near(found.value("climb angle").expect("it moves"), 0.0, 1e-3);
}

#[test]
fn wheels_carry_an_aircraft_at_rest() {
    let trike = Aircraft::new(
        load_file(path("conformance/jsbsim/aircraft/trike/trike.xml")).expect("it loads"),
    );
    let mut start = State::new(&trike.model);
    start.positions[2] = 3.0;
    let found = trike.ask(&Mode::Ground, &start);
    assert!(found.is_steady(), "{found}");
    let weight = trike.property(&found, "inertia/weight-lbs");
    let carried = -trike.property(&found, "forces/fbz-gear-lbs");
    near(carried / weight, 1.0, 0.01);
    assert_eq!(found.state.velocities.iter().fold(0.0, |most: f64, now| most.max(now.abs())), 0.0);
}

#[test]
fn wrong_modes_say_what_to_do() {
    let courier = Aircraft::new(commanded("courier"));
    let rest = State::new(&courier.model);
    assert!(courier.refuse(&Mode::Turn, &rest).contains("needs a speed"));
    assert!(courier.refuse(&Mode::PullUp(2.0), &rest).contains("needs a speed"));
    let twice = vec![(Vanish::Up, Move::Bank), (Vanish::Up, Move::Heading)];
    assert!(courier.refuse(&Mode::Custom(twice), &rest).contains("twice"));
    let twice = vec![(Vanish::Up, Move::Bank), (Vanish::Side, Move::Bank)];
    assert!(courier.refuse(&Mode::Custom(twice), &rest).contains("twice"));
    let spec = &courier.loaded.builder.aircraft()[0];
    assert!(Mode::Full.trim(&courier.model, 1, spec, &rest).is_err());
    // Nothing to do is found by the trim itself.
    let empty = Mode::Custom(Vec::new()).trim(&courier.model, 0, spec, &rest).expect("it is one");
    assert_eq!(empty.preference, Preference::Nearest);
    assert!(Trimmer::new(Arc::clone(&courier.model), &empty).is_err());
}
