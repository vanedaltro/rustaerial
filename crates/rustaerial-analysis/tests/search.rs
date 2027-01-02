//! Steady states that are not near the start of the search, and what is nearest to one where there
//! is none.

use std::path::Path;
use std::sync::Arc;

use rustaerial_analysis::request::{Kind, Prefer, TrimRequest, Wanted};
use rustaerial_analysis::{Evaluator, Flight, Found, Number, Outcome, Trim, Trimmer};
use rustaerial_format::{Loader, load_file};
use rustaerial_model::State;

struct Vehicle {
    evaluator: Evaluator<f64>,
    start: State<f64>,
}

impl Vehicle {
    fn load(name: &str, height: f64) -> Self {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name);
        let loaded = load_file(path).expect("it loads");
        let mut start = State::new(&loaded.model);
        start.positions[2] = height;
        let names = loaded.builder.aircraft();
        Self { evaluator: Evaluator::new(Arc::new(loaded.model)).with_names(names), start }
    }

    fn ask(&self, request: &TrimRequest) -> Found {
        let trim = request.trim(&self.evaluator, &self.start).expect("the names are right");
        let trimmer = Trimmer::with_evaluator(self.evaluator.clone(), &trim);
        trimmer.expect("it is possible").find(&self.start).expect("the start is right")
    }

    fn fly<const N: usize>(&self, numbers: [(&str, Wanted); N]) -> Found {
        self.ask(&TrimRequest::flight(numbers))
    }
}

/// The sum of squares that the search makes small.
fn sum(found: &Found) -> f64 {
    found.left.iter().map(|left| left.share * left.share).sum()
}

use Wanted::{Between, Given};

#[test]
fn no_tilt_makes_a_turn_cheaper_than_the_one_that_is_found() {
    let plane = Vehicle::load("tilt_rotor.xml", 20.0);
    // Between the tilt at the start and the best one are worse ones here.
    for (speed, turn) in [(8.0, 0.5), (12.0, 0.7), (16.0, 0.3), (16.0, 0.5), (18.0, -0.7)] {
        let flight = [("speed", Given(speed)), ("turn rate", Given(turn))];
        let [speed, turn] = flight;
        let least = plane.ask(&TrimRequest {
            prefer: Prefer::Power,
            ..TrimRequest::flight([speed, turn, ("tilt_servo", Between(0.0, 1.6))])
        });
        assert!(least.is_steady() && least.is_best, "{flight:?}: {least}");
        let others = (0..=32).map(|number| {
            plane.fly([speed, turn, ("tilt_servo", Given(0.05 * f64::from(number)))])
        });
        let others: Vec<_> = others.filter(Found::is_steady).map(|found| found.power).collect();
        assert!(others.len() > 10, "{flight:?}: {}", others.len());
        let best = others.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(least.power <= best * (1.0 + 1e-6), "{flight:?}: {} and {best}", least.power);
    }
}

#[test]
fn the_nearest_state_is_not_worse_than_one_within_limits() {
    let sailplane = Vehicle::load("aircraft/sailplane/sailplane.xml", 300.0);
    for speed in [14.0, 15.0] {
        let glide = |attack: Option<Wanted>| {
            let mut glide = TrimRequest::flight([("speed", Given(speed))]);
            glide.kind = Kind::Flight;
            glide.numbers.extend(attack.map(|attack| ("angle of attack".to_owned(), attack)));
            sailplane.ask(&glide)
        };
        let (found, within) = (glide(None), glide(Some(Between(-0.1, 0.35))));
        assert_eq!(found.outcome, Outcome::NotFound, "{found}");
        assert!(sum(&found) <= sum(&within) * 1.001, "{} {}", sum(&found), sum(&within));
        // Too slow for its wing, whose lift has its most at the stall.
        let limiting = found.limiting().expect("there is one");
        assert_eq!((limiting.name.as_str(), limiting.limit), ("angle of attack", None), "{found}");
        // No other angle is better.
        for attack in [0.1, 0.2, 0.3, 0.4] {
            let other = glide(Some(Given(attack)));
            assert!(sum(&other) >= sum(&found), "{attack}: {} {}", sum(&other), sum(&found));
        }
    }
}

const PILOT: [&str; 4] =
    ["hold/pitch-is-on", "hold/roll-is-on", "hold/yaw-is-on", "hold/speed-is-on"];

#[test]
fn too_fast_a_flight_names_the_throttle() {
    let courier = Vehicle::load("aircraft/courier/courier.xml", 100.0);
    let [pitch, roll, yaw, speed] = PILOT.map(|name| (name, Given(0.0)));
    // With twice as much the elevator holds it far beyond the stall, which is another matter.
    let surface = Between(-0.5, 0.5);
    let found = courier.fly([
        pitch,
        roll,
        yaw,
        speed,
        ("speed", Given(26.0)),
        ("fcs/elevator-pos-rad", surface),
        ("fcs/left-aileron-pos-rad", surface),
        ("fcs/rudder-pos-rad", surface),
        ("fcs/throttle-cmd-norm", Between(0.0, 1.0)),
    ]);
    assert_eq!(found.outcome, Outcome::NotFound, "{found}");
    let limiting = found.limiting().expect("there is one");
    assert_eq!(
        (limiting.name.as_str(), limiting.limit),
        ("fcs/throttle-cmd-norm", Some(true)),
        "{found}"
    );
    let ahead = found.left.iter().find(|left| left.name == "forward acceleration").expect("it is");
    assert!(ahead.value < -1.0 && ahead.value > -1.3, "{found}");
}

#[test]
fn a_flight_that_needs_a_throttle_far_from_the_start_is_found() {
    let courier = Vehicle::load("aircraft/courier/courier.xml", 100.0);
    let integral = ("hold/throttle/initial-integrator-value", Between(0.0, 1.0));
    let holds = [
        ("speed", Given(18.0)),
        ("sideslip", Between(-0.2, 0.2)),
        ("hold/pitch-rad", Between(-1.0, 1.0)),
        ("hold/roll-rad", Between(-1.0, 1.0)),
        ("hold/speed-fps", Between(0.0, 100.0)),
    ];
    let [speed, slip, pitch, roll, fast] = holds;
    let [one, other] =
        [courier.fly(holds), courier.fly([speed, slip, pitch, roll, fast, integral])];
    assert!(one.is_steady() && other.is_steady(), "{one} {other}");
    assert!((one.power - other.power).abs() < 1e-3, "{} {}", one.power, other.power);

    // Up to this tilt the rear rotors still have something to do.
    let plane = Vehicle::load("tilt_rotor.xml", 20.0);
    for tilt in [0.5, 0.66, 0.68, 0.69] {
        let found = plane.fly([speed, ("tilt_servo", Given(tilt))]);
        assert!(found.is_steady(), "{tilt}: {found}");
    }
}

#[test]
fn a_search_does_not_depend_on_the_one_before() {
    let plane = Vehicle::load("tilt_rotor.xml", 20.0);
    let flight = Trim::new(plane.evaluator.model(), 1, Flight::level(9.0));
    let box_on = on_a_table(1.37);
    let mut ground = Trim::new(box_on.evaluator.model(), 1, Flight::hover());
    ground.flight.height = Number::free(1.0, -10.0, 100.0);
    ground.may_touch = true;
    for (vehicle, trim) in [(&plane, flight), (&box_on, ground)] {
        let trimmer = Trimmer::with_evaluator(vehicle.evaluator.clone(), &trim);
        let mut trimmer = trimmer.expect("it is possible");
        // Where the air is thinner, and there is no table.
        let mut elsewhere = vehicle.start.clone();
        elsewhere.positions[0] = 3.0;
        elsewhere.positions[2] += 500.0;
        let mut find = |state| trimmer.find(state).expect("the start is right");
        let (first, second, again) = (find(&vehicle.start), find(&elsewhere), find(&vehicle.start));
        assert!(first.is_steady(), "{first}");
        assert_eq!((&first.unknowns, &first.state), (&again.unknowns, &again.state));
        assert_ne!(first.state, second.state);
    }
}

/// A box of 10 cm above a thin table.
fn on_a_table(height: f64) -> Vehicle {
    let text = r#"<mujoco><worldbody>
        <geom name="floor" type="plane" size="5 5 0.1"/>
        <geom name="plate" type="box" pos="0 0 1" size="1 1 0.02"/>
        <body name="box"><freejoint/>
          <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
          <geom type="box" size="0.05 0.05 0.05"/>
        </body></worldbody></mujoco>"#;
    let model = Loader::new().load_text(text, "table.xml").expect("it loads").model;
    let mut start = State::new(&model);
    start.positions[2] = height;
    Vehicle { evaluator: Evaluator::new(Arc::new(model)), start }
}

#[test]
fn what_falls_stands_on_the_thin_table_below_it() {
    let ground = TrimRequest { kind: Kind::Ground, ..TrimRequest::default() };
    for height in [1.1, 1.2, 1.3, 1.37, 1.5, 3.0, 40.0] {
        let found = on_a_table(height).ask(&ground);
        assert!(found.is_steady(), "{height}: {found}");
        let on = found.value("height").expect("it is found");
        assert!((on - 1.07).abs() < 1e-3, "{height}: {on}");
    }
}

#[test]
fn a_load_that_still_falls_is_reported() {
    let drone = Vehicle::load("slung_load.xml", 0.7);
    let found = drone.ask(&TrimRequest::default());
    assert_eq!(found.outcome, Outcome::Tied, "{found}");
    assert!(!found.is_steady());
    assert_eq!(found.tied_to.as_deref(), Some("load"));
    assert!(found.to_string().contains("tied to the body 'load'"), "{found}");
    // The drone alone is as before.
    let drone = Vehicle::load("quadrotor.xml", 0.7).ask(&TrimRequest::default());
    assert!(drone.is_steady() && drone.tied_to.is_none(), "{drone}");
}
