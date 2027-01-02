//! Flights of an aircraft of JSBSim: beside those of JSBSim, and after its conversion.

mod common;

use std::f64::consts::PI;
use std::fs;
use std::path::{Path, PathBuf};

use common::{load, number};
use rustaerial_session::{
    Change, ConvertRequest, ConvertTarget, Data, LoadRequest, ModelForm, Session, SessionError,
    convert,
};
use tempfile::tempdir;

/// Its flight from JSBSim, a row every quarter of a second, with the names of JSBSim.
/// `conformance/references/glide_with_jsbsim.py` made it, and also compares published aircraft.
const GLIDE: &str = include_str!("data/sailplane-glide.csv");

fn sailplane() -> PathBuf {
    PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/aircraft/sailplane/sailplane.xml"
    ))
}

fn launched(file: &Path, changes: Vec<Change>) -> Session {
    load(&LoadRequest { keyframe: Some("launch".into()), changes, ..LoadRequest::file(file) })
}

/// A minute of the courier under power with its own control system, a row every half a second.
/// `conformance/references/power_with_jsbsim.py` made it, and also compares the F450.
const POWERED: &str = include_str!("data/courier-flight.csv");

fn courier() -> PathBuf {
    sailplane().with_file_name("../courier/courier.xml")
}

/// A climb, a turn to the right, and faster: an electric engine, a propeller, and channels for
/// all controls, of which one runs in every fourth step.
#[test]
fn a_flight_under_power_is_that_of_jsbsim() {
    let mut session = launched(&courier(), Vec::new());
    assert!(session.warnings().is_empty(), "{:?}", session.warnings());
    let mut lines = POWERED.lines();
    let names: Vec<_> = lines.next().unwrap().split(',').collect();
    let mut rows = 0;
    for (row, line) in (0..).zip(lines) {
        rows += 1;
        let begin = f64::from(row) * 0.5;
        let pitch = if begin < 5.0 {
            0.06
        } else if begin < 15.0 {
            0.2
        } else {
            0.05
        };
        let roll = if (20.0..35.0).contains(&begin) { 0.5 } else { 0.0 };
        let speed = if begin < 40.0 { 50.0 } else { 60.0 };
        for (name, value) in
            [("hold/pitch-rad", pitch), ("hold/roll-rad", roll), ("hold/speed-fps", speed)]
        {
            session.change(&[Change::new(name, value)]).unwrap();
        }
        session.step(60).unwrap();
        let theirs: Vec<f64> = line.split(',').map(|cell| cell.parse().unwrap()).collect();
        assert!((session.time() - theirs[0]).abs() < 1e-9);
        // With smaller steps in both programs, the differences get smaller with them.
        for (name, theirs) in names.iter().zip(theirs).skip(1) {
            let mut apart = number(&session, name, 0) - theirs;
            let most = match *name {
                "position/h-sl-ft" => 0.1,
                "fcs/throttle-cmd-norm" => 0.005,
                "propulsion/engine/propeller-rpm" => 25.0,
                "propulsion/engine/thrust-lbs" => 0.02,
                "fcs/elevator-pos-rad" => 0.003,
                _ if name.starts_with("attitude/") => {
                    apart = (apart + PI).rem_euclid(2.0 * PI) - PI;
                    0.2_f64.to_radians()
                }
                // What the difference of the heading does to 60 ft/s.
                _ => 0.2,
            };
            assert!(apart.abs() < most, "{name} at {begin} s: {apart}");
        }
    }
    assert_eq!(rows, 120);
}

#[test]
fn a_glide_of_a_minute_is_that_of_jsbsim() {
    let mut session = launched(&sailplane(), Vec::new());
    assert!(session.warnings().is_empty(), "{:?}", session.warnings());
    let mut lines = GLIDE.lines();
    let names: Vec<_> = lines.next().unwrap().split(',').collect();
    assert_eq!(names[..2], ["time", "position/h-sl-ft"]);
    let (mut height, mut attitude, mut rows) = (0.0_f64, 0.0_f64, 0);
    for line in lines {
        let row: Vec<f64> = line.split(',').map(|cell| cell.parse().unwrap()).collect();
        session.step(30).unwrap();
        assert!((session.time() - row[0]).abs() < 1e-9);
        for (name, theirs) in names.iter().zip(&row).skip(1) {
            let apart = number(&session, name, 0) - theirs;
            if *name == "position/h-sl-ft" {
                height = height.max(apart.abs());
            } else if name.starts_with("attitude/") {
                // A heading can be on the other side of north.
                let turn = (apart + PI).rem_euclid(2.0 * PI) - PI;
                attitude = attitude.max(turn.abs().to_degrees());
            } else {
                assert!(apart.abs() < 0.1, "{name} at {} s: {apart} ft/s", row[0]);
            }
        }
        rows += 1;
    }
    assert_eq!(rows, 240);
    // What the specification allows. It is 0.11 ft and 0.03 degrees.
    assert!(height < 1.0 && attitude < 0.1, "{height} ft and {attitude} degrees apart");
    // It is a turn and not a flight straight on, and it lost height.
    let first = GLIDE.lines().nth(1).unwrap().split(',').nth(1).unwrap().parse::<f64>().unwrap();
    assert!(number(&session, "position/h-sl-ft", 0) < first - 100.0);
}

fn to(form: ModelForm, path: &Path) -> ConvertRequest {
    let target = ConvertTarget::File { path: path.to_owned(), overwrite: false };
    ConvertRequest { model: sailplane(), form, target, keyframe: Some("launch".into()) }
}

#[test]
fn a_converted_aircraft_flies_as_before() {
    let folder = tempdir().unwrap();
    // Controls that move, and the parachute, so that every part has an effect.
    let fly = |file: &Path| {
        let mut session = launched(file, vec![Change::new("fcs/rudder-pos-rad", 0.02)]);
        let mut flight = Vec::new();
        for second in 0..20 {
            let brake = f64::from(u8::from(second > 10));
            session
                .change(&[
                    Change::new("fcs/elevator-pos-rad", 0.01 * f64::from(second % 3)),
                    Change::new("external_reactions/parachute/magnitude", 50.0 * brake),
                ])
                .unwrap();
            session.step(120).unwrap();
            // The mass has its names in another place, so the order is not the same.
            let values = session.read_all("*", 0).unwrap();
            let values = values.into_iter().map(|value| (value.info.path, value.data));
            let mut values: Vec<_> = values.collect();
            values.sort_by(|a, b| a.0.cmp(&b.0));
            flight.extend(values);
        }
        (session, flight)
    };
    let (original, expected) = fly(&sailplane());
    for (form, name) in [(ModelForm::Plain, "plain.xml"), (ModelForm::Portable, "portable.xml")] {
        let path = folder.path().join(name);
        let summary = convert(&to(form, &path)).unwrap();
        assert_eq!((summary.form, &summary.written[..]), (form, &[path.clone()][..]));
        let (converted, flight) = fly(&path);
        assert!(converted.warnings().is_empty(), "{:?}", converted.warnings());
        // Even to the last bit, as it is the same model.
        assert_eq!(converted.model(), original.model());
        assert_eq!(converted.states(), original.states());
        assert!(flight.len() > 1000);
        assert_eq!(flight, expected);
    }
    let text = fs::read_to_string(folder.path().join("plain.xml")).unwrap();
    // Who made an aircraft, and how others may use it, often stands in a comment.
    assert!(text.contains("A sailplane for a first flight"), "{text}");
}

#[test]
fn a_conversion_says_what_it_cannot_do() {
    let folder = tempdir().unwrap();
    let new = folder.path().join("new.xml");
    let refused = |request: &ConvertRequest| match convert(request) {
        Err(SessionError::Request(text)) => text,
        other => panic!("{other:?}"),
    };
    let request = to(ModelForm::Plain, &new);
    let text = refused(&ConvertRequest { target: ConvertTarget::InPlace, ..request.clone() });
    assert!(text.contains("name a new file"), "{text}");
    let text = refused(&ConvertRequest { model: common::quadrotor(), ..request.clone() });
    assert!(text.contains("keyframe"), "{text}");
    let missing = ConvertRequest { keyframe: Some("lunch".into()), ..request.clone() };
    let Err(SessionError::Model(problems)) = convert(&missing) else { panic!() };
    assert!(problems[0].text.contains("lunch.xml"), "{problems:?}");
    assert!(!new.exists());

    // What is not simulated is named, and its values stay what they were.
    let aircraft = folder.path().join("a.xml");
    fs::write(
        &aircraft,
        "<fdm_config name='world'><metrics/><ground_reactions/>
        <mass_balance><ixx>1</ixx><iyy>1</iyy><izz>1</izz><emptywt>2</emptywt></mass_balance>
        <flight_control><channel name='c'><pure_gain name='Flap Gain'><input>propulsion/engine/thrust-lbs</input>
        <gain>2</gain></pure_gain></channel></flight_control>
        <aerodynamics><property value='3'>aero/share</property>
        <axis name='DRAG'><function><sum><p>fcs/flap-gain</p><p>propulsion/engine[1]/thrust-lbs</p><p>aero/share</p>
        <p>inertia/empty-weight-lbs</p></sum></function></axis></aerodynamics></fdm_config>",
    )
    .unwrap();
    let request = ConvertRequest { model: aircraft, keyframe: None, ..request };
    let summary = convert(&request).unwrap();
    assert_eq!(summary.warnings.len(), 2, "{:?}", summary.warnings);
    let session = load(&LoadRequest::file(&new));
    assert!(session.warnings().is_empty(), "{:?}", session.warnings());
    for (name, value) in [
        ("fcs/flap-gain", 0.0),
        ("propulsion/engine[1]/thrust-lbs", 0.0),
        ("aero/share", 3.0),
        ("inertia/empty-weight-lbs", 2.0),
    ] {
        assert_eq!(session.read(name, 0).unwrap(), Data::Number(value), "{name}");
    }
    assert!(number(&session, "forces/fbx-aero-lbs", 0).abs() > 0.0);
}
