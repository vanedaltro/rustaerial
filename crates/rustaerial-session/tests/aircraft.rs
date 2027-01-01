//! An aircraft of JSBSim in a session: its values have names in both systems.

use rustaerial_session::{Change, Data, LoadRequest, RecordRate, RecordRequest, Session};

const BRICK: &str =
    concat!(env!("CARGO_MANIFEST_DIR"), "/../../conformance/jsbsim/aircraft/brick/brick.xml");

fn load(changes: Vec<Change>) -> Session {
    Session::load(&LoadRequest { changes, copies: 2, ..LoadRequest::file(BRICK) }).unwrap()
}

fn read(session: &Session, path: &str) -> f64 {
    match session.read(path, 0) {
        Ok(Data::Number(number)) => number,
        other => panic!("{path}: {other:?}"),
    }
}

/// The same apart from the rounding of units.
fn is_close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12 * a.abs().max(b.abs())
}

#[test]
fn both_names_of_a_height_describe_the_same() {
    let mut session = load(vec![
        Change::new("position/h-sl-ft", 4000.0),
        Change::new("body/brick/velocity/x", 60.0),
    ]);
    assert!(session.warnings().is_empty(), "{:?}", session.warnings());
    for steps in [0, 1, 120] {
        if steps > 0 {
            session.step(steps).unwrap();
        }
        let (feet, meters) =
            (read(&session, "position/h-sl-ft"), read(&session, "aircraft/brick/altitude"));
        assert!(is_close(feet * 0.3048, meters), "{feet} ft, {meters} m");
        assert!((meters - 1219.2).abs() < if steps == 0 { 1e-9 } else { 10.0 });
        assert!(is_close(meters, read(&session, "body/brick/position/z")));
    }
    assert!(read(&session, "velocities/vt-fps") < 60.0 / 0.3048);

    // Also a change in the air, under any of the names.
    session.change(&[Change::new("aircraft/brick/altitude", 300.0)]).unwrap();
    assert!(is_close(read(&session, "position/h-sl-ft"), 300.0 / 0.3048));
    session.change(&[Change::new("position/h-sl-meters", 200.0)]).unwrap();
    assert!(is_close(read(&session, "aircraft/brick/altitude"), 200.0));
}

#[test]
fn own_numbers_and_those_of_controls_change_forces() {
    let mut session = load(vec![Change::new("body/brick/velocity/x", 60.0)]);
    let drag = read(&session, "aero/force/drag");
    assert!(drag > 0.0);
    session.change(&[Change::new("aero/drag-share", 1.1)]).unwrap();
    // The function has 0.1 plus the share, which was 0.5.
    assert!(is_close(read(&session, "aero/force/drag"), 2.0 * drag));
    session.change(&[Change::new("metrics/Sw-sqft", 40.0)]).unwrap();
    assert!(is_close(read(&session, "aero/force/drag"), 4.0 * drag));

    session.change(&[Change::new("fcs/elevator-pos-deg", 90.0)]).unwrap();
    assert!(is_close(read(&session, "fcs/elevator-pos-rad"), std::f64::consts::FRAC_PI_2));
    let elevator = read(&session, "aircraft/brick/fcs/elevator-angle");
    assert!(is_close(elevator, std::f64::consts::FRAC_PI_2));

    // One copy alone.
    let change = Change { copy: Some(1), ..Change::new("aero/drag-share", 0.0) };
    session.change(&[change]).unwrap();
    assert!(is_close(read(&session, "aero/drag-share"), 1.1));
    assert_eq!(session.read("aero/drag-share", 1).unwrap(), Data::Number(0.0));
}

#[test]
fn results_can_only_be_read() {
    let mut session = load(Vec::new());
    for path in ["aero/qbar-psf", "forces/fbx-aero-lbs", "metrics/bw-ft", "aero/force/drag"] {
        let error = session.change(&[Change::new(path, 1.0)]).unwrap_err().to_string();
        assert!(error.contains(path), "{error}");
    }
}

#[test]
fn wind_blows_from_where_jsbsim_says() {
    let mut session = load(vec![Change::new("atmosphere/wind-east-fps", 10.0)]);
    // West is to the left of north.
    assert!(is_close(read(&session, "aircraft/brick/wind_east"), 3.048));
    // It comes from the left of an aircraft that points to the north.
    session.change(&[Change::new("body/brick/velocity/x", 3.048)]).unwrap();
    assert!((read(&session, "aero/beta-deg") + 45.0).abs() < 1e-9);
}

#[test]
fn a_recording_has_the_names_with_their_units() {
    let mut session = load(vec![Change::new("body/brick/velocity/x", 60.0)]);
    let folder = tempfile::tempdir().unwrap();
    let path = folder.path().join("flight.csv");
    session
        .start_recording(&RecordRequest {
            path: path.clone(),
            format: None,
            values: vec!["aero/qbar-psf".into(), "position/h-sl-ft".into()],
            rate: RecordRate::EverySteps(1),
            copies: None,
            overwrite: false,
        })
        .unwrap();
    session.step(3).unwrap();
    session.finish_recording().unwrap();
    let text = std::fs::read_to_string(path).unwrap();
    let mut lines = text.lines();
    assert_eq!(lines.next(), Some("time [s],copy,aero/qbar-psf [lbf/ft2],position/h-sl-ft [ft]"));
    let first: Vec<f64> = lines.next().unwrap().split(',').map(|n| n.parse().unwrap()).collect();
    assert!(first[2] > 40.0, "{first:?}");
    assert_eq!(lines.count(), 7);
}

#[test]
fn an_inertia_that_no_real_body_has_can_be_flown_and_changed() {
    let text = "<fdm_config><metrics/><ground_reactions/><mass_balance><ixx>1</ixx><iyy>1</iyy>
        <izz>5</izz><emptywt>100</emptywt></mass_balance></fdm_config>";
    let mut session = Session::load(&LoadRequest::text(text)).unwrap();
    assert_eq!(session.warnings().len(), 1);
    session.step(10).unwrap();
    session.change(&[Change::new("body/aircraft/mass", 50.0)]).unwrap();
    session.reset().unwrap();
    session.change(&[Change::new("body/aircraft/mass", 60.0)]).unwrap();
    let copy = Change { copy: Some(0), ..Change::new("body/aircraft/mass", 70.0) };
    session.change(&[copy]).unwrap();
    session.step(10).unwrap();
    assert!((read(&session, "body/aircraft/mass") - 70.0).abs() < 1e-12);
}

#[test]
fn a_function_without_a_force_has_a_value() {
    let text = "<fdm_config><metrics/><ground_reactions/><mass_balance><ixx>1</ixx><iyy>1</iyy>
        <izz>1</izz><emptywt>100</emptywt></mass_balance><aerodynamics><function name='own/sum'>
        <sum><value>2</value><value>3</value></sum></function></aerodynamics></fdm_config>";
    let session = Session::load(&LoadRequest::text(text)).unwrap();
    assert!(is_close(read(&session, "own/sum"), 5.0));
}

#[test]
fn an_aircraft_begins_with_the_initial_conditions_that_are_asked_for() {
    let trike =
        concat!(env!("CARGO_MANIFEST_DIR"), "/../../conformance/jsbsim/aircraft/trike/trike.xml");
    let request =
        |start: &str| LoadRequest { keyframe: Some(start.into()), ..LoadRequest::file(trike) };
    let mut session = Session::load(&request("climb")).unwrap();
    // The speed of the file is that without its wind, as in JSBSim.
    assert!(read(&session, "velocities/vc-kts") > 95.1);
    let calm = ["north", "east"].map(|axis| format!("atmosphere/wind-{axis}-fps"));
    session.change(&calm.map(|path| Change::new(path, 0.0))).unwrap();
    for _ in 0..2 {
        let speed = read(&session, "velocities/vc-kts");
        // The start means the air of JSBSim. It is heavier by 28.9645 to 28.9644, so at this
        // height its pressure is lower by this power, and the same speed shows a little more in
        // ours. Also, JSBSim counts the height from the centre of the Earth for its air, and
        // here that is a centimetre from the height above the ellipsoid.
        let pressure: f64 = 76_990.0 / 101_325.0;
        let shown = 95.0 * pressure.powf(-0.5 * (28.9645 / 28.9644 - 1.0));
        assert!((speed - shown).abs() < 1e-4, "{speed} {shown}");
        for (path, expected) in [
            ("flight-path/gamma-deg", 4.0),
            ("position/h-agl-ft", 6000.0),
            ("position/h-sl-ft", 7400.0),
            ("attitude/phi-deg", 5.0),
            ("attitude/psi-deg", 290.0),
        ] {
            let found = read(&session, path);
            assert!((found - expected).abs() < 1e-9 * expected, "{path}: {found}");
        }
        session.step(50).unwrap();
        session.reset().unwrap();
    }
    // The ending may be there, and a name that is not says which file is missing.
    assert!(Session::load(&request("climb.xml")).is_ok());
    let error = Session::load(&request("dive")).err().unwrap().to_string();
    assert!(error.contains("dive.xml"), "{error}");
}
