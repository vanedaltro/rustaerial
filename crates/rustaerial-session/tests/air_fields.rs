//! Downbursts, wind from files and weather, by their names and in flight.

mod common;

use common::{number, set};
use rustaerial_session::{Change, Data, LoadRequest, Session};

/// A drone at a height of 60 m, whose rotor is in its middle.
fn load(air: &str) -> Session {
    let text = format!(
        "<mujoco><option gravity='0 0 0'/><aerial version='1'>{air}\
         <rotor name='top' site='hub' spin='cw' diameter='0.3' ct='0.1' cp='0.05'/>\
         <drag body='drone' area='0.02 0.02 0.02' cd='1'/></aerial>\
         <worldbody><body name='drone' pos='0 0 60'><freejoint/>\
         <inertial pos='0 0 0' mass='1' diaginertia='0.01 0.01 0.01'/>\
         <site name='hub'/></body></worldbody></mujoco>"
    );
    Session::load(&LoadRequest { copies: 2, ..LoadRequest::text(text) }).unwrap()
}

fn vector(session: &Session, path: &str, copy: usize) -> Vec<f64> {
    session.read(path, copy).unwrap().numbers().unwrap_or_default().clone()
}

#[test]
fn a_downburst_can_be_moved_and_changed() {
    let burst = "<downburst name='storm' position='-896.725 0 0' radius='800' speed='20' \
        height='60'/>";
    let mut session = load(&format!("<wind>{burst}</wind>"));
    let wind = |session: &Session| vector(session, "rotor/top/wind", 0);
    assert!((wind(&session)[0] - 20.0).abs() < 1e-6, "{:?}", wind(&session));
    let prefix = "downburst/storm";
    assert!((number(&session, &format!("{prefix}/height"), 0) - 60.0).abs() < 1e-12);
    session.change(&[Change::new(format!("{prefix}/speed"), 10.0)]).unwrap();
    assert!((wind(&session)[0] - 10.0).abs() < 1e-6, "{:?}", wind(&session));
    session.change(&[set(&format!("{prefix}/position"), "0 0 0", None)]).unwrap();
    // In the middle, the air only falls.
    let found = wind(&session);
    assert!(found[0].abs() < 1e-12 && found[2] < -1.0, "{found:?}");
    let error = session.change(&[Change::new(format!("{prefix}/radius"), -1.0)]).unwrap_err();
    assert!(error.to_string().contains("radius"), "{error}");
}

#[test]
fn a_wind_field_comes_from_a_file() {
    let folder = concat!(env!("CARGO_TARGET_TMPDIR"), "/air_fields");
    std::fs::create_dir_all(folder).unwrap();
    let model = "<mujoco><aerial version='1'><wind><field name='gap' file='wind.csv'/></wind>\
        <drag body='drone' area='1 1 1' cd='1'/></aerial><worldbody><body name='drone' \
        pos='5 0 0'><freejoint/><inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/></body>\
        </worldbody></mujoco>";
    std::fs::write(format!("{folder}/model.xml"), model).unwrap();
    std::fs::write(format!("{folder}/wind.csv"), "x v\n0 0\n10 4\n").unwrap();
    let mut session = Session::load(&LoadRequest::file(format!("{folder}/model.xml"))).unwrap();
    let wind = |session: &Session| vector(session, "body/drone/wind", 0)[1];
    assert!((wind(&session) - 2.0).abs() < 1e-14);
    session.change(&[set("wind_field/gap/position", "2 0 0", None)]).unwrap();
    session.change(&[Change::new("wind_field/gap/factor", 10.0)]).unwrap();
    assert!((wind(&session) - 12.0).abs() < 1e-13);
    let size = session.read("wind_field/gap/grid", 0).unwrap();
    assert_eq!(size, Data::Text("2 x 1 x 1 places, 1 moments".into()));
}

/// The scenario of the specification: only the left rotors are in a stream of air. It comes from
/// below, where a rotor has more thrust, so the left side goes up.
#[test]
fn a_jet_at_one_side_rolls_the_drone() {
    let folder = concat!(env!("CARGO_TARGET_TMPDIR"), "/air_jet");
    std::fs::create_dir_all(folder).unwrap();
    std::fs::write(format!("{folder}/thrust.csv"), "J CT\n-1 0.2\n0 0.1\n1 0\n").unwrap();
    // Nothing for y below 0.05 m, and 3 m/s above 0.1 m.
    let wind = "y w\n0.05 0\n0.1 3\n0.15 3\n0.2 3\n";
    std::fs::write(format!("{folder}/jet.csv"), wind).unwrap();
    let (mut rotors, mut sites) = (String::new(), String::new());
    for (name, place) in [("left", "0 0.15 0"), ("right", "0 -0.15 0")] {
        rotors += &rotor(name);
        sites += &site(name, place);
    }
    let text = format!(
        "<mujoco><option gravity='0 0 0'/><aerial version='1'>{rotors}<wind><field name='jet' \
         file='jet.csv'/></wind></aerial><worldbody><body name='drone' pos='0 0 9'><freejoint/>\
         <inertial pos='0 0 0' mass='1' diaginertia='0.01 0.01 0.01'/>{sites}</body></worldbody>\
         </mujoco>"
    );
    std::fs::write(format!("{folder}/drone.xml"), text).unwrap();
    let start = ["left", "right"].map(|name| Change::new(format!("rotor/{name}/speed"), 600.0));
    let turned = |factor: f64| {
        let mut request = LoadRequest::file(format!("{folder}/drone.xml"));
        request.changes = start.to_vec();
        request.changes.push(Change::new("wind_field/jet/factor", factor));
        let mut session = Session::load(&request).unwrap();
        session.step(1).unwrap();
        vector(&session, "body/drone/angular_velocity", 0)[0]
    };
    assert!(turned(0.0).abs() < 1e-12);
    // With the left side up, it turns about x, which points forward.
    let roll = turned(1.0);
    assert!(roll > 1e-3, "{roll}");
}

/// An aircraft with tables has one wind and one place for its forces. But air that rises under its
/// left wing only is like air that rolls, and its tables say what a roll does.
#[test]
fn a_jet_under_one_wing_rolls_an_aircraft() {
    let folder = concat!(env!("CARGO_TARGET_TMPDIR"), "/air_jet_aircraft");
    std::fs::create_dir_all(folder).unwrap();
    // 2 m/s upward and 1 m/s forward at the left half of a wing with a span of 4 m, then the
    // same everywhere, and then a wind that grows along the wing by 0.5 m/s in each metre.
    for (name, wind) in [
        ("jet", "y u w\n-0.1 0 0\n0 0.5 1\n0.1 1 2\n"),
        ("same", "y u w\n-9 1 2\n9 1 2\n"),
        ("slope", "y w\n-9 -4.5\n9 4.5\n"),
    ] {
        std::fs::write(format!("{folder}/{name}.csv"), wind).unwrap();
        let text = format!(
            "<mujoco><option gravity='0 0 0'/><aerial version='1'><place latitude='0' \
             longitude='0' heading='0'/><wind><field name='{name}' file='{name}.csv' \
             outside='edge'/></wind><aircraft name='kite' body='kite'><metrics><wingarea \
             unit='M2'>2</wingarea><wingspan unit='M'>4</wingspan></metrics><aerodynamics>\
             <axis name='ROLL'><function name='roll/damping'><product><value>-3</value>\
             <property>velocities/p-aero-rad_sec</property></product></function></axis>\
             </aerodynamics></aircraft></aerial><worldbody><body name='kite' pos='0 0 9'>\
             <freejoint/><inertial pos='0 0 0' mass='5' diaginertia='1 1 1'/></body></worldbody>\
             </mujoco>"
        );
        std::fs::write(format!("{folder}/{name}.xml"), text).unwrap();
    }
    let flown = |name: &str| {
        let request = LoadRequest::file(format!("{folder}/{name}.xml"));
        let mut session = Session::load(&request).unwrap();
        let turning = ["p", "q", "r"]
            .map(|axis| number(&session, &format!("velocities/{axis}-aero-rad_sec"), 0));
        session.step(1).unwrap();
        (turning, vector(&session, "body/kite/angular_velocity", 0)[0])
    };
    let (turning, rate) = flown("same");
    assert!(turning.iter().chain([&rate]).all(|number| number.abs() < 1e-12), "{turning:?}");
    // Air that rises by 0.5 m/s more for each metre to the left rolls to the right with 0.5 rad/s.
    let (turning, rate) = flown("slope");
    assert!((turning[0] + 0.5).abs() < 1e-12, "{turning:?}");
    assert!(rate > 0.0);
    // Four places at 0.5 and 1.5 m from the middle, of which the left two have all the wind:
    // (0.5 + 1.5) / (2 (0.5^2 + 1.5^2)) = 0.4 for each m/s.
    let (turning, rate) = flown("jet");
    assert!((turning[0] + 0.8).abs() < 1e-12, "{turning:?}");
    // The wind from behind is stronger on the left, so the air turns to the right, which JSBSim
    // counts as positive, and the aircraft to the left relative to it.
    assert!(turning[1].abs() < 1e-12 && (turning[2] + 0.4).abs() < 1e-12, "{turning:?}");
    assert!(rate > 1e-3, "{rate}");
}

fn rotor(name: &str) -> String {
    format!(
        "<rotor name='{name}' site='{name}' spin='cw' diameter='0.25' cp='0.05'>\
         <table name='C_THRUST' file='thrust.csv'/></rotor>"
    )
}

fn site(name: &str, place: &str) -> String {
    format!("<site name='{name}' pos='{place}'/>")
}

/// Each copy can have a day of its own.
#[test]
fn copies_can_have_different_weather() {
    let place = "<place latitude='0' longitude='0' altitude='940 m'/>";
    let mut session = load(&format!("{place}<atmosphere/>"));
    let density = |session: &Session, copy| number(session, "rotor/top/air_density", copy);
    // The printed table for 1,000 m.
    assert!((density(&session, 0) - 1.1117).abs() < 5e-5);
    assert!((number(&session, "air/sea_level_pressure", 1) - 101_325.0).abs() < 1e-9);
    session.change(&[set("air/temperature_offset", "20", Some(1))]).unwrap();
    // The pressure changes little so near to the sea, so the density falls with 281.65 / 301.65,
    // and a little less than that because warm air is also higher.
    let share = density(&session, 1) / density(&session, 0);
    assert!((share - 281.65 / 301.65 * 1.0079).abs() < 2e-4, "{share}");
    session.step(5).unwrap();
    assert!((number(&session, "air/temperature_offset", 1) - 20.0).abs() < 1e-12);
    assert!(number(&session, "air/temperature_offset", 0).abs() < 1e-12);

    session.change(&[set("air/vapor", "0.005", Some(0))]).unwrap();
    // Vapour is lighter than air: 1.005 / (1 + 0.005 / 0.622) of the density are left.
    let wet = density(&session, 0) / 1.1117;
    assert!((wet - 1.005 / (1.0 + 0.005 / 0.622)).abs() < 1e-4, "{wet}");
    assert!(session.change(&[set("air/vapor", "-1", Some(0))]).is_err());
    assert!(session.change(&[set("air/sea_level_pressure", "0", Some(0))]).is_err());
    session.change(&[set("air/pressure_gradient", "1 0", None)]).unwrap();

    // Without an atmosphere there are no such values.
    assert!(load("").read("air/temperature_offset", 0).is_err());
}
