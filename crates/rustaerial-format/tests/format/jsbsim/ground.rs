//! Mass, landing gear, other forces from outside, and how a flight begins.
//! `conformance/references/ground_with_jsbsim.py` compares them with JSBSim.

use rustaerial_format::{Loaded, Loader, Memory, load_file};
use rustaerial_math::{Quat, Random, SymMat3, Vec3};
use rustaerial_model::Place;
use rustaerial_model::aircraft::{ContactKind, ContactSpec, Source};

use super::{HERE, aircraft};

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0)
}

/// An aircraft with this instead of its sections about mass and ground.
fn with(mass: &str, rest: &str) -> String {
    format!("<fdm_config name='a'><metrics/><mass_balance>{mass}</mass_balance>{rest}</fdm_config>")
}

fn load(text: &str) -> Loaded {
    Loader::new().load_text(text, "a.xml").unwrap_or_else(|error| panic!("{error}"))
}

#[test]
fn an_aircraft_without_initial_conditions_is_at_sea_level_on_the_equator() {
    let loaded = Loader::new().load_text(&aircraft(""), "a.xml").unwrap();
    let options = loaded.model.options();
    let expected = Place { latitude: 0.0, altitude: 0.0, heading: 0.0, ..Place::default() };
    assert_eq!(options.place, Some(expected));
    // The gravity of WGS 84 at the equator, from its table 3.4.
    assert_eq!(options.gravity, Vec3::new(0.0, 0.0, -9.780_325_335_9));
    assert_eq!(loaded.scene.keyframes, []);
}

#[test]
fn masses_and_tanks_add_up() {
    // Two equal masses on both sides of the empty aircraft, which weighs nothing.
    let mass = "<emptywt>0</emptywt>
        <pointmass><weight unit='KG'>3</weight>
          <location unit='M'><x>1</x><y>2</y></location>
          <form shape='tube'><radius unit='M'>0.5</radius><length unit='M'>2</length></form>
        </pointmass>";
    let tank = "<ground_reactions/><propulsion><tank type='FUEL'>
        <contents unit='KG'>3</contents><capacity unit='KG'>4</capacity>
        <location unit='M'><x>1</x><y>-2</y></location>
        <drain_location unit='M'><x>1</x><y>-2</y><z>4</z></drain_location></tank></propulsion>";
    let loaded = load(&with(mass, tank));
    let geometry = loaded.builder.aircraft()[0].properties.geometry();
    // The tank is three quarters full, so it is a quarter of the way to the drain.
    assert!((geometry.body_origin - Vec3::new(1.0, 0.0, 0.5)).norm() < 1e-12);
    let body = loaded.builder.bodies().last().unwrap().1.mass;
    assert!(close(body.mass, 6.0));
    let SymMat3 { xx, yy, zz, xy, xz, yz } = body.tensor();
    let across = 3.0 * (6.0 * 0.25 + 4.0) / 12.0;
    // The masses are 2 m to the side, and half a metre below and above. To the right is the
    // lower one, so mass times y times z is above zero with y to the left and z up.
    let expected = [6.0 * 4.25 + 3.0 * 0.25, 6.0 * 0.25 + across, 24.0 + across, 0.0, 0.0, -6.0];
    for (found, expected) in [xx, yy, zz, xy, xz, yz].into_iter().zip(expected) {
        assert!((found - expected).abs() < 1e-9, "{found} {expected}");
    }
}

#[test]
fn the_first_number_counts_and_the_last_place() {
    let mass = "<ixx>1</ixx><iyy>1</iyy><izz>1</izz><emptywt>10</emptywt><emptywt>20</emptywt>
        <location name='CG' unit='M'><x>1</x></location>
        <location name='CG' unit='M'><x>2</x></location>";
    let loaded = load(&with(mass, "<ground_reactions/>"));
    let aircraft = &loaded.builder.aircraft()[0];
    assert!(close(aircraft.properties.geometry().body_origin.x, 2.0));
    let weight = aircraft.properties.look_up("inertia/empty-weight-lbs", &[]).unwrap();
    assert!(matches!(weight.source, Source::Constant(weight) if close(weight, 10.0)));
}

fn contacts(text: &str) -> Vec<ContactSpec> {
    let mass = "<ixx>1</ixx><iyy>1</iyy><izz>1</izz><emptywt>10</emptywt>";
    let text = with(mass, &format!("<ground_reactions>{text}</ground_reactions>"));
    load(&text).builder.aircraft()[0].ground.contacts.clone()
}

#[test]
fn a_contact_has_the_numbers_of_its_kind() {
    let contacts = contacts(
        "<contact type='BOGEY' name='wheel'><location><z>-10</z></location>
           <spring_coeff unit='LBS/FT'>1</spring_coeff><damping_coeff>2</damping_coeff>
           <max_steer>360</max_steer></contact>
         <contact type='STRUCTURE' name='tip'><location unit='M'><y>3</y></location>
           <spring_coeff unit='N/M'>7</spring_coeff>
           <damping_coeff unit='N/M2/SEC2' type='SQUARE'>5</damping_coeff>
           <damping_coeff_rebound unit='N/M/SEC'>6</damping_coeff_rebound></contact>
         <contact type='BOGEY' name='fixed'><location/><spring_coeff>1</spring_coeff>
           <max_steer>360</max_steer><castered>0</castered></contact>",
    );
    let [wheel, tip, fixed] = &contacts[..] else { panic!("{contacts:?}") };
    let pound_per_foot = 0.453_592_37 * 9.806_65 / 0.3048;
    assert!(close(wheel.stiffness, pound_per_foot) && close(wheel.place.z, -0.254));
    assert_eq!((wheel.kind, wheel.is_castered), (ContactKind::Wheel, true));
    assert_eq!(wheel.rebound, wheel.damping);
    assert!(close(wheel.damping.coefficient, 2.0 * pound_per_foot));
    assert_eq!([wheel.static_friction, wheel.rolling_friction], [0.0, 0.0]);

    assert_eq!((tip.kind, tip.stiffness, tip.place.y), (ContactKind::Point, 7.0, 3.0));
    assert!(tip.damping.is_square && !tip.rebound.is_square);
    assert_eq!([tip.damping.coefficient, tip.rebound.coefficient], [5.0, 6.0]);
    assert_eq!([tip.static_friction, tip.dynamic_friction], [1.0, 1.0]);

    assert!(!fixed.is_castered && fixed.steering.is_some());
}

#[test]
fn names_of_contacts_and_forces_exist_before_functions_need_them() {
    let rest = "<ground_reactions><contact type='BOGEY' name='w'><location/>
          <strut_force><function><product><value>-3</value>
            <property>gear/unit/compression-ft</property></product></function></strut_force>
        </contact></ground_reactions>
        <external_reactions>
          <force name='chute' frame='WIND'><location/><direction><x>-2</x></direction>
            <function><property>external_reactions/line/magnitude</property></function></force>
          <force name='line' frame='LOCAL'><location/><direction><z>1</z></direction></force>
        </external_reactions>
        <aerodynamics><axis name='DRAG'><function><sum>
          <property>gear/unit[0]/WOW</property>
          <property>external_reactions/chute/x</property></sum></function></axis></aerodynamics>";
    let loaded = load(&with("<ixx>1</ixx><iyy>1</iyy><izz>1</izz><emptywt>10</emptywt>", rest));
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings.messages());
    let aircraft = &loaded.builder.aircraft()[0];
    let has = |name: &str| aircraft.properties.look_up(name, &aircraft.ground.contacts).is_some();
    // A function gives the size of this one, so nobody can set it.
    assert!(!has("external_reactions/chute/magnitude") && has("external_reactions/line/magnitude"));
    assert!(aircraft.ground.contacts[0].strut_force.is_some());
}

/// Loads an aircraft with this file of initial conditions.
fn start(text: &str) -> Loaded {
    let files = Memory::new().with("a/a.xml", aircraft("")).with("a/begin.xml", text);
    let loader = Loader::new().with_files(&files).with_start("begin");
    loader.load_file("a/a.xml").unwrap_or_else(|error| panic!("{error}"))
}

#[test]
fn a_start_is_a_keyframe_with_its_name() {
    let loaded = start(
        "<initialize><latitude type='geodetic' unit='DEG'>45</latitude>
        <longitude unit='DEG'>10</longitude><elevation unit='M'>300</elevation>
        <altitude unit='M'>50</altitude><psi unit='DEG'>90</psi><ubody unit='M/S'>20</ubody>
        </initialize>",
    );
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings.messages());
    let [keyframe] = &loaded.scene.keyframes[..] else { panic!("one keyframe") };
    assert_eq!(keyframe.name, "begin");
    let place = loaded.model.options().place.unwrap();
    assert!(close(place.latitude.to_degrees(), 45.0) && close(place.longitude.to_degrees(), 10.0));
    assert!(close(place.altitude, 300.0) && close(keyframe.positions[2], 50.0));
    // To the east, which is against y.
    let expected = [0.0, -20.0, 0.0, 0.0, 0.0, 0.0];
    for (found, expected) in keyframe.velocities.iter().zip(expected) {
        assert!((found - expected).abs() < 1e-12, "{:?}", keyframe.velocities);
    }
    // At 45 degrees and sea level it is 9.806199, and the free air above takes 3.086e-6 away
    // with each metre.
    let gravity = -loaded.model.options().gravity.z;
    assert!((gravity - (9.806_199 - 350.0 * 3.086e-6)).abs() < 2e-6, "{gravity}");
}

/// As in JSBSim 1.3.3, which gave these heights. It subtracts the radius at the equator, at any
/// latitude.
#[test]
fn a_radius_counts_from_sea_level_at_the_equator() {
    for (latitude, height) in [(0.0, 4_353.674_54), (47.0, 4_353.650_12), (-60.0, 4_353.656_19)] {
        let loaded = start(&format!(
            "<initialize version='2'><position frame='ECEF'>
            <latitude unit='DEG'>{latitude}</latitude><radius unit='FT'>20930000</radius>
            </position></initialize>"
        ));
        let found = loaded.scene.keyframes[0].positions[2] / 0.3048;
        assert!((found - height).abs() < 1e-4, "{latitude}: {found} {height}");
    }
}

/// Every combination of speed, path and flow that a file asks for is there afterwards.
#[test]
fn starts_do_what_the_file_says() {
    let mut random = Random::new(7, 0, 0, 0);
    let mut number = |low: f64, high: f64| low + (high - low) * random.uniform::<f64>();
    for round in 0..500 {
        let [roll, heading] = [number(-60.0, 60.0), number(0.0, 360.0)];
        let (speed, path) = (number(30.0, 200.0), number(-20.0, 20.0));
        let (attack, sideslip) = (number(-10.0, 15.0), number(-10.0, 10.0));
        let (ahead, side) = (number(-30.0, 30.0), number(-30.0, 30.0));
        // The last of them counts for the heading.
        let has_sideslip = round % 2 == 0;
        let beta = if has_sideslip { format!("<beta>{sideslip}</beta>") } else { String::new() };
        let loaded = start(&format!(
            "<initialize><altitude>3000</altitude><phi unit='DEG'>{roll}</phi>
            <psi unit='DEG'>{heading}</psi><vt unit='M/S'>{speed}</vt><gamma>{path}</gamma>
            <alpha>{attack}</alpha>{beta}
            <hwind unit='M/S'>{ahead}</hwind><xwind unit='M/S'>{side}</xwind></initialize>"
        ));
        assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings.messages());
        let keyframe = &loaded.scene.keyframes[0];
        let attitude = Quat::new(
            keyframe.positions[3],
            keyframe.positions[4],
            keyframe.positions[5],
            keyframe.positions[6],
        );
        let velocity =
            Vec3::new(keyframe.velocities[0], keyframe.velocities[1], keyframe.velocities[2]);
        assert!(close(velocity.norm(), speed));
        assert!(close((velocity.z / speed).asin().to_degrees(), path));
        let Vec3 { x, y, z } = attitude.inverse_rotate(velocity);
        assert!(close((-z).atan2(x).to_degrees(), attack), "{round}: {roll} {attack}");
        let nose = attitude.rotate(Vec3::new(1.0, 0.0, 0.0));
        let turned = (-nose.y).atan2(nose.x);
        if has_sideslip {
            assert!(close((-y / speed).asin().to_degrees(), sideslip), "{round}");
        } else {
            let off = (turned.to_degrees() - heading).rem_euclid(360.0);
            assert!(off.min(360.0 - off) < 1e-9, "{round}: {off}");
        }
        let (sin, cos) = turned.sin_cos();
        let wind = loaded.model.options().wind;
        // In world axes, y points to the west.
        assert!(close(wind.x * cos - wind.y * sin, -ahead), "{round}");
        assert!(close(-wind.x * sin - wind.y * cos, side), "{round}");
    }
}

#[test]
fn a_start_is_only_for_aircraft_of_jsbsim() {
    let model = "<mujoco><worldbody><body><freejoint/><geom size='1'/></body></worldbody></mujoco>";
    let loaded = Loader::new().with_start("begin").load_text(model, "a.xml").unwrap();
    assert_eq!(loaded.scene.keyframes, []);
}

#[test]
fn a_start_that_is_wrong_says_where() {
    let message = |name: &str, text: &str| {
        let files = Memory::new().with("a/a.xml", aircraft("")).with("a/begin.xml", text);
        let loader = Loader::new().with_files(&files).with_start(name);
        match loader.load_file("a/a.xml") {
            Ok(loaded) => {
                let messages: Vec<_> =
                    loaded.warnings.messages().iter().map(ToString::to_string).collect();
                messages.join("\n")
            }
            Err(error) => error.to_string(),
        }
    };
    for (name, text, expected) in [
        ("end", "", "the initial conditions 'end' were not found: there is no file 'a/end.xml'"),
        ("", "", "the initial conditions '' were not found"),
        ("begin", "<runscript/>", "a/begin.xml:1:1: error: <runscript>: initial conditions begin"),
        ("begin.xml", "<initialize version='3'/>", "only the versions 1 and 2 are known"),
        (
            "begin",
            "<initialize><latitude unit='DEG'>91</latitude></initialize>",
            "a/begin.xml:1:13: error: <latitude>: a latitude must be from -90 to 90 degrees",
        ),
        ("begin", "<initialize><vc unit='MPH'>9</vc></initialize>", "unknown unit 'MPH'"),
        ("begin", "<initialize><vcal>9</vcal></initialize>", "warning: <vcal>: initial conditions"),
        ("begin", "<initialize><running>-1</running></initialize>", "add-engine-library"),
        (
            "begin",
            "<initialize><vt>9</vt><roc>90</roc></initialize>",
            "warning: <roc>: this is not possible",
        ),
        ("begin", "<initialize version='2'/>", "the <position> is missing"),
        (
            "begin",
            "<initialize version='2'><position frame='LOCAL'/></initialize>",
            "its frame must be ECI or ECEF",
        ),
        (
            "begin",
            "<initialize version='2'><position frame='ECEF'><x>1</x></position></initialize>",
            "too near to the centre of the Earth",
        ),
        (
            "begin",
            "<initialize version='2'><position frame='ECEF'><radius>1</radius></position></initialize>",
            "the distance from the centre of the Earth is too small",
        ),
        (
            "begin",
            "<initialize><ubody>1e300</ubody><altitude>1e200</altitude></initialize>",
            "much too large",
        ),
    ] {
        let found = message(name, text);
        assert!(found.contains(expected), "{text}\n{found}");
    }
}

/// Our own aircraft for the comparison with JSBSim load without surprises.
#[test]
fn own_aircraft_load() {
    for (name, warnings) in [("trike", 1), ("glider", 1)] {
        let path = format!("{HERE}/../../conformance/jsbsim/aircraft/{name}/{name}.xml");
        let loaded = load_file(path).unwrap();
        // The tanks belong to a part that is not simulated, and a contact has no spring.
        assert_eq!(loaded.warnings.messages().len(), warnings, "{:?}", loaded.warnings.messages());
    }
}
