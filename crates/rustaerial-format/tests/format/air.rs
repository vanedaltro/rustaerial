//! `<wind>` and `<atmosphere>` of the aerial block. `tests/mistakes/air.txt` has what is refused.

use rustaerial_format::{LoadError, Loaded, Loader, Memory};
use rustaerial_math::Vec3;
use rustaerial_model::air::ProfileSpec;

const DRONE: &str = "<worldbody><body name='hull'><freejoint/>\
    <inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/><site name='nose'/></body></worldbody>";

fn load(option: &str, block: &str) -> Result<Loaded, LoadError> {
    let text = format!("<mujoco>{option}<aerial version='1'>{block}</aerial>{DRONE}</mujoco>");
    Loader::new().with_files(&Memory::new().with("main.xml", text)).load_file("main.xml")
}

fn read(option: &str, block: &str) -> Loaded {
    let loaded = load(option, block).unwrap_or_else(|error| panic!("{block}: {error}"));
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    loaded
}

fn assert_wind(block: &str, expected: [f64; 3]) {
    let wind = read("", block).model.options().wind;
    let error = (wind - Vec3::from_array(expected)).norm();
    assert!(error < 1e-14, "{block}: {wind:?}");
}

#[test]
fn a_wind_has_a_velocity_or_comes_from_somewhere() {
    assert_wind("<wind velocity='5 -1 0.5 m/s'/>", [5.0, -1.0, 0.5]);
    assert_wind("<wind velocity='36 0 0 km/h'/>", [10.0, 0.0, 0.0]);
    // Without a place, x points to the east and y to the north. A west wind blows to the east.
    assert_wind("<wind speed='5' from='270 deg'/>", [5.0, 0.0, 0.0]);
    assert_wind("<wind speed='5' from='0'/>", [0.0, -5.0, 0.0]);
    // With a heading of zero, x points to the north and y to the west.
    let place = "<place latitude='48 deg' longitude='11 deg' heading='0'/>";
    assert_wind(&format!("<wind speed='5' from='270 deg'/>{place}"), [0.0, -5.0, 0.0]);
    // The profile can go with the wind of the option.
    let loaded = read("<option wind='1 2 3'/>", "<wind profile='power'/>");
    assert_eq!(loaded.model.options().wind, Vec3::new(1.0, 2.0, 3.0));
    assert!(!loaded.model.air().is_uniform());
}

#[test]
fn profiles_have_their_values_and_defaults() {
    let profile = |block| read("", block).builder.air.profile;
    assert_eq!(profile("<wind velocity='1 0 0'/>"), ProfileSpec::Uniform);
    assert_eq!(profile("<wind profile='uniform'/>"), ProfileSpec::Uniform);
    assert_eq!(profile(""), ProfileSpec::Uniform);
    assert_eq!(
        profile("<wind profile='logarithmic' roughness='3 cm'/>"),
        ProfileSpec::Logarithmic { height: 10.0, roughness: 0.03 }
    );
    assert_eq!(
        profile("<wind profile='logarithmic' height='2 m' roughness='0.5 m'/>"),
        ProfileSpec::Logarithmic { height: 2.0, roughness: 0.5 }
    );
    assert_eq!(
        profile("<wind profile='power'/>"),
        ProfileSpec::Power { height: 10.0, exponent: 1.0 / 7.0 }
    );
    assert_eq!(
        profile("<wind profile='power' height='20 m' exponent='0.3'/>"),
        ProfileSpec::Power { height: 20.0, exponent: 0.3 }
    );
}

#[test]
fn an_atmosphere_is_asked_for() {
    assert!(!read("", "").model.air().atmosphere.is_followed);
    let place = "<place latitude='0' longitude='0' altitude='1500 m'/>";
    let loaded = read("", &format!("<atmosphere/>{place}"));
    let atmosphere = loaded.model.air().atmosphere;
    assert!(atmosphere.is_followed);
    assert!((atmosphere.altitude - 1500.0).abs() < 1e-12);
}

/// Otherwise a drone that is put into a world would bring its weather along.
#[test]
fn only_the_main_file_describes_the_air() {
    let part = format!(
        "<mujoco><aerial version='1'><wind velocity='9 9 9' profile='power'/><atmosphere/>\
         </aerial>{DRONE}</mujoco>"
    );
    let main = "<mujoco><aerial version='1'><wind velocity='1 0 0'/></aerial>\
        <asset><model name='part' file='part.xml'/></asset>\
        <worldbody><attach model='part' body='hull' prefix='a_'/></worldbody></mujoco>";
    let files = Memory::new().with("main.xml", main).with("part.xml", part);
    let loaded = Loader::new().with_files(&files).load_file("main.xml").unwrap();
    assert_eq!(loaded.model.options().wind, Vec3::new(1.0, 0.0, 0.0));
    assert!(loaded.model.air().is_uniform() && !loaded.model.air().atmosphere.is_followed);
    let warnings = loaded.warnings.to_string();
    assert_eq!(warnings.matches("the main file says what the air is like").count(), 2);
}
