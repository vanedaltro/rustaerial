//! `<turbulence>`, `<gust>` and the table of a profile. `tests/mistakes/air_turbulence.txt` and
//! `air_gusts.txt` have what is refused.

use rustaerial_format::{Loaded, Loader, Memory};
use rustaerial_math::Vec3;
use rustaerial_model::air::{GustAxes, GustSpec, ProfileSpec, TurbulenceKind, TurbulenceSpec};

fn read(block: &str) -> Loaded {
    let text = format!(
        "<mujoco><aerial version='1'><wind velocity='5 0 0' {block}</wind></aerial><worldbody>\
         <body name='hull'><freejoint/><inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/></body>\
         </worldbody></mujoco>"
    );
    let files = Memory::new().with("main.xml", text);
    let loaded = Loader::new().with_files(&files).load_file("main.xml");
    let loaded = loaded.unwrap_or_else(|error| panic!("{block}: {error}"));
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    loaded
}

#[test]
fn turbulence_has_its_values_and_defaults() {
    let turbulence = |element: &str| read(&format!(">{element}")).builder.air.turbulence;
    assert_eq!(turbulence(""), None);
    let usual = TurbulenceSpec { wind_speed: 10.0, ..TurbulenceSpec::default() };
    assert_eq!((usual.kind, usual.severity), (TurbulenceKind::Dryden, 3.0));
    assert_eq!(turbulence("<turbulence wind_speed='36 km/h'/>"), Some(usual));
    let all =
        TurbulenceSpec { kind: TurbulenceKind::VonKarman, severity: 5.5, span: Some(0.0), ..usual };
    let text = "<turbulence model='von_karman' wind_speed='10' severity='5.5' span='0'/>";
    assert_eq!(turbulence(text), Some(all));
    let culp = TurbulenceSpec {
        kind: TurbulenceKind::Culp,
        gain: 0.5,
        rate: 2.0,
        rhythm: 0.2,
        ..TurbulenceSpec::default()
    };
    let text = "<turbulence model='culp' gain='0.5' rate='2 Hz' rhythm='0.2'/>";
    assert_eq!(turbulence(text), Some(culp));
}

#[test]
fn gusts_have_their_values_and_defaults() {
    let gusts = |elements: &str| read(&format!(">{elements}")).builder.air.gusts;
    let usual = GustSpec {
        velocity: Vec3::new(5.0, 0.0, 1.0),
        axes: GustAxes::World,
        start: Some(0.0),
        rise: 2.0,
        hold: 0.0,
        fall: 2.0,
        name: String::new(),
    };
    let text = "<gust velocity='18 0 3.6 km/h' rise='2'/>";
    assert_eq!(gusts(text), std::slice::from_ref(&usual));
    let other = GustSpec {
        name: "up".into(),
        axes: GustAxes::Flow,
        start: None,
        hold: 0.5,
        fall: 1.0,
        ..usual.clone()
    };
    let more = "<gust name='up' velocity='5 0 1' axes='flow' begin='waits' rise='2000 ms' \
        hold='0.5' fall='1 s'/>";
    assert_eq!(gusts(&format!("{text}{more}")), [usual.clone(), other]);
    for (word, axes) in [("world", GustAxes::World), ("body", GustAxes::Body)] {
        let text = format!("<gust velocity='5 0 1' axes='{word}' start='3 s' rise='2'/>");
        assert_eq!(gusts(&text), [GustSpec { axes, start: Some(3.0), ..usual.clone() }]);
    }
    let text = "<gust velocity='5 0 1' axes='compass' rise='2'/>";
    assert_eq!(gusts(text), [GustSpec { axes: GustAxes::Compass, ..usual }]);
}

#[test]
fn a_profile_can_be_a_table() {
    let loaded = read(
        "profile='table'><layer height='0' factor='0.5'/><layer height='2000 cm' factor='1'/>\
         <layer height='40 m' factor='-0.2'/>",
    );
    let expected =
        ProfileSpec::Table { heights: vec![0.0, 20.0, 40.0], shares: vec![0.5, 1.0, -0.2] };
    assert_eq!(loaded.builder.air.profile, expected);
    let air = loaded.model.air();
    for (height, share) in
        [(-5.0, 0.5), (0.0, 0.5), (5.0, 0.625), (20.0, 1.0), (30.0, 0.4), (99.0, -0.2)]
    {
        assert!((air.share_of_wind(height) - share).abs() < 1e-15, "{height}");
    }
}
