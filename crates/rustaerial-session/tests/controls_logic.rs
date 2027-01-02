//! Switches, distributors, scales, dead bands, kinematics, angles and waypoints of control
//! systems in a session. `conformance/references/controls_with_jsbsim.py` compares them with
//! JSBSim step by step. Here they also run in many copies, and again after a reset.

mod common;

use common::systems::{aircraft, systems_work_in_copies};
use common::{number, set};
use rustaerial_session::Session;

fn channel(declared: &[&str], components: &str, copies: usize) -> Session {
    let declared = format!("<property>{}</property>", declared.join("</property><property>"));
    aircraft(
        &format!(
            "<flight_control>{declared}<channel name='c'>{components}</channel></flight_control>"
        ),
        copies,
    )
}

#[test]
fn copies_are_alike_and_a_reset_begins_anew() {
    systems_work_in_copies(|name| name.starts_with("a-"));
}

/// The flaps of a landing: 10 degrees in 2 s, and the next 20 in 1 s.
const FLAPS: &str = "<kinematic name='fcs/flaps'><input>own/lever</input><traverse>
    <setting><position>0</position><time>0</time></setting>
    <setting><position>10</position><time>2</time></setting>
    <setting><position>30</position><time>1</time></setting></traverse></kinematic>";

#[test]
fn flaps_take_their_time_and_go_on_from_where_they_are() {
    let mut session = channel(&["own/lever"], FLAPS, 1);
    let flaps = |session: &Session| number(session, "fcs/flaps", 0);
    session.change(&[set("own/lever", "1", None)]).unwrap();
    // The two runs at the start move them too.
    session.step(118).unwrap();
    assert!((flaps(&session) - 5.0).abs() < 1e-9);
    session.step(180).unwrap();
    assert!((flaps(&session) - 20.0).abs() < 1e-9);
    session.step(200).unwrap();
    assert_eq!(flaps(&session), 30.0);
    session.change(&[set("fcs/flaps", "10", None), set("own/lever", "0", None)]).unwrap();
    session.step(120).unwrap();
    assert!((flaps(&session) - 5.0).abs() < 1e-9);
}

#[test]
fn a_distributor_leaves_alone_what_it_does_not_choose() {
    let mut session = channel(
        &["own/a", "own/b"],
        "<distributor type='exclusive'>
          <case><test>own/a gt 1</test><property value='5'>own/b</property></case>
          <case><test>own/a gt 0</test><property value='6'>own/b</property></case>
        </distributor>",
        1,
    );
    for (a, b) in [("0", 3.0), ("2", 5.0), ("1", 6.0), ("-1", 6.0)] {
        if b == 3.0 {
            session.change(&[set("own/b", "3", None)]).unwrap();
        }
        session.change(&[set("own/a", a, None)]).unwrap();
        session.step(1).unwrap();
        assert_eq!(number(&session, "own/b", 0), b, "{a}");
    }
}

/// JSBSim ends the program. Here only the copy stops that is at no place on earth.
#[test]
fn a_waypoint_beyond_a_pole_stops_its_copy() {
    let places = ["source_latitude", "source_longitude", "target_latitude", "target_longitude"];
    let inside = places.map(|name| format!("<{name} unit='DEG'>own/{name}</{name}>")).concat();
    let text = format!("<waypoint_distance name='own/way' unit='M'>{inside}</waypoint_distance>");
    let mut session =
        channel(&places.map(|name| format!("own/{name}")).each_ref().map(String::as_str), &text, 2);
    session.change(&[set("own/target_latitude", "45", None)]).unwrap();
    session.step(1).unwrap();
    let way = number(&session, "own/way", 1);
    // The degree of these components is too large by 3e-8 of its size.
    assert!((way - 4_984_944.38).abs() < 0.2, "{way}");
    session.change(&[set("own/target_latitude", "91", Some(1))]).unwrap();
    let summary = session.step(3).unwrap();
    let failed: Vec<_> = summary.failures.iter().map(|failure| failure.copy).collect();
    assert_eq!(failed, [1]);
}
