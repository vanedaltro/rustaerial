//! What touches, with which force, and what the user is told about it.

mod common;

use common::{load, number, quadrotor, set};
use rustaerial_session::{Change, ContactInfo, Length, LoadRequest, Session, SessionError, Speed};

const WEIGHT: f64 = 1.2 * 9.81;

/// The example with motors that stand still, so that it falls from 1 m.
fn falling(copies: usize, changes: Vec<Change>) -> Session {
    load(&LoadRequest { copies, changes, ..LoadRequest::file(quadrotor()) })
}

fn run(session: &mut Session, seconds: f64) -> Vec<String> {
    session.run(Length::Seconds(seconds), Speed::Fast).unwrap().warnings
}

#[test]
fn a_drone_on_the_floor_says_where_it_touches_and_how_hard() {
    let mut session = falling(1, Vec::new());
    assert_eq!(session.contacts(0).unwrap(), []);
    assert_eq!(session.first_touch(0).unwrap(), None);
    assert_eq!(run(&mut session, 2.0), [""; 0]);

    let contacts = session.contacts(0).unwrap();
    assert_eq!(contacts.len(), 4);
    let mut corners = Vec::new();
    for ContactInfo { bodies, shapes, distance, position, normal, force } in &contacts {
        assert_eq!(bodies, &["body/world", "body/chassis"]);
        assert_eq!(shapes, &["shape/floor", "shape/@1"]);
        assert!((-1e-3..0.0).contains(distance), "{distance}");
        // The frame of the example is a box of 0.2 m, and lies 0.02 m below its centre.
        corners.push([position[0] > 0.0, position[1] > 0.0]);
        assert!((position[0].abs() - 0.1).abs() < 1e-6 && position[2].abs() < 1e-3);
        assert_eq!(normal, &[0.0, 0.0, 1.0]);
        // The force on the drone, which is the second body, is upwards.
        assert!((force[2] - WEIGHT / 4.0).abs() < 1e-3 * WEIGHT, "{force:?}");
    }
    corners.sort_unstable();
    assert_eq!(corners, [[false, false], [false, true], [true, false], [true, true]]);

    // Both are plain data for other programs, and asking does not change the flight.
    let json = serde_json::to_value(&contacts[0]).unwrap();
    assert_eq!(json["bodies"][1], "body/chassis");
    let before = session.states().clone();
    session.contacts(0).unwrap();
    assert_eq!(session.states(), &before);

    let touch = session.first_touch(0).unwrap().unwrap();
    assert_eq!(touch.bodies, ["body/world", "body/chassis"]);
    assert_eq!(touch.shapes, ["shape/floor", "shape/@1"]);
    session.reset().unwrap();
    assert_eq!(session.first_touch(0).unwrap(), None);

    assert!(matches!(session.contacts(1), Err(SessionError::Request(_))));
    assert!(matches!(session.first_touch(1), Err(SessionError::Request(_))));
}

/// "Touch means crash": the first touch is known at the step in which it happens, and
/// nothing pushes the drone back.
#[test]
fn a_touch_can_count_as_a_crash() {
    let changes =
        vec![set("contact/mode", "detect", None), set("body/chassis/position/z", "3", Some(1))];
    let mut session = falling(2, changes);
    let mut steps = 0;
    while session.first_touch(0).unwrap().is_none() {
        session.run(Length::Steps(1), Speed::Fast).unwrap();
        steps += 1;
    }
    let height = number(&session, "body/chassis/position/z", 0);
    let speed = number(&session, "body/chassis/velocity/z", 0);
    // It touches with a height below 0.02 m, but one step earlier it was above.
    assert!(height - speed * 0.002 < 0.02 && height - 2.0 * speed * 0.002 > 0.02, "{height}");
    assert!((200..230).contains(&steps), "{steps}");
    assert_eq!(session.first_touch(1).unwrap(), None);
    let contacts = session.contacts(0).unwrap();
    assert!(contacts.iter().all(|contact| contact.force == [0.0; 3]) && contacts.len() == 4);
    run(&mut session, 0.3);
    assert!(number(&session, "body/chassis/position/z", 0) < -0.5);
}

#[test]
fn a_limit_that_is_exceeded_gives_one_warning() {
    let changes = vec![
        set("contact/most", "3", None),
        set("solver/iterations", "1", None),
        set("body/chassis/position/z", "50", Some(0)),
    ];
    let mut session = falling(3, changes);
    // Two of three copies reach the floor.
    let warnings = run(&mut session, 1.0);
    let expected = "2 of 3 copies, the first of them copy 1, had more than 3 contacts at one \
                    moment, so only the deepest counted. Up to 1 were left out; set \
                    'contact/most' to 4 or more";
    assert_eq!(warnings[0], expected);
    assert!(warnings.len() == 2 && warnings[1].contains("'solver/iterations'"), "{warnings:?}");
    assert_eq!(number(&session, "contact/left_out", 1), 1.0);
    assert_eq!(number(&session, "contact/left_out", 0), 0.0);
    assert!(number(&session, "solver/unsolved_steps", 2) >= 1.0);
    // Not again, however long it goes on, but again after a reset.
    assert_eq!(run(&mut session, 1.0), [""; 0]);
    session.reset().unwrap();
    assert_eq!(run(&mut session, 1.0).len(), 2);
}

/// The value for hovering is that of free flight, also if the drone stands on the floor.
#[test]
fn a_drone_on_the_floor_still_says_what_it_needs_to_hover() {
    let session = falling(1, vec![set("body/chassis/position/z", "0.02", None)]);
    let hover = session.hover_control().unwrap().unwrap();
    assert!((hover - WEIGHT / 4.0).abs() < 1e-6, "{hover}");
}
