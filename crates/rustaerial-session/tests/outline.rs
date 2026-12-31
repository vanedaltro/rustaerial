//! The parts of a model as a tree.

mod common;

use common::{EVERYTHING, quadrotor};
use rustaerial_session::{LoadRequest, PartKind, Session};

#[test]
fn every_part_hangs_on_its_body_and_has_values() {
    for request in [LoadRequest::file(quadrotor()), LoadRequest::text(EVERYTHING)] {
        let session = Session::load(&request).unwrap();
        let model = session.model();
        let parts = session.outline();
        let count = [
            model.bodies().len(),
            model.joints().len(),
            model.actuators().len(),
            model.rotors().len(),
            model.sensors().len(),
            model.batteries().len(),
        ];
        assert_eq!(parts.len(), count.iter().sum::<usize>());
        for (number, part) in parts.iter().enumerate() {
            assert_eq!(part.parent.is_none(), number == 0);
            assert!(part.parent.is_none_or(|parent| parent < number));
            if part.kind == PartKind::Body {
                assert_eq!(part.body, number);
            } else {
                assert_eq!(part.parent, Some(part.body), "{part:?}");
            }
            // The world itself does not move and has nothing to show.
            let has_values =
                session.values().any(|info| info.path.starts_with(&format!("{}/", part.path)));
            assert!(has_values || number == 0, "{part:?}");
        }
    }
}

#[test]
fn rotors_and_sensors_are_on_the_body_that_carries_them() {
    let session = Session::load(&LoadRequest::file(quadrotor())).unwrap();
    let parts = session.outline();
    let of = |path: &str| {
        let part = parts.iter().find(|part| part.path == path).unwrap();
        parts[part.parent.unwrap()].name.clone()
    };
    for path in ["rotor/front_left", "actuator/m1", "sensor/gyro"] {
        assert_eq!(of(path), "chassis", "{path}");
    }
    assert_eq!(of("battery/pack"), "world");
}
