//! Where the vehicle is, how it is turned, and how fast.

use rustaerial_live::Document;
use rustaerial_math::{Mat3, Quat};

use crate::paper::Paper;
use crate::text::{fit, fixed_or_dash};
use crate::theme::Ink;

/// The body whose motion is shown: the vehicle, or whatever a person chose in a model in which
/// nothing moves freely.
pub fn shown_body(document: &Document) -> Option<usize> {
    let chosen = || Some(document.parts().get(document.chosen()?)?.body).filter(|body| *body > 0);
    document.vehicle().or_else(chosen)
}

pub fn write(document: &mut Document, paper: &mut Paper) {
    paper.title("Flight", false);
    let Some(body) = shown_body(document) else {
        paper.text(1, 1, Ink::Faint, "Nothing here moves freely.");
        paper.text(1, 2, Ink::Faint, "Choose a body among the parts.");
        return;
    };
    let Some(part) = document.parts().get(body).cloned() else { return };
    paper.text(1, 1, Ink::Faint, &fit(&part.name, paper.size().columns.saturating_sub(2)));
    // Read by their names, so a recording shows what it has, and all is as the command line
    // gives it.
    let mut read = |name: &str, components: &[&str]| -> Option<Vec<f64>> {
        let number =
            |component: &&str| document.number(&format!("{}/{name}/{component}", part.path));
        components.iter().map(number).collect()
    };
    let position = read("position", &["x", "y", "z"]);
    let velocity = read("velocity", &["x", "y", "z"]);
    let turning = read("angular_velocity", &["x", "y", "z"]);
    let angles = read("attitude", &["w", "x", "y", "z"]).map(|numbers| {
        let [w, x, y, z] = [numbers[0], numbers[1], numbers[2], numbers[3]];
        attitude(Quat { w, x, y, z }.to_matrix()).map(f64::to_degrees)
    });
    let part = |numbers: &Option<Vec<f64>>, index: usize| numbers.as_ref().map(|all| all[index]);
    let length = |numbers: &Option<Vec<f64>>| {
        numbers.as_ref().map(|all| all.iter().map(|number| number * number).sum::<f64>().sqrt())
    };

    let rows = [
        ("Height", part(&position, 2), 2, "m"),
        ("Speed", length(&velocity), 2, "m/s"),
        ("Climb", part(&velocity, 2), 2, "m/s"),
        ("Roll", angles.map(|all| all[0]), 1, "deg"),
        ("Pitch", angles.map(|all| all[1]), 1, "deg"),
        ("Heading", angles.map(|all| all[2]), 1, "deg"),
        ("Turning", length(&turning).map(f64::to_degrees), 1, "deg/s"),
    ];
    for (row, (name, number, digits, unit)) in (2..).zip(rows) {
        paper.text(1, row, Ink::Text, name);
        paper.text_before(22, row, Ink::Strong, &fixed_or_dash(number, digits));
        paper.text(23, row, Ink::Faint, unit);
    }
    let across = [0, 1].map(|index| fixed_or_dash(part(&position, index), 2));
    paper.text(1, 9, Ink::Text, "At");
    let start = paper.text(4, 9, Ink::Faint, "x ");
    let end = paper.text(start, 9, Ink::Strong, &fit(&across[0], 9));
    let start = paper.text(end.max(14) + 2, 9, Ink::Faint, "y ");
    paper.text(start, 9, Ink::Strong, &across[1]);
}

/// Roll, pitch and heading in radians, for a body that looks along its x axis with z up.
/// Positive is: the right side goes down, the nose goes up, and a turn to the left from the
/// x axis of the world.
fn attitude(rotation: Mat3<f64>) -> [f64; 3] {
    let Mat3 { x, y, z } = rotation;
    // Rounding can give a little more than 1.
    [z.y.atan2(z.z), z.x.clamp(-1.0, 1.0).asin(), y.x.atan2(x.x)]
}

#[cfg(test)]
mod tests {
    use rustaerial_math::{Quat, Vec3};
    use rustaerial_session::{Change, LoadRequest, Session};
    use termite::Size;

    use super::*;
    use crate::testing::{lines, theme};

    /// Each number is in its row, in the unit that stands behind it.
    #[test]
    fn a_tilted_vehicle_has_its_angles_in_degrees() {
        let turn =
            |x, y, z, degrees: f64| Quat::from_axis_angle(Vec3 { x, y, z }, degrees.to_radians());
        let Quat { w, x, y, z } =
            turn(0.0, 0.0, 1.0, 30.0) * turn(0.0, 1.0, 0.0, -20.0) * turn(1.0, 0.0, 0.0, 10.0);
        let changes = [
            format!("body/chassis/attitude={w} {x} {y} {z}"),
            "body/chassis/angular_velocity=0.6 0 0.8".into(),
            "body/chassis/velocity=3 0 -4".into(),
            "body/chassis/position=1.25 -2.5 7".into(),
        ];
        let changes = changes.iter().map(|change| Change::from_text(change).unwrap()).collect();
        let example = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
        let request = LoadRequest { changes, ..LoadRequest::file(example) };
        let session = Session::load(&request).unwrap();
        let mut document = Document::new(session, String::new(), || {}).unwrap();
        let size = Size::new(30, 10);
        let theme = theme();
        let mut paper = Paper::new(size, &theme);
        write(&mut document, &mut paper);
        let shown: Vec<Vec<String>> = lines(paper.node(1), size)[2..]
            .iter()
            .map(|line| line.split_whitespace().map(Into::into).collect())
            .collect();
        let wanted = [
            "Height 7.00 m",
            "Speed 5.00 m/s",
            "Climb -4.00 m/s",
            "Roll 10.0 deg",
            "Pitch 20.0 deg",
            "Heading 30.0 deg",
            "Turning 57.3 deg/s",
            "At x 1.25 y -2.50",
        ];
        assert_eq!(shown, wanted.map(|line| line.split(' ').collect::<Vec<_>>()));
    }

    #[test]
    fn attitude_has_the_signs_of_the_panel() {
        let turn = |x, y, z, angle| {
            attitude(Quat::from_axis_angle(Vec3 { x, y, z }, angle).to_matrix())
                .map(|angle| (angle * 1e6).round() / 1e6)
        };
        // Around the axis to the front: the left side goes up, so the right one goes down.
        assert_eq!(turn(1.0, 0.0, 0.0, 0.5), [0.5, 0.0, 0.0]);
        // Around the axis to the left: the nose goes down.
        assert_eq!(turn(0.0, 1.0, 0.0, 0.5), [0.0, -0.5, 0.0]);
        assert_eq!(turn(0.0, 0.0, 1.0, -0.5), [0.0, 0.0, -0.5]);
    }
}
