//! The batteries, and the speeds of the rotors.

use rustaerial_live::Document;
use rustaerial_session::PartKind;

use crate::paper::{Paper, fixed};
use crate::text::{fit, fixed_or_dash};
use crate::theme::Ink;

/// Where numbers end, and the bar of a rotor begins and how long it is.
const END: u16 = 22;
const BAR: u16 = 13;
const BAR_LENGTH: u8 = 4;

pub fn write(document: &mut Document, paper: &mut Paper) {
    paper.title("Rotors", false);
    let mut paths = [Vec::new(), Vec::new()];
    for part in document.parts() {
        match part.kind {
            PartKind::Battery => paths[0].push((part.path.clone(), part.name.clone())),
            PartKind::Rotor => paths[1].push((part.path.clone(), part.name.clone())),
            _ => {}
        }
    }
    let [mut batteries, mut rotors] = paths;
    if rotors.is_empty() && batteries.is_empty() {
        paper.text(1, 1, Ink::Faint, "There are none.");
        return;
    }
    let rows = usize::from(paper.size().rows.saturating_sub(1));
    let all = batteries.len() + rotors.len();
    batteries.truncate(if rotors.is_empty() { rows / 2 } else { rows / 4 });
    let left = rows - 2 * batteries.len();
    if batteries.len() + rotors.len() < all || rotors.len() > left {
        rotors.truncate(left.saturating_sub(1));
        let text = format!("and {} more, see Values", all - batteries.len() - rotors.len());
        paper.text(1, paper.size().rows - 1, Ink::Faint, &text);
    }
    let mut row = 1;
    for (path, name) in batteries {
        battery(document, paper, row, &path, &name);
        row += 2;
    }
    let speeds: Vec<Option<f64>> =
        rotors.iter().map(|(path, _)| document.number(&format!("{path}/speed"))).collect();
    let most = speeds.iter().flatten().fold(0.0_f64, |most, speed| most.max(speed.abs()));
    for ((path, name), speed) in rotors.iter().zip(speeds) {
        paper.text(1, row, Ink::Text, &fit(name, BAR - 2));
        let works = document.number(&format!("{path}/effectiveness"));
        match works {
            Some(share) if share <= 0.0 => {
                paper.text(BAR, row, Ink::Bad, "fail");
            }
            Some(share) if share < 1.0 => {
                paper.text(BAR, row, Ink::Warning, &format!("{}%", fixed(100.0 * share, 0)));
            }
            _ => {
                paper.text(BAR, row, Ink::Accent, &bar(speed.unwrap_or(0.0).abs() / most));
            }
        }
        paper.text_before(END, row, Ink::Strong, &fixed_or_dash(speed, 0));
        paper.text(END + 1, row, Ink::Faint, "rad/s");
        row += 1;
    }
}

fn battery(document: &mut Document, paper: &mut Paper, row: u16, path: &str, name: &str) {
    let number = |document: &mut Document, value: &str, factor: f64, digits| {
        let number = document.number(&format!("{path}/{value}"));
        fixed_or_dash(number.map(|number| factor * number), digits)
    };
    let left = document.number(&format!("{path}/charge_left"));
    let ink = match left {
        Some(..0.1) => Ink::Bad,
        Some(..0.25) => Ink::Warning,
        _ => Ink::Strong,
    };
    paper.text(1, row, Ink::Text, &fit(name, END - 8));
    let charge = number(document, "charge_left", 100.0, 1);
    paper.text_before(END, row, ink, &charge);
    paper.text(END + 1, row, Ink::Faint, "% left");
    let voltage = number(document, "voltage", 1.0, 2);
    paper.text_before(BAR - 3, row + 1, Ink::Strong, &voltage);
    paper.text(BAR - 2, row + 1, Ink::Faint, "V");
    let current = number(document, "current", 1.0, 1);
    paper.text_before(END, row + 1, Ink::Strong, &current);
    paper.text(END + 1, row + 1, Ink::Faint, "A");
}

/// A share from 0 to 1 as a bar, in eighths of a character.
fn bar(share: f64) -> String {
    const PARTS: [&str; 8] =
        ["", "\u{258f}", "\u{258e}", "\u{258d}", "\u{258c}", "\u{258b}", "\u{258a}", "\u{2589}"];
    if share.is_nan() {
        return String::new();
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a few eighths")]
    let eighths = (share.clamp(0.0, 1.0) * 8.0 * f64::from(BAR_LENGTH) + 0.5 + 1e-6) as usize;
    "\u{2588}".repeat(eighths / 8) + PARTS[eighths % 8]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bar_is_as_long_as_its_share() {
        assert_eq!(bar(1.0), "████");
        assert_eq!(bar(0.5), "██");
        assert_eq!(bar(0.53125), "██▏");
        // All stand still.
        assert_eq!([bar(0.0), bar(f64::NAN), bar(f64::INFINITY)], ["", "", "████"]);
    }
}
