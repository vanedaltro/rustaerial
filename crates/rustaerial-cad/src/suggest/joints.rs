//! Finds hinges between parts, among all the pins that are in holes.

use std::collections::HashMap;
use std::fmt::Write as _;

use rustaerial_math::Vec3;

use super::rotors::Found;
use super::{bounds, words};
use crate::{Assembly, Confidence, Joint, JointHint, JointKind};

/// The most pins in holes that are looked at.
const HINTS: usize = 2_000;

/// Hinges that the pins and holes of a file suggest.
///
/// Most pins in holes are screws, which hold and do not turn. Two parts that touch at pins
/// with different axes cannot turn either. Rotors have an axis of their own.
pub(super) fn find(assembly: &Assembly, rotors: &Found) -> Vec<Joint> {
    let is_rotor = |part: usize| {
        let mut own = rotors.propellers.iter().chain(&rotors.motors);
        own.any(|(rotor, _)| assembly.is_within(part, *rotor) || assembly.is_within(*rotor, part))
    };
    let copies = Copies::new(assembly);
    let hints: Vec<&JointHint> = assembly
        .joints
        .iter()
        .take(HINTS)
        .filter(|hint| {
            hint.kind == JointKind::Hinge
                && !hint.parts.iter().any(|part| is_rotor(*part) || copies.is_fastener(assembly, *part))
                // Guards and motor mounts are round about rotors, and do not turn.
                && !rotors.places.iter().any(|place| {
                    let gap = hint.frame.position - place.center;
                    place.axis.cross(gap).norm() < 1e-3
                        && place.axis.dot(hint.frame.axis_z()).abs() > 0.999
                })
        })
        .collect();
    let line = |hint: &JointHint| (hint.frame.position, hint.frame.axis_z());
    let is_one_line = |a: &JointHint, b: &JointHint| {
        let ((from, along), (to, other)) = (line(a), line(b));
        along.dot(other).abs() > 0.9999 && along.cross(to - from).norm() < 1e-4
    };
    let pair = |hint: &JointHint| {
        let [a, b] = hint.parts;
        [a.min(b), a.max(b)]
    };
    let mut found: Vec<Joint> = Vec::new();
    let mut lines: Vec<&JointHint> = Vec::new();
    for hint in &hints {
        let same_pair: Vec<_> = hints.iter().filter(|own| pair(own) == pair(hint)).collect();
        if same_pair.iter().any(|own| !is_one_line(own, hint)) {
            continue;
        }
        // A shaft in two bearings is one hinge.
        if lines.iter().any(|own| is_one_line(own, hint)) {
            continue;
        }
        let bearings = hints.iter().filter(|own| is_one_line(own, hint)).count();
        let is_named = hint.parts.iter().any(|part| turns_by_name(&assembly.parts[*part].name));
        let mut confidence = hint.confidence;
        let mut reason = hint.reason.clone();
        if bearings > 1 {
            // Tubes that are pushed into others do that too, so it does not count more.
            let _ = write!(reason, "; {bearings} pins and holes are on this line");
        }
        if is_named {
            confidence = confidence.max(Confidence::Medium);
            reason += "; a name says that something turns";
        }
        if confidence == Confidence::Low {
            continue;
        }
        lines.push(hint);
        let moving = smaller(assembly, hint.parts);
        let name = words::plain_name(&assembly.parts[moving].name);
        let number = found.iter().filter(|own| own.name.starts_with(&name)).count() + 1;
        let name = if number == 1 { name } else { format!("{name}_{number}") };
        reason += "; the smaller part is taken to move, so add all that is fixed to it";
        let (position, axis) = line(hint);
        let tidy = |v: Vec3<f64>| v.to_array().map(|side| super::rotors::tidy(side, 1e-6));
        found.push(Joint {
            name,
            kind: JointKind::Hinge,
            parts: vec![assembly.parts[moving].path.clone()],
            position: tidy(position),
            axis: tidy(axis),
            range: None,
            confirmed: false,
            confidence: Some(confidence),
            reason,
        });
    }
    found
}

/// How often each shape and each name are there.
struct Copies<'a> {
    shapes: HashMap<Option<usize>, usize>,
    names: HashMap<&'a str, usize>,
}

impl<'a> Copies<'a> {
    fn new(assembly: &'a Assembly) -> Self {
        let mut own = Self { shapes: HashMap::new(), names: HashMap::new() };
        for part in assembly.parts.iter().filter(|part| part.shape.is_some()) {
            *own.shapes.entry(part.shape).or_default() += 1;
            *own.names.entry(base(&part.path)).or_default() += 1;
        }
        own
    }

    /// Whether a part is a screw or something else that only holds others. Some programs
    /// give no names, so many copies of a part count too.
    fn is_fastener(&self, assembly: &Assembly, part: usize) -> bool {
        let own = &assembly.parts[part];
        let copies = self.shapes.get(&own.shape).max(self.names.get(base(&own.path)));
        words::holds_others(&own.name) || copies.is_some_and(|copies| *copies > 4)
    }
}

/// The path without the number that tells copies apart.
fn base(path: &str) -> &str {
    path.rsplit_once('#').map_or(path, |(base, _)| base)
}

fn turns_by_name(name: &str) -> bool {
    words::has(name, &["bearing", "gimbal", "hinge", "lozysk", "pan!", "pivot", "servo", "tilt"])
}

/// The one of two parts with the smaller box.
fn smaller(assembly: &Assembly, parts: [usize; 2]) -> usize {
    let size = |part: usize| {
        bounds(assembly, part).map_or(f64::INFINITY, |[low, high]| (high - low).norm())
    };
    let [a, b] = parts;
    if size(a) <= size(b) { a } else { b }
}
