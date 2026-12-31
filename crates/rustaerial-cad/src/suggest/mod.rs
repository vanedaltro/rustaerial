//! Finds what a file does not say.

mod at;
mod axes;
mod blades;
mod joints;
mod parts;
mod rotors;
mod round;
mod words;

pub use at::{joint_at, rotor_at, sensor_at};
use words::Meaning;

use rustaerial_math::Vec3;

use crate::surface::around;
use crate::{
    Assembly, AxesSettings, Joint, PartSettings, Rotor, Sensor, Settings, UnitChoice, UnitSource,
};

/// A guess with its reason. [`Settings::add`] puts it into the settings, unconfirmed.
#[derive(Clone, Debug, PartialEq)]
pub enum Suggestion {
    /// The unit of the file.
    Unit(UnitChoice),
    /// What a part is for, or what it is made of.
    Part(PartSettings),
    /// A rotor.
    Rotor(Rotor),
    /// A joint.
    Joint(Joint),
    /// A sensor or a camera.
    Sensor(Sensor),
    /// How the vehicle lies in the file. [`Settings::add`] refuses it, because axes
    /// in the settings always have an effect. Who agrees sets `axes` to it.
    Axes(AxesSettings, String),
}

impl Suggestion {
    /// Why it was guessed.
    #[must_use]
    pub fn reason(&self) -> &str {
        match self {
            Self::Unit(own) => &own.reason,
            Self::Part(own) => &own.reason,
            Self::Rotor(own) => &own.reason,
            Self::Joint(own) => &own.reason,
            Self::Sensor(own) => &own.reason,
            Self::Axes(_, reason) => reason,
        }
    }
}

/// Looks for what the settings do not have yet. Nothing is changed.
///
/// Rotors are looked for at propellers, which have a name that says so, or are flat, twisted
/// and there more than once. Without them, motors count, and without those the holes for
/// motors, which only a STEP file has. Joints come from the pins and holes of a STEP file,
/// without those of screws. Batteries, cameras and other parts are known by their names.
///
/// How the vehicle lies ([`Suggestion::Axes`]) comes before the rotors, whose directions and
/// names fit it.
#[must_use]
pub fn suggest(assembly: &Assembly, settings: &Settings) -> Vec<Suggestion> {
    let mut found = Vec::new();
    if settings.unit.is_none() {
        found.extend(unit(assembly).map(Suggestion::Unit));
    }
    let things = things(assembly);
    let old = settings.axes.unwrap_or_default();
    let rotors = rotors::find(assembly, &things, old.up.vector());
    // Who has set them has looked at the vehicle.
    let axes = match settings.axes {
        None => axes::suggest(assembly, &things, &rotors.places),
        Some(_) => None,
    };
    let own = axes.as_ref().map_or(old, |(own, _)| *own);
    let rotors =
        if own.up == old.up { rotors } else { rotors::find(assembly, &things, own.up.vector()) };
    found.extend(axes.map(|(own, reason)| Suggestion::Axes(own, reason)));

    let parts = parts::roles(assembly, &things, &rotors);
    let is_new = |own: &PartSettings| settings.parts.iter().all(|old| old.path != own.path);
    found.extend(parts.into_iter().filter(is_new).map(Suggestion::Part));
    // Who has rotors has looked at them, so another one would only be in the way.
    if settings.rotors.is_empty() {
        let rotors = rotors::suggestions(assembly, &rotors.places, &own);
        found.extend(rotors.into_iter().map(Suggestion::Rotor));
    }
    if settings.joints.is_empty() {
        let joints = joints::find(assembly, &rotors);
        found.extend(joints.into_iter().map(Suggestion::Joint));
    }
    if settings.sensors.is_empty() {
        let sensors = parts::sensors(assembly, &things, &own);
        found.extend(sensors.into_iter().map(Suggestion::Sensor));
    }
    found
}

/// A part with a shape, and what its name says.
struct Thing {
    /// Its place in the list of parts.
    part: usize,
    /// The part with the name that says something: itself, or one around it.
    owner: usize,
    shape: Option<usize>,
    meaning: Option<Meaning>,
    /// Whether its name says that it only holds or protects something.
    helps: bool,
}

fn things(assembly: &Assembly) -> Vec<Thing> {
    let shown = assembly.parts.iter().enumerate().filter(|(_, part)| part.shape.is_some());
    let things = shown.map(|(index, part)| {
        let mut owner = index;
        let mut meaning = words::meaning(&part.name);
        // "Body 1" says nothing, but the part that it is in can.
        while meaning.is_none() && words::says_nothing(&assembly.parts[owner].name) {
            let Some(parent) = assembly.parts[owner].parent else { break };
            // The whole is called after what is special about it, such as its motors.
            if assembly.parts[parent].parent.is_none() {
                break;
            }
            owner = parent;
            meaning = words::meaning(&assembly.parts[owner].name);
        }
        let owner = if meaning.is_some() { owner } else { index };
        Thing { part: index, owner, shape: part.shape, meaning, helps: words::helps(&part.name) }
    });
    things.collect()
}

/// The box around a part and all in it, along the axes of the file.
fn bounds(assembly: &Assembly, part: usize) -> Option<[Vec3<f64>; 2]> {
    let inner = (0..assembly.parts.len()).filter(|own| assembly.is_within(*own, part));
    let boxes = inner.filter_map(|own| {
        let surface = assembly.shape_of(own)?.surface.as_ref()?;
        Some(surface.bounds(&assembly.parts[own].frame))
    });
    boxes.reduce(around)
}

/// The unit that was taken for a file without one, with the size that it gives.
fn unit(assembly: &Assembly) -> Option<UnitChoice> {
    let UnitSource::Assumed(length) = assembly.unit else { return None };
    let size = size(assembly)?;
    let [x, y, z] = size.map(|side| crate::write::rounded(side / 1e-3, 4));
    let reason = format!(
        "the file does not say its unit; in {length} the whole is {x} mm x {y} mm x {z} mm"
    );
    Some(UnitChoice { length, confirmed: false, reason })
}

/// The sides of the box around everything, in m along the axes of the file.
fn size(assembly: &Assembly) -> Option<[f64; 3]> {
    let boxes = assembly.parts.iter().enumerate().filter_map(|(index, part)| {
        let surface = assembly.shape_of(index)?.surface.as_ref()?;
        Some(surface.bounds(&part.frame))
    });
    let [low, high] = boxes.reduce(around)?;
    Some((high - low).to_array())
}
