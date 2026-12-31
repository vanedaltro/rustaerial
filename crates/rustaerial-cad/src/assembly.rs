use std::sync::Arc;

use rustaerial_math::Frame;

use crate::{Confidence, Format, JointKind, Mass, Note, Surface, UnitSource};

/// What a CAD file has: a tree of parts. Lengths are in m, in the axes of the file.
#[derive(Clone, Debug)]
pub struct Assembly {
    /// The name of the file, without its folder.
    pub file: String,
    /// How it is written.
    pub format: Format,
    /// Where the size comes from.
    pub unit: UnitSource,
    /// All parts, each behind the one that it is in.
    pub parts: Vec<Part>,
    /// The shapes of the parts. Copies of a part share one.
    pub shapes: Vec<Arc<Shape>>,
    /// Joints that the shapes suggest. Only a STEP file has them.
    pub joints: Vec<JointHint>,
    /// What was left out of the file, or cannot be used.
    pub notes: Vec<Note>,
}

/// A part in its place. A part that several others are in often has no shape of its own.
#[derive(Clone, Debug)]
pub struct Part {
    /// What the file calls it.
    pub name: String,
    /// The names of the parts around it and its own, with `/` between them. No other part
    /// has the same, so settings name parts by it.
    pub path: String,
    /// The part that it is in, as a place in [`Assembly::parts`].
    pub parent: Option<usize>,
    /// Where it is in the whole assembly, not in its parent.
    pub frame: Frame<f64>,
    /// Its shape, as a place in [`Assembly::shapes`].
    pub shape: Option<usize>,
    /// The holes, pins and flat faces of it and of the solids directly in it, in its own
    /// frame. Only a STEP file has them.
    pub features: Arc<[Feature]>,
}

/// One solid, in the frame of its part.
#[derive(Clone, Debug)]
pub struct Shape {
    /// What the file calls it.
    pub name: String,
    /// Red, green and blue from 0 to 1.
    pub color: Option<[f64; 3]>,
    /// Its triangles, if it can be shown.
    pub surface: Option<Surface>,
    /// Its volume, as the mass that it has with a density of 1 kg/m³. For a STEP file it
    /// comes from the exact faces and not from the triangles. `None` if it is not known.
    pub volume: Option<Mass>,
}

/// A place on a part to which another one can be fixed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Feature {
    /// What it is.
    pub kind: FeatureKind,
    /// Its middle. The z axis is that of the hole or pin, or points out of the flat face.
    pub frame: Frame<f64>,
    /// The radius of a hole or pin.
    pub radius: Option<f64>,
    /// The length of a hole or pin.
    pub length: Option<f64>,
    /// The area of a flat face.
    pub area: Option<f64>,
}

/// What a [`Feature`] is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FeatureKind {
    /// A round hole.
    Hole,
    /// A round pin, or the round outside of a part.
    Pin,
    /// A flat face.
    Flat,
}

/// A joint that the shapes of two parts suggest.
#[derive(Clone, Debug, PartialEq)]
pub struct JointHint {
    /// How the parts can move against each other.
    pub kind: JointKind,
    /// Both parts, as places in [`Assembly::parts`].
    pub parts: [usize; 2],
    /// Where it is in the assembly. It turns about the z axis or slides along it.
    pub frame: Frame<f64>,
    /// How much speaks for it.
    pub confidence: Confidence,
    /// Why, in one or two sentences.
    pub reason: String,
}

impl Assembly {
    /// The part with this path.
    #[must_use]
    pub fn find(&self, path: &str) -> Option<usize> {
        self.parts.iter().position(|part| part.path == path)
    }

    /// Whether a part is another one or somewhere in it.
    #[must_use]
    pub fn is_within(&self, part: usize, other: usize) -> bool {
        let mut open = Some(part);
        while let Some(own) = open {
            if own == other {
                return true;
            }
            open = self.parts.get(own).and_then(|part| part.parent);
        }
        false
    }

    /// The shape of a part.
    #[must_use]
    pub fn shape_of(&self, part: usize) -> Option<&Arc<Shape>> {
        self.shapes.get(self.parts.get(part)?.shape?)
    }
}
