//! Where each number of each copy is in the two packed buffers.
//!
//! The buffer `state` has what a step changes, `inputs` what it only reads. In each, one region
//! for each quantity follows the other, and a region is the array of
//! [`BatchState`](rustaerial::model::BatchState) as it is. A quantity that a model does not have
//! takes no room.

use std::fmt::Write;

use rustaerial::model::{Model, Quantity};

/// The quantities in `state`, with their names in shaders.
pub const STATE: [(Quantity, &str); 5] = [
    (Quantity::Positions, "POSITIONS"),
    (Quantity::Velocities, "VELOCITIES"),
    (Quantity::Activations, "ACTIVATIONS"),
    (Quantity::Rotors, "ROTOR_STATES"),
    (Quantity::Batteries, "BATTERY_STATES"),
];

/// The quantities in `inputs`.
pub const INPUTS: [(Quantity, &str); 5] = [
    (Quantity::Controls, "CONTROLS"),
    (Quantity::JointForces, "JOINT_FORCES"),
    (Quantity::BodyForces, "BODY_FORCES"),
    (Quantity::Masses, "MASSES"),
    (Quantity::Variation, "VARIATION"),
];

/// One quantity in a buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    pub quantity: Quantity,
    /// Its name in shaders: `NAME` is `offset`, and `NAME_SIZE` is `size`.
    pub name: &'static str,
    /// The numbers of each copy in the regions before it.
    pub offset: usize,
    /// The numbers of each copy.
    pub size: usize,
}

/// The regions of both buffers. Does not depend on the number of copies.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Copies in a block. `None` puts all copies in one block, so that the buffer is a table of
    /// elements by copies.
    pub width: Option<usize>,
    pub state: Vec<Region>,
    pub inputs: Vec<Region>,
}

impl Layout {
    pub fn new(model: &Model<f32>, width: Option<usize>) -> Self {
        let regions = |quantities: &[(Quantity, &'static str)]| {
            let mut offset = 0;
            let region = |&(quantity, name): &(Quantity, &'static str)| {
                let size = quantity.size(model);
                offset += size;
                Region { quantity, name, offset: offset - size, size }
            };
            quantities.iter().map(region).collect()
        };
        Self { width, state: regions(&STATE), inputs: regions(&INPUTS) }
    }

    /// The width that a `BatchState` of so many copies needs.
    pub fn batch_width(&self, copies: usize) -> usize {
        self.width.unwrap_or(copies)
    }

    /// The numbers of each copy in a buffer.
    pub fn numbers(regions: &[Region]) -> usize {
        regions.iter().map(|region| region.size).sum()
    }

    /// The region of a quantity, and whether it is in `state`.
    pub fn region(&self, quantity: Quantity) -> Option<(Region, bool)> {
        let find = |regions: &[Region]| regions.iter().copied().find(|r| r.quantity == quantity);
        find(&self.state)
            .map(|region| (region, true))
            .or_else(|| find(&self.inputs).map(|region| (region, false)))
    }

    /// The constants for the shader.
    pub fn header(&self) -> String {
        let mut text = format!("const WIDTH = {}u;\n", self.width.unwrap_or(0));
        for Region { name, offset, size, .. } in self.state.iter().chain(&self.inputs) {
            // Writing to a String cannot fail.
            let _ = writeln!(text, "const {name} = {offset}u;\nconst {name}_SIZE = {size}u;");
        }
        for (number, name) in FAILURES.iter().enumerate() {
            let _ = writeln!(text, "const {} = {}u;", name.1, number + 1);
        }
        text
    }
}

/// The numbers with which a kernel says what would not be finite, beginning at 1.
pub const FAILURES: [(Quantity, &str); 4] = [
    (Quantity::Rotors, "FAILED_ROTORS"),
    (Quantity::Velocities, "FAILED_VELOCITIES"),
    (Quantity::Positions, "FAILED_POSITIONS"),
    (Quantity::Batteries, "FAILED_BATTERIES"),
];
