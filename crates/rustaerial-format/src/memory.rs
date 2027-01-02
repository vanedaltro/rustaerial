//! How much memory the parts of a model take, to ask [`Files::reserve`] for it first.
//!
//! These are estimates from above. They were measured with models that have very many of one
//! thing, up to the end of their loading, with some room for what a program keeps besides.

use rustaerial_dynamics::Workspace;
use rustaerial_model::{Model, ModelBuilder, Quantity};

use crate::document::Document;
use crate::files::Files;

/// For each byte of XML, and in addition for each element and each attribute in it, with a
/// message about a mistake there.
const XML: usize = 4;
const XML_ELEMENT: usize = 700;
const XML_ATTRIBUTE: usize = 650;
/// For each byte of a mesh. A vertex in a text can be as short as two letters.
pub(crate) const MESH: usize = 20;
/// For each vertex of a mesh, and in addition if its convex hull is needed.
pub(crate) const VERTEX: usize = 100;
pub(crate) const HULL: usize = 2700;
/// For each byte of a table.
pub(crate) const TABLE: usize = 16;
/// For a register, instruction, name or number in a table of an aircraft: as it is described, and
/// compiled.
pub(crate) const AIRCRAFT_PART: usize = 200;
/// For each line of a wind field: as a row, in its grid, and compiled.
pub(crate) const GRID_POINT: usize = 250;
/// For each number of a height field or keyframe.
pub(crate) const NUMBER: usize = 32;
/// For each pair of shapes that may touch.
const PAIR: usize = 300;

/// Asks for this many `things` that need `each` bytes. The error says why not.
pub(crate) fn reserve(files: &dyn Files, things: usize, each: usize) -> Result<(), String> {
    let bytes = things.saturating_mul(each) as u64;
    files.reserve(bytes).map_err(|error| error.to_string())
}

/// Asks for a text that is about to become a document.
pub(crate) fn reserve_xml(files: &dyn Files, text: &str) -> Result<(), String> {
    let count = |letter: u8| text.bytes().filter(|byte| *byte == letter).count();
    let (elements, attributes) = (count(b'<'), count(b'='));
    let sizes = [(text.len(), XML), (elements, XML_ELEMENT), (attributes, XML_ATTRIBUTE)];
    reserve(files, sizes.into_iter().map(|(count, each)| count.saturating_mul(each)).sum(), 1)
}

/// Asks for another document of the same size.
pub(crate) fn reserve_copy_of(files: &dyn Files, document: &Document) -> Result<(), String> {
    reserve(files, document.size(), XML_ELEMENT + XML_ATTRIBUTE)
}

/// For an element of the compiled model, with its name and its values.
pub(crate) fn of_element(name: &str) -> usize {
    match name {
        // These have few values that can be read or changed.
        "geom" | "site" | "camera" | "light" | "frame" | "replicate" | "inertial" => 2500,
        _ => 10_000,
    }
}

/// Asks for what building the model needs.
pub(crate) fn reserve_build(files: &dyn Files, builder: &ModelBuilder) -> Result<(), String> {
    reserve(files, builder.tested_pairs(), PAIR)
}

/// Asks for what it takes to simulate one copy.
pub(crate) fn reserve_copy(files: &dyn Files, model: &Model<f64>) -> Result<(), String> {
    files.reserve(bytes_for_copies(model, 1)).map_err(|error| error.to_string())
}

/// How many bytes of memory it takes to simulate so many copies of a model, estimated from
/// above, for [`Files::reserve`]. Loading a model has asked for one copy already.
#[must_use]
pub fn bytes_for_copies(model: &Model<f64>, copies: usize) -> u64 {
    let numbers: usize = Quantity::ALL.into_iter().map(|quantity| quantity.size(model)).sum();
    // The state is kept as the start, as the present one, and while it is changed.
    let states = numbers.saturating_mul(4 * size_of::<f64>()).saturating_mul(copies);
    // Each thread that works has one.
    let threads = std::thread::available_parallelism().map_or(1, usize::from).min(copies);
    states.saturating_add(Workspace::bytes_for(model).saturating_mul(threads)) as u64
}
