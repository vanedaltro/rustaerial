//! STL. The reader is that of rustscape. Here, a text with several solids becomes several
//! parts.

use rustscape_multibody::Mesh;

use super::tree::{Tree, too_many};
use super::{HERE, scale, unit_of};
use crate::mesh::{self, Piece};
use crate::{Assembly, CadError, Format, Settings, Surface, Watch};

pub(super) fn read(
    name: &str,
    bytes: &[u8],
    settings: &Settings,
    watch: &Watch,
) -> Result<Assembly, CadError> {
    let unit = unit_of(settings);
    let mut tree = Tree::new(name, Format::Stl, unit, settings, watch);
    // First as a whole, because a message about a part of it would have the wrong line.
    let whole = parse(name, bytes, scale(unit))?;
    if whole.triangles.len() > settings.limits.triangles {
        return Err(too_many(name, settings.limits.triangles));
    }
    let mut solids = solids(bytes, settings.limits.parts);
    let is_single = solids.len() < 2;
    if is_single {
        solids = vec![(tree.stem(), bytes)];
    }
    watch.begin(solids.len());
    for (called, text) in solids {
        let index = tree.part(&called, None, HERE, None)?;
        let surface = if is_single {
            whole.clone()
        } else {
            // It can only be empty, because the whole could be read.
            parse(name, text, scale(unit)).unwrap_or_default()
        };
        let path = &tree.assembly.parts[index].path;
        let shape = mesh::checked(Piece { name: called, color: None, surface })
            .map_err(|why| CadError::new(name, why).part(path))?;
        let mut shapes = tree.shapes(vec![shape])?;
        tree.fill(index, &mut shapes)?;
    }
    Ok(tree.assembly)
}

fn parse(name: &str, bytes: &[u8], scale: f64) -> Result<Surface, CadError> {
    let mesh = Mesh::read(".stl", bytes, scale).map_err(|error| {
        let why = error.message.replace("cannot use the mesh `.stl`: ", "cannot be used: ");
        CadError::new(name, why)
    })?;
    mesh::from_mesh(&mesh).ok_or_else(|| CadError::new(name, "has too many corners"))
}

/// The solids in a text, with their names. None if there is only one, if the file is
/// binary, or if there are more than `most`, which then are the skin of something else.
fn solids(bytes: &[u8], most: usize) -> Vec<(String, &[u8])> {
    if bytes.contains(&0) {
        return Vec::new();
    }
    let mut found: Vec<(String, &[u8])> = Vec::new();
    let (mut start, mut at) = (0, 0);
    let mut name = String::new();
    for line in bytes.split_inclusive(|byte| *byte == b'\n') {
        at += line.len();
        let text = line.trim_ascii();
        let begins = |word: &str| {
            text.get(..word.len()).is_some_and(|own| own.eq_ignore_ascii_case(word.as_bytes()))
        };
        if begins("solid") {
            String::from_utf8_lossy(&text[5..]).trim().clone_into(&mut name);
        } else if begins("endsolid") {
            let called = if name.is_empty() { "solid" } else { &name };
            found.push((called.to_owned(), &bytes[start..at]));
            start = at;
            if found.len() > most {
                return Vec::new();
            }
        }
    }
    // What stands behind the last end would be lost.
    if bytes[start..].trim_ascii().is_empty() { found } else { Vec::new() }
}
