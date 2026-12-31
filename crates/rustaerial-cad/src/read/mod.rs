//! Reads files. Each format has a file of its own here.

mod gltf;
mod obj;
mod polygon;
mod step;
mod stl;
mod tree;

use std::fs::File;
use std::io::Read as _;
use std::path::Path;

use rustaerial_format::{Files, Folder, Memory};
use rustaerial_math::{Frame, Vec3};

use crate::{Assembly, CadError, Note, Settings, Unit, UnitSource, Watch};

/// How a file is written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// STEP: exact solids, assemblies, names, colours and units.
    Step,
    /// STL: triangles alone, without names and units.
    Stl,
    /// OBJ: triangles with names and colours, without units.
    Obj,
    /// glTF 2.0, as text or in one binary file: triangles with names, colours and places,
    /// in m. The y axis of the file, which points upwards, becomes z, and its z axis
    /// becomes -y, as in the CAD programs that write it.
    Gltf,
}

/// Reads a file from the disk, and those that it names, such as the materials of an OBJ
/// file. They must be in its folder or in folders inside that.
///
/// # Errors
///
/// If the file cannot be read, is damaged, is larger than the limits in the settings or of
/// an unknown kind. The message names the part.
pub fn read(
    path: impl AsRef<Path>,
    settings: &Settings,
    watch: &Watch,
) -> Result<Assembly, CadError> {
    let path = path.as_ref();
    let shown = path.display().to_string();
    // A file of a wrong kind can be very large.
    Format::of(&shown)?;
    // One byte more than is allowed shows that there are too many.
    let bytes = content(path, settings.limits.bytes.saturating_add(1))?;
    let fail = |error| CadError::new(&shown, format!("cannot be read: {error}"));
    let folder = path.parent().filter(|own| !own.as_os_str().is_empty());
    let folder = Folder::new(folder.unwrap_or(Path::new("."))).map_err(fail)?;
    read_beside(&shown, &bytes, &folder, settings, watch)
}

/// The first bytes of a file on the disk.
pub(crate) fn content(path: &Path, most: u64) -> Result<Vec<u8>, CadError> {
    let shown = path.display().to_string();
    let fail = |error| CadError::new(&shown, format!("cannot be read: {error}"));
    // Opening a pipe can wait for ever, and a device can be endless.
    if !path.metadata().map_err(fail)?.is_file() {
        return Err(CadError::new(&shown, "is not a file"));
    }
    let mut bytes = Vec::new();
    File::open(path).map_err(fail)?.take(most).read_to_end(&mut bytes).map_err(fail)?;
    Ok(bytes)
}

/// Reads the content of a file. The end of `name` says of which kind it is. Files that it
/// names are not looked for: without its materials an OBJ file has no colours, and a glTF
/// file must have its data inside.
///
/// # Errors
///
/// As [`read`].
pub fn read_bytes(
    name: &str,
    bytes: &[u8],
    settings: &Settings,
    watch: &Watch,
) -> Result<Assembly, CadError> {
    read_beside(name, bytes, &Memory::new(), settings, watch)
}

/// Reads the content of a file that can name others, whose paths begin in its folder.
fn read_beside(
    name: &str,
    bytes: &[u8],
    files: &dyn Files,
    settings: &Settings,
    watch: &Watch,
) -> Result<Assembly, CadError> {
    settings.check()?;
    let format = Format::of(name)?;
    if bytes.len() as u64 > settings.limits.bytes {
        let text = format!("is larger than the {} bytes that are allowed", settings.limits.bytes);
        return Err(CadError::new(name, text).help("raise 'bytes' in the 'limits' of the settings"));
    }
    let mut assembly = match format {
        Format::Step => step::read(name, bytes, settings, watch),
        Format::Stl => stl::read(name, bytes, settings, watch),
        Format::Obj => obj::read(name, bytes, files, settings, watch),
        Format::Gltf => gltf::read(name, bytes, files, settings, watch),
    }?;
    note_doubles(&mut assembly);
    Ok(assembly)
}

/// Notes solids that are at the same place twice, whose mass would count twice. Two copies
/// that nobody can see happen in CAD programs, and nobody can know which one is wanted.
fn note_doubles(assembly: &mut Assembly) {
    let placed = |index: usize| {
        let volume = assembly.shape_of(index)?.volume?;
        Some((index, volume.placed(&assembly.parts[index].frame)))
    };
    let mut solids: Vec<_> = (0..assembly.parts.len()).filter_map(placed).collect();
    // Along x, so that each has to be compared with few others.
    solids.sort_by(|a, b| a.1.center.x.total_cmp(&b.1.center.x));
    let mut notes = Vec::new();
    for (place, (index, own)) in solids.iter().enumerate() {
        let near = 1e-6 * own.mass.cbrt();
        let others = solids[..place].iter().rev();
        let mut others = others.take_while(|(_, other)| own.center.x - other.center.x <= near);
        let is_same = |other: &crate::Mass| {
            let [a, b] = [own, other].map(|own| own.inertia.to_mat3());
            let turned = (a.x - b.x).norm() + (a.y - b.y).norm() + (a.z - b.z).norm();
            (own.center - other.center).norm() <= near
                && (own.mass - other.mass).abs() <= 1e-6 * own.mass
                && turned <= 1e-5 * (a.x.norm() + a.y.norm() + a.z.norm())
        };
        if let Some((other, _)) = others.find(|(_, other)| is_same(other)) {
            // The part that comes first in the file stays without a note.
            let (first, second) = (*index.min(other), *index.max(other));
            notes.push((second, format!(
                "has the same shape at the same place as '{}', so its mass counts twice; if that \
                 is a mistake, give it the role 'ignore'",
                assembly.parts[first].path
            )));
        }
    }
    notes.sort();
    let paths = &assembly.parts;
    assembly.notes.extend(notes.iter().map(|(part, text)| Note::of(&paths[*part].path, text)));
}

/// What a file with pictures on its surfaces gets as a note.
const NO_PICTURES: &str = "has pictures on its surfaces, which are left out; the parts have the \
                           plain colours of their materials";

fn cancelled(name: &str) -> CadError {
    CadError::new(name, "reading was cancelled")
}

/// What is said about a file that is none of any CAD program.
pub(crate) const UNKNOWN: &str = "is of an unknown kind";

impl Format {
    /// The format of a file with this name.
    ///
    /// # Errors
    ///
    /// If it is none that can be read. The message says how to get one that can.
    pub fn of(name: &str) -> Result<Self, CadError> {
        let file = file_name(name);
        let ending = file.rsplit_once('.').map_or("", |(_, ending)| ending).to_ascii_lowercase();
        let (problem, help) = match &*ending {
            "step" | "stp" | "p21" => return Ok(Self::Step),
            "stl" => return Ok(Self::Stl),
            "obj" => return Ok(Self::Obj),
            "gltf" | "glb" => return Ok(Self::Gltf),
            "stpz" | "stepz" | "zip" | "gz" => ("is compressed", "unpack it first"),
            "sldprt" | "sldasm" | "f3d" | "f3z" | "ipt" | "iam" | "prt" | "asm" | "catpart"
            | "catproduct" | "fcstd" | "3dm" | "x_t" | "x_b" | "sat" | "igs" | "iges" => (
                "is in a format that only CAD programs read",
                "open it in the program that made it, and export it as STEP (AP214 or AP242)",
            ),
            _ => (UNKNOWN, "use a file that ends in .step, .stl, .obj or .glb"),
        };
        Err(CadError::new(name, problem).help(help))
    }
}

/// The name without the folder, on every system.
fn file_name(name: &str) -> &str {
    name.rsplit(['/', '\\']).next().unwrap_or(name)
}

/// The unit for a file that does not say it.
fn unit_of(settings: &Settings) -> UnitSource {
    match &settings.unit {
        Some(unit) if unit.confirmed => UnitSource::Chosen(unit.length),
        Some(unit) => UnitSource::Assumed(unit.length),
        // Most programs that write such files draw in mm.
        None => UnitSource::Assumed(Unit::Millimetre),
    }
}

/// How many metres a unit of the file is. Files that say it are in m here.
fn scale(unit: UnitSource) -> f64 {
    match unit {
        UnitSource::File => 1.0,
        UnitSource::Chosen(unit) | UnitSource::Assumed(unit) => unit.metres(),
    }
}

fn vector(v: [f64; 3]) -> Vec3<f64> {
    Vec3::from_array(v)
}

/// The place of a whole file.
const HERE: Frame<f64> = Frame::IDENTITY;
