//! OBJ: corners and polygons as text, with objects, groups and materials.

use std::collections::{HashMap, HashSet};

use rustaerial_format::Files;
use rustaerial_math::Vec3;

use super::polygon::Cutter;
use super::tree::{Tree, too_many};
use super::{HERE, scale, unit_of};
use crate::mesh::{self, Piece};
use crate::names;
use crate::{Assembly, CadError, Format, Settings, Surface, Watch};

/// What an `o` begins. Faces in front of the first one are in an object without a name.
#[derive(Default)]
struct Object {
    name: String,
    groups: Vec<Group>,
    /// Where each group is. One can go on after others.
    places: HashMap<String, usize>,
}

/// The faces behind a `g`.
#[derive(Default)]
struct Group {
    name: String,
    /// Corners of the file.
    triangles: Vec<[u32; 3]>,
    /// The area in each material, by its place in [`File::materials`].
    areas: HashMap<usize, f64>,
}

/// How many files with materials are looked for. A line can name millions.
const LIBRARIES: usize = 100;

/// After so many lines, somebody can stop it.
const LINES: usize = 4096;

pub(super) fn read(
    name: &str,
    bytes: &[u8],
    files: &dyn Files,
    settings: &Settings,
    watch: &Watch,
) -> Result<Assembly, CadError> {
    let unit = unit_of(settings);
    let mut tree = Tree::new(name, Format::Obj, unit, settings, watch);
    let File { points, objects, materials, libraries } =
        parse(name, bytes, scale(unit), settings, watch, &mut tree)?;
    let colors = colors(&libraries, files, settings.limits.bytes, &mut tree);

    let count: usize = objects.iter().map(|object| object.groups.len()).sum();
    if count == 0 {
        return Err(CadError::new(name, "has no faces"));
    }
    if count > settings.limits.parts {
        let text = format!("has more than {} objects and groups", settings.limits.parts);
        return Err(CadError::new(name, text).help("raise 'parts' in the 'limits' of the settings"));
    }
    watch.begin(count);
    let is_single = objects.len() == 1;
    let mut picker = Picker { numbers: vec![u32::MAX; points.len()] };
    for object in objects {
        let Object { name: called, groups, .. } = object;
        let called = if called.is_empty() { tree.stem() } else { names::of_part(&called, "part") };
        let has_one = groups.len() == 1;
        let pieces = groups.into_iter().map(|group| {
            // Without a tie, whatever the order of the map is.
            let largest = group.areas.iter().map(|(material, area)| (&materials[*material], area));
            let largest = largest.max_by(|a, b| a.1.total_cmp(b.1).then_with(|| b.0.cmp(a.0)));
            Piece {
                color: largest.and_then(|(material, _)| colors.get(material).copied()),
                surface: picker.pick(&points, &group.triangles),
                name: if has_one || group.name.is_empty() {
                    called.clone()
                } else {
                    names::of_part(&group.name, "part")
                },
            }
        });
        let shapes = mesh::shapes(pieces.collect())
            .map_err(|(part, why)| CadError::new(name, why).part(&part))?;
        let mut shapes = tree.shapes(shapes)?;
        // Groups in a file without objects need no part around them.
        if is_single && shapes.len() > 1 {
            for own in &mut shapes {
                let index = tree.part(&own.name, None, HERE, None)?;
                tree.fill(index, std::slice::from_mut(own))?;
            }
        } else {
            let index = tree.part(&called, None, HERE, None)?;
            tree.fill(index, &mut shapes)?;
        }
    }
    Ok(tree.assembly)
}

struct File {
    points: Vec<Vec3<f64>>,
    /// Those with faces.
    objects: Vec<Object>,
    /// The names of the materials.
    materials: Vec<String>,
    /// What stands in the lines that name files with materials.
    libraries: Vec<String>,
}

fn parse(
    name: &str,
    bytes: &[u8],
    scale: f64,
    settings: &Settings,
    watch: &Watch,
    tree: &mut Tree<'_>,
) -> Result<File, CadError> {
    let most = settings.limits.triangles;
    let mut points: Vec<Vec3<f64>> = Vec::new();
    let mut objects = vec![Object::default()];
    let mut group = String::new();
    // Names can be long, so faces only have the places of the group and the material.
    let mut place: Option<usize> = None;
    let mut material = 0;
    let mut materials = vec![String::new()];
    let mut known = HashMap::from([(String::new(), 0)]);
    let mut libraries = Vec::new();
    let mut cutter = Cutter::default();
    let mut triangles = 0;
    let mut lines = Lines { rest: bytes, line: 0 };
    let mut polygon: Vec<u32> = Vec::new();
    while let Some((line, text)) = lines.next() {
        if line % LINES == 0 && watch.is_cancelled() {
            return Err(super::cancelled(name));
        }
        let wrong = |why: &str| CadError::new(name, format!("{why} in line {line}"));
        let text = text.split('#').next().unwrap_or_default().trim();
        let (word, rest) = text.split_once(char::is_whitespace).unwrap_or((text, ""));
        let rest = rest.trim();
        match word {
            "v" => {
                // A fourth number is a weight, and further ones are colours.
                let mut numbers = rest.split_whitespace().map(|word| word.parse::<f64>().ok());
                let mut next = || numbers.next().flatten();
                let (Some(x), Some(y), Some(z)) = (next(), next(), next()) else {
                    return Err(wrong("a corner needs three numbers"));
                };
                points.push(Vec3::new(x, y, z) * scale);
                // Each triangle has at most three of its own.
                if points.len() > most.saturating_mul(3) {
                    return Err(too_many(name, most));
                }
            }
            "f" => {
                polygon.clear();
                for word in rest.split_whitespace() {
                    let place = corner(word, points.len());
                    polygon.push(place.ok_or_else(|| wrong("a face has an unknown corner"))?);
                }
                if polygon.len() < 3 {
                    return Err(wrong("a face has less than three corners"));
                }
                triangles += polygon.len() - 2;
                if triangles > most {
                    return Err(too_many(name, most));
                }
                let object = objects.last_mut().ok_or_else(|| wrong("a face has no object"))?;
                let place = *place.get_or_insert_with(|| {
                    object.groups.push(Group { name: group.clone(), ..Group::default() });
                    object.places.insert(group.clone(), object.groups.len() - 1);
                    object.groups.len() - 1
                });
                let own = &mut object.groups[place];
                let first = own.triangles.len();
                cutter.cut(&points, &polygon, &mut own.triangles);
                let area: f64 = own.triangles[first..]
                    .iter()
                    .map(|own| {
                        let [a, b, c] = own.map(|corner| points[corner as usize]);
                        (b - a).cross(c - a).norm()
                    })
                    .sum();
                *own.areas.entry(material).or_default() += area;
            }
            "o" => {
                if objects.last().is_some_and(|object| object.groups.is_empty()) {
                    objects.pop();
                }
                group.clear();
                place = None;
                objects.push(Object { name: rest.to_owned(), ..Object::default() });
            }
            "g" => {
                rest.clone_into(&mut group);
                place = objects.last().and_then(|object| object.places.get(rest)).copied();
            }
            "usemtl" => {
                material = *known.entry(rest.to_owned()).or_insert_with(|| {
                    materials.push(rest.to_owned());
                    materials.len() - 1
                });
            }
            "mtllib" if libraries.len() < LIBRARIES => libraries.push(rest.to_owned()),
            // Normals, places in pictures, lines and curves.
            _ => {}
        }
    }
    objects.retain(|object| !object.groups.is_empty());
    if cutter.is_exhausted() {
        tree.note(
            "has faces with so many corners that they were cut in a simple way; hollow \
                   ones can look wrong, but volumes are right",
        );
    }
    Ok(File { points, objects, materials, libraries })
}

/// The number of a corner such as `3/1/2` or `-1`, counted from zero.
fn corner(word: &str, count: usize) -> Option<u32> {
    let index: i64 = word.split('/').next()?.parse().ok()?;
    let place = match index {
        0 => return None,
        1.. => index - 1,
        // From the last one.
        _ => i64::try_from(count).ok()?.checked_add(index)?,
    };
    let place = u32::try_from(place).ok()?;
    ((place as usize) < count).then_some(place)
}

/// Takes the corners that some triangles need.
struct Picker {
    /// The new number of each corner of the file. In between, all are unknown.
    numbers: Vec<u32>,
}

impl Picker {
    fn pick(&mut self, points: &[Vec3<f64>], triangles: &[[u32; 3]]) -> Surface {
        let mut used: Vec<u32> = Vec::new();
        let triangles = triangles.iter().map(|triangle| {
            triangle.map(|corner| {
                let number = &mut self.numbers[corner as usize];
                if *number == u32::MAX {
                    *number = u32::try_from(used.len()).unwrap_or(u32::MAX);
                    used.push(corner);
                }
                *number
            })
        });
        let triangles = triangles.collect();
        for corner in &used {
            self.numbers[*corner as usize] = u32::MAX;
        }
        Surface { points: used.iter().map(|corner| points[*corner as usize]).collect(), triangles }
    }
}

/// The colours of materials from the files beside this one. They are read one after the other,
/// so that never more than one is in memory.
fn colors(
    lines: &[String],
    files: &dyn Files,
    most: u64,
    tree: &mut Tree<'_>,
) -> HashMap<String, [f64; 3]> {
    let mut colors = HashMap::new();
    let mut has_pictures = false;
    let mut seen: HashSet<&str> = HashSet::new();
    let mut missing: Vec<String> = Vec::new();
    let mut left = Some(most);
    // Says why a file cannot be read. One that is named again is not read again.
    let mut take = |name| {
        if !seen.insert(name) {
            return Ok(());
        }
        let content = files.read(name)?;
        left = left.and_then(|left| left.checked_sub(content.len() as u64));
        if left.is_some() {
            has_pictures |= add_colors(&content, &mut colors);
        }
        Ok(())
    };
    let mut count = 0;
    for line in lines {
        // A name can have spaces, and a line can have several names.
        let Err::<(), std::io::Error>(first) = take(line) else { continue };
        let is_one = line.split_whitespace().nth(1).is_none();
        let names = line.split_whitespace().take(if is_one { 0 } else { LIBRARIES + 1 });
        let mut say = |name: &str, error: &std::io::Error| {
            missing.push(format!("'{}' ({error})", names::shown(name)));
        };
        if is_one {
            say(line, &first);
        }
        for name in names {
            count += 1;
            if count > LIBRARIES {
                break;
            }
            if let Err(error) = take(name) {
                say(name, &error);
            }
        }
    }
    if left.is_none() {
        tree.note("the files with its materials are too large, so some colours are missing");
    }
    if count > LIBRARIES {
        tree.note(format!(
            "names more than {LIBRARIES} files with materials, of which only the first are used"
        ));
    }
    if let [first, others @ ..] = &missing[..] {
        // One of each kind is enough to find the mistake.
        let shown: Vec<&str> = others.iter().take(4).map(String::as_str).collect();
        let shown = [&[first.as_str()], &shown[..]].concat().join(", ");
        let more = match missing.len().saturating_sub(5) {
            0 => String::new(),
            more => format!(" and {more} more"),
        };
        tree.note(format!(
            "files with its materials cannot be read, so colours are missing: {shown}{more}"
        ));
    }
    if has_pictures {
        tree.note(super::NO_PICTURES);
    }
    colors
}

/// Adds the colours of one file, and returns whether it has pictures.
fn add_colors(content: &[u8], colors: &mut HashMap<String, [f64; 3]>) -> bool {
    let mut has_pictures = false;
    let mut material = String::new();
    let mut lines = Lines { rest: content, line: 0 };
    while let Some((_, text)) = lines.next() {
        let text = text.split('#').next().unwrap_or_default().trim();
        let (word, rest) = text.split_once(char::is_whitespace).unwrap_or((text, ""));
        match word {
            "newmtl" => rest.trim().clone_into(&mut material),
            "Kd" => {
                let number = |word: &str| word.parse().ok().filter(|own: &f64| own.is_finite());
                let numbers: Option<Vec<f64>> = rest.split_whitespace().map(number).collect();
                if let Some([r, g, b]) = numbers.as_deref() {
                    let color = [r, g, b].map(|own| own.clamp(0.0, 1.0));
                    // Not with a copy of the name each time, which can be long.
                    if let Some(own) = colors.get_mut(&material) {
                        *own = color;
                    } else {
                        colors.insert(material.clone(), color);
                    }
                }
            }
            "map_Kd" => has_pictures = true,
            _ => {}
        }
    }
    has_pictures
}

/// Lines with their numbers. A `\` at the end joins the next one.
struct Lines<'a> {
    rest: &'a [u8],
    line: usize,
}

impl Lines<'_> {
    fn next(&mut self) -> Option<(usize, String)> {
        let mut all = String::new();
        let mut first = None;
        while !self.rest.is_empty() {
            self.line += 1;
            first.get_or_insert(self.line);
            // Some old files end lines with a carriage return alone.
            let end = self.rest.iter().position(|byte| *byte == b'\n' || *byte == b'\r');
            let end = end.unwrap_or(self.rest.len());
            let text = String::from_utf8_lossy(&self.rest[..end]);
            let is_pair = self.rest[end..].starts_with(b"\r\n");
            self.rest = self.rest.get(end + 1 + usize::from(is_pair)..).unwrap_or_default();
            if let Some(text) = text.trim_end().strip_suffix('\\') {
                all.push_str(text);
                all.push(' ');
            } else {
                all.push_str(&text);
                break;
            }
        }
        first.map(|first| (first, all))
    }
}
