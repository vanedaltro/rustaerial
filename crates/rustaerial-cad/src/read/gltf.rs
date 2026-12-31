//! glTF 2.0, as text with its data beside or inside it, and as one binary file (GLB).
//!
//! In glTF, y points upwards. CAD programs, in which z does, turn their drawings by a
//! quarter about x when they write it. Here that is turned back, so places are those that
//! the CAD program shows.

use std::collections::HashMap;

use rustaerial_format::Files;
use rustaerial_math::{Frame, Mat3, Quat, Vec3};
use serde::Deserialize;

use super::tree::{Known, Tree};
use super::unit_of;
use crate::mesh::{self, Piece};
use crate::{Assembly, CadError, Format, Settings, Surface, Unit, UnitSource, Watch};

/// The most objects and values in the description, which take much more memory than the few
/// bytes of a short one. Large data are elsewhere.
const OBJECTS: usize = 500_000;
const VALUES: usize = 8_000_000;

/// How deep nodes can be in each other.
const DEPTH: usize = 100;

/// Extensions that a file can need and that change no shape.
const HARMLESS: [&str; 6] =
    ["KHR_materials", "KHR_texture", "EXT_texture", "KHR_lights", "KHR_xmp", "KHR_animation"];

/// Numbers that glTF has for kinds of data.
const FLOAT: u32 = 5126;
const BYTE: u32 = 5121;
const SHORT: u32 = 5123;
const WHOLE: u32 = 5125;

#[derive(Default, Deserialize)]
#[serde(default, rename_all = "camelCase")]
struct Description {
    asset: Asset,
    extensions_required: Vec<String>,
    extensions_used: Vec<String>,
    scene: usize,
    scenes: Vec<Scene>,
    nodes: Vec<Node>,
    meshes: Vec<MeshOf>,
    materials: Vec<Material>,
    accessors: Vec<Accessor>,
    buffer_views: Vec<View>,
    buffers: Vec<Buffer>,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct Asset {
    version: String,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct Scene {
    nodes: Vec<usize>,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct Node {
    name: String,
    children: Vec<usize>,
    mesh: Option<usize>,
    skin: Option<usize>,
    matrix: Option<Box<[f64; 16]>>,
    translation: Option<[f64; 3]>,
    rotation: Option<[f64; 4]>,
    scale: Option<[f64; 3]>,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct MeshOf {
    name: String,
    primitives: Vec<Primitive>,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct Primitive {
    attributes: Attributes,
    indices: Option<usize>,
    material: Option<usize>,
    mode: Option<u32>,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct Attributes {
    #[serde(rename = "POSITION")]
    position: Option<usize>,
}

#[derive(Default, Deserialize)]
#[serde(default, rename_all = "camelCase")]
struct Material {
    name: String,
    pbr_metallic_roughness: Look,
}

#[derive(Default, Deserialize)]
#[serde(default, rename_all = "camelCase")]
struct Look {
    base_color_factor: Option<[f64; 4]>,
    base_color_texture: Option<serde::de::IgnoredAny>,
}

#[derive(Default, Deserialize)]
#[serde(default, rename_all = "camelCase")]
struct Accessor {
    buffer_view: Option<usize>,
    byte_offset: usize,
    component_type: u32,
    count: usize,
    #[serde(rename = "type")]
    shape: String,
    sparse: Option<serde::de::IgnoredAny>,
}

#[derive(Default, Deserialize)]
#[serde(default, rename_all = "camelCase")]
struct View {
    buffer: usize,
    byte_offset: usize,
    byte_length: usize,
    byte_stride: Option<usize>,
}

#[derive(Default, Deserialize)]
#[serde(default, rename_all = "camelCase")]
struct Buffer {
    uri: Option<String>,
    byte_length: usize,
}

/// Turns and stretches, and then moves.
#[derive(Clone, Copy)]
struct Place {
    turn: Mat3<f64>,
    shift: Vec3<f64>,
}

/// Where the scene is.
const HERE: Place = Place { turn: Mat3::IDENTITY, shift: Vec3::ZERO };

/// A mesh, and how it is stretched, in millionths.
type Key = (usize, [i64; 9]);

struct File<'a> {
    description: Description,
    buffers: Vec<Vec<u8>>,
    /// How many metres a unit of length is.
    scale: f64,
    /// The most triangles of a mesh.
    most: usize,
    name: &'a str,
}

pub(super) fn read(
    name: &str,
    bytes: &[u8],
    files: &dyn Files,
    settings: &Settings,
    watch: &Watch,
) -> Result<Assembly, CadError> {
    let fail = |why: String| CadError::new(name, why);
    let (text, inside) =
        if bytes.starts_with(b"glTF") { chunks(bytes).map_err(fail)? } else { (bytes, None) };
    let count = |known: &[u8]| text.iter().filter(|byte| known.contains(byte)).count();
    if count(b"{") > OBJECTS || count(b",[") > VALUES {
        return Err(fail("has too long a description".into()));
    }
    let description: Description = serde_json::from_slice(text)
        .map_err(|error| fail(format!("has a description that is not valid: {error}")))?;
    if !description.asset.version.starts_with("2.") {
        return Err(fail("is not a description in glTF 2".into()));
    }
    let needs = |own: &&String| !HARMLESS.iter().any(|known| own.starts_with(known));
    if let Some(own) = description.extensions_required.iter().find(needs) {
        return Err(fail(format!("needs the extension '{own}', which is not read"))
            .help("save it again without compression and extensions"));
    }
    // The format says that lengths are in m.
    let (unit, scale) = match unit_of(settings) {
        UnitSource::Chosen(unit) => (UnitSource::Chosen(unit), unit.metres()),
        _ => (UnitSource::File, Unit::Metre.metres()),
    };
    let buffers = buffers(&description.buffers, inside, files, settings.limits.bytes)
        .map_err(|(why, help)| fail(why).help(help))?;
    let file = File { description, buffers, scale, most: settings.limits.triangles, name };
    let order = file.order()?;
    if order.is_empty() {
        return Err(fail("has no parts with triangles".into()));
    }
    let roots = order.iter().filter(|own| own.parent.is_none()).count();
    watch.begin(order.len());
    let tree = Tree::new(name, Format::Gltf, unit, settings, watch);
    let mut tree = tree.with_one_root(roots == 1 && order.len() > 1);
    file.notes(&mut tree);
    file.fill(&order, &mut tree)?;
    Ok(tree.assembly)
}

/// The description and the data in a binary file.
fn chunks(bytes: &[u8]) -> Result<(&[u8], Option<&[u8]>), String> {
    let number = |at: usize| {
        let own = bytes.get(at..at + 4).and_then(|own| own.try_into().ok());
        own.map(u32::from_le_bytes).ok_or("ends early")
    };
    let version = number(4)?;
    if version != 2 {
        return Err(format!("has version {version} of glTF, not 2"));
    }
    let chunk = |at: usize, kind: &[u8; 4]| {
        let size = usize::try_from(number(at)?).unwrap_or(usize::MAX);
        if bytes.get(at + 4..at + 8) != Some(kind) {
            return Err("is damaged: a part of it is missing");
        }
        let end = (at + 8).checked_add(size).ok_or("ends early")?;
        bytes.get(at + 8..end).map(|own| (own, end)).ok_or("ends early")
    };
    let (text, end) = chunk(12, b"JSON")?;
    let data = if end < bytes.len() { Some(chunk(end, b"BIN\0")?.0) } else { None };
    Ok((text, data))
}

/// All data. The error is what is wrong and what to do.
fn buffers(
    given: &[Buffer],
    inside: Option<&[u8]>,
    files: &dyn Files,
    most: u64,
) -> Result<Vec<Vec<u8>>, (String, &'static str)> {
    let whole = "save it again as one file (.glb)";
    let mut found = Vec::new();
    let mut left = most;
    for (index, buffer) in given.iter().enumerate() {
        let bytes = match &buffer.uri {
            Some(uri) if uri.starts_with("data:") => {
                let own = uri.split_once(";base64,").and_then(|(_, text)| from_base64(text));
                own.ok_or_else(|| ("has data that are not valid base64".to_owned(), whole))?
            }
            Some(uri) => {
                let path = plain(uri);
                files.read(&path).map_err(|error| {
                    let why = format!("names the file '{path}', which cannot be read: {error}");
                    (why, "put all files of it into its folder, or save it as one file (.glb)")
                })?
            }
            None if index == 0 => inside.unwrap_or_default().to_vec(),
            None => return Err(("has data that are nowhere".into(), whole)),
        };
        if bytes.len() < buffer.byte_length {
            return Err(("has less data than it says".into(), whole));
        }
        // Each could be the same large file.
        left = left.checked_sub(bytes.len() as u64).ok_or_else(|| {
            let why = format!("has data with more than the {most} bytes that are allowed");
            (why, "raise 'bytes' in the 'limits' of the settings")
        })?;
        found.push(bytes);
    }
    Ok(found)
}

/// A node that becomes a part.
struct Used {
    node: usize,
    /// Its place in the list of these.
    parent: Option<usize>,
    depth: usize,
    /// Where it is in the whole scene, with z upwards and in m.
    place: Place,
}

impl File<'_> {
    fn fail(&self, why: impl Into<String>) -> CadError {
        CadError::new(self.name, why)
    }

    /// The nodes of the scene with a mesh in them, each behind the one that it is in.
    fn order(&self) -> Result<Vec<Used>, CadError> {
        let Description { nodes, scenes, scene, .. } = &self.description;
        let roots = if let Some(scene) = scenes.get(*scene) {
            scene.nodes.clone()
        } else {
            let mut is_child = vec![false; nodes.len()];
            for child in nodes.iter().flat_map(|node| &node.children) {
                if let Some(own) = is_child.get_mut(*child) {
                    *own = true;
                }
            }
            (0..nodes.len()).filter(|node| !is_child[*node]).collect()
        };
        let mut seen = vec![false; nodes.len()];
        let mut all: Vec<Used> = Vec::new();
        let mut open: Vec<Used> = roots
            .iter()
            .rev()
            .map(|node| Used { node: *node, parent: None, depth: 0, place: HERE })
            .collect();
        while let Some(own) = open.pop() {
            let (Some(node), Some(seen)) = (nodes.get(own.node), seen.get_mut(own.node)) else {
                return Err(self.fail("names a node that does not exist"));
            };
            // Every node has one parent, so none is met twice.
            if std::mem::replace(seen, true) || own.depth > DEPTH {
                return Err(self.fail(format!(
                    "has nodes that are in themselves, in several others, or more than {DEPTH} deep"
                )));
            }
            let (parent, depth) = (Some(all.len()), own.depth + 1);
            let children = node.children.iter().rev();
            open.extend(children.map(|node| Used { node: *node, parent, depth, place: HERE }));
            all.push(own);
        }
        // Cameras, lights and bones are no parts.
        let mut has_mesh: Vec<bool> =
            all.iter().map(|own| nodes[own.node].mesh.is_some()).collect();
        for index in (0..all.len()).rev() {
            if let Some(parent) = all[index].parent.filter(|_| has_mesh[index]) {
                has_mesh[parent] = true;
            }
        }
        // Neither are nodes without a name that only move others.
        let mut places: Vec<Place> = Vec::with_capacity(all.len());
        let mut parts: Vec<Option<usize>> = Vec::with_capacity(all.len());
        let mut found: Vec<Used> = Vec::new();
        for (mut own, has_mesh) in all.into_iter().zip(has_mesh) {
            let node = &nodes[own.node];
            let place = self.place(node);
            let (parent, outer) =
                own.parent.map_or((None, None), |parent| (parts[parent], Some(places[parent])));
            let place = outer.map_or(place, |outer| Place {
                turn: outer.turn * place.turn,
                shift: outer.turn * place.shift + outer.shift,
            });
            places.push(place);
            if !has_mesh || (node.mesh.is_none() && node.name.is_empty()) {
                parts.push(parent);
                continue;
            }
            parts.push(Some(found.len()));
            (own.parent, own.place) = (parent, place);
            found.push(own);
        }
        Ok(found)
    }

    fn notes(&self, tree: &mut Tree<'_>) {
        let Description { materials, extensions_used, .. } = &self.description;
        let has_picture = |own: &Material| own.pbr_metallic_roughness.base_color_texture.is_some();
        if materials.iter().any(has_picture) {
            tree.note(super::NO_PICTURES);
        }
        let changes = ["EXT_mesh_gpu_instancing", "KHR_node_visibility"];
        for own in extensions_used.iter().filter(|own| changes.contains(&own.as_str())) {
            tree.note(format!(
                "uses the extension '{own}', which is not read, so some copies of parts are \
                 missing or too many"
            ));
        }
    }

    fn fill(&self, order: &[Used], tree: &mut Tree<'_>) -> Result<(), CadError> {
        let Description { nodes, meshes, .. } = &self.description;
        let mut known: HashMap<Key, Vec<Known>> = HashMap::new();
        // The corners that all meshes together may have. They count as they are read, because
        // triangles without an area take as long and are not in any shape.
        let mut left = self.most.saturating_mul(3);
        for Used { node, parent, place, .. } in order {
            let node = &nodes[*node];
            let mesh = node.mesh.map(|mesh| {
                let own =
                    meshes.get(mesh).ok_or_else(|| self.fail("names a mesh that does not exist"));
                own.map(|own| (mesh, own))
            });
            let mesh = mesh.transpose()?;
            let name = match mesh {
                Some((_, mesh)) if node.name.is_empty() => &mesh.name,
                _ => &node.name,
            };
            let (rotation, stretch) = split(place.turn);
            let frame = Frame { rotation, position: place.shift };
            let index = tree.part(name, *parent, frame, None)?;
            let path = tree.assembly.parts[index].path.clone();
            let is_finite = [place.turn.x, place.turn.y, place.turn.z, place.shift]
                .into_iter()
                .all(|own| own.is_finite() && own.norm() < 1e9);
            if !is_finite {
                return Err(self
                    .fail("has a place that is not finite or far too large")
                    .part(&path));
            }
            let Some((number, mesh)) = mesh else { continue };
            let Some(stretch) = stretch else {
                tree.problems(
                    index,
                    vec!["is stretched to a size of zero, so it has no shape".into()],
                );
                continue;
            };
            if node.skin.is_some() {
                let text = "is bent by bones, and is taken as it stands in the file without them";
                tree.problems(index, vec![text.into()]);
            }
            let key = [stretch.x, stretch.y, stretch.z].map(Vec3::to_array);
            #[allow(clippy::cast_possible_truncation, reason = "it is below 1e9")]
            let key = std::array::from_fn(|k| (key[k / 3][k % 3] * 1e6).round() as i64);
            let shapes = match known.entry((number, key)) {
                std::collections::hash_map::Entry::Occupied(own) => own.into_mut(),
                std::collections::hash_map::Entry::Vacant(free) => {
                    let pieces = self.pieces(mesh, name, stretch, &mut left);
                    let shapes = pieces.and_then(|pieces| {
                        mesh::shapes(pieces).map_err(|(piece, why)| format!("'{piece}' {why}"))
                    });
                    let shapes = shapes.map_err(|why| self.fail(why).part(&path))?;
                    free.insert(tree.shapes(shapes)?)
                }
            };
            tree.fill(index, shapes)?;
        }
        Ok(())
    }

    /// Where a node is in the one around it, with z upwards and in m.
    fn place(&self, node: &Node) -> Place {
        let (turn, shift) = if let Some(m) = &node.matrix {
            // Column by column.
            let row = |k: usize| Vec3::new(m[k], m[4 + k], m[8 + k]);
            (Mat3::from_rows(row(0), row(1), row(2)), [m[12], m[13], m[14]])
        } else {
            let [x, y, z, w] = node.rotation.unwrap_or([0.0, 0.0, 0.0, 1.0]);
            let turn = Quat::new(w, x, y, z).normalized().to_matrix();
            let size = Vec3::from_array(node.scale.unwrap_or([1.0; 3]));
            (turn * Mat3::diagonal(size), node.translation.unwrap_or_default())
        };
        let up = Mat3::from_rows(
            upright([1.0, 0.0, 0.0]),
            upright([0.0, 1.0, 0.0]),
            upright([0.0, 0.0, 1.0]),
        );
        // The rows of `up` are where the axes of glTF go, so it turns back.
        Place { turn: up.transpose() * turn * up, shift: upright(shift) * self.scale }
    }

    /// The triangles of each primitive, stretched. Their corners are taken from `left`.
    fn pieces(
        &self,
        mesh: &MeshOf,
        name: &str,
        stretch: Mat3<f64>,
        left: &mut usize,
    ) -> Result<Vec<Piece>, String> {
        let is_single = mesh.primitives.len() == 1;
        let mirrors = stretch.x.dot(stretch.y.cross(stretch.z)) < 0.0;
        let mut pieces = Vec::new();
        for (number, own) in (1..).zip(&mesh.primitives) {
            let mode = own.mode.unwrap_or(4);
            let (Some(position), 4..=6) = (own.attributes.position, mode) else {
                // Points and lines.
                continue;
            };
            let corners = self.corners(position, own.indices, mode, left)?;
            let mut surface = Surface::default();
            let mut add = |[a, b, c]: [Vec3<f64>; 3]| {
                let first = u32::try_from(surface.points.len()).unwrap_or(u32::MAX);
                surface.points.extend(if mirrors { [a, c, b] } else { [a, b, c] });
                surface.triangles.push([first, first + 1, first + 2]);
            };
            let corners: Vec<Vec3<f64>> =
                corners.into_iter().map(|own| stretch * upright(own) * self.scale).collect();
            match mode {
                5 => corners.windows(3).enumerate().for_each(|(k, own)| {
                    add(if k % 2 == 0 {
                        [own[0], own[1], own[2]]
                    } else {
                        [own[1], own[0], own[2]]
                    });
                }),
                6 => corners.get(1..).unwrap_or_default().windows(2).for_each(|own| {
                    add([corners[0], own[0], own[1]]);
                }),
                _ => corners.as_chunks().0.iter().for_each(|own| add(*own)),
            }
            let material = own.material.and_then(|own| self.description.materials.get(own));
            let color = material.map(|own| {
                let [r, g, b, _] = own.pbr_metallic_roughness.base_color_factor.unwrap_or([1.0; 4]);
                [r, g, b].map(on_screen)
            });
            let name = match material {
                _ if is_single => name.to_owned(),
                Some(material) if !material.name.is_empty() => material.name.clone(),
                _ => format!("surface {number}"),
            };
            pieces.push(Piece { name, color, surface });
        }
        if pieces.is_empty() {
            pieces.push(Piece { name: name.to_owned(), ..Piece::default() });
        }
        Ok(pieces)
    }

    /// The corners of the triangles, one after the other, as the file has them.
    fn corners(
        &self,
        position: usize,
        indices: Option<usize>,
        mode: u32,
        left: &mut usize,
    ) -> Result<Vec<[f64; 3]>, String> {
        let places = self.rows(position, "VEC3", 12, &[FLOAT])?;
        let order: Option<Rows<'_>> = match indices {
            Some(indices) => {
                let kind = self.description.accessors.get(indices).map(|own| own.component_type);
                let size = match kind {
                    Some(BYTE) => 1,
                    Some(SHORT) => 2,
                    _ => 4,
                };
                Some(self.rows(indices, "SCALAR", size, &[BYTE, SHORT, WHOLE])?)
            }
            None => None,
        };
        let count = order.as_ref().map_or(places.count, |own| own.count);
        // Strips and fans have a triangle for each corner behind the second.
        let needed = if mode == 4 { count } else { count.saturating_sub(2).saturating_mul(3) };
        // Before anything is taken, because a short file can ask for much.
        *left = left
            .checked_sub(needed)
            .ok_or_else(|| format!("has more than {} triangles", self.most))?;
        let mut corners = Vec::with_capacity(count);
        for k in 0..count {
            let index = order.as_ref().map_or(k, |own| {
                let row = own.row(k);
                row.iter().rev().fold(0, |sum, byte| sum << 8 | usize::from(*byte))
            });
            if index >= places.count {
                return Err("has a triangle with a corner that does not exist".into());
            }
            let row = places.row(index);
            corners.push(std::array::from_fn(|axis| {
                let bytes = std::array::from_fn(|n| row[4 * axis + n]);
                f64::from(f32::from_le_bytes(bytes))
            }));
        }
        Ok(corners)
    }

    /// The rows of an accessor, after a check that all of them exist.
    fn rows(
        &self,
        accessor: usize,
        shape: &str,
        size: usize,
        kinds: &[u32],
    ) -> Result<Rows<'_>, String> {
        let Description { accessors, buffer_views, .. } = &self.description;
        let own = accessors.get(accessor).ok_or("names data that do not exist")?;
        if own.shape != shape || !kinds.contains(&own.component_type) {
            return Err("has corners or triangles with an unusual kind of numbers".into());
        }
        let (Some(view), None) = (own.buffer_view, &own.sparse) else {
            return Err("has data that are only changes of others; save it again without sparse \
                        accessors"
                .into());
        };
        let missing = "has data that are beyond the end of a buffer";
        let view = buffer_views.get(view).ok_or(missing)?;
        let buffer = self.buffers.get(view.buffer).ok_or(missing)?;
        let end = view.byte_offset.checked_add(view.byte_length);
        let bytes = end.and_then(|end| buffer.get(view.byte_offset..end)).ok_or(missing)?;
        let bytes = bytes.get(own.byte_offset..).ok_or(missing)?;
        let stride = view.byte_stride.unwrap_or(size).max(size);
        // The last row may end before the stride does.
        let last = own.count.saturating_sub(1).checked_mul(stride);
        let needed = last.and_then(|last| last.checked_add(size));
        if own.count > 0 && needed.is_none_or(|needed| needed > bytes.len()) {
            return Err(missing.into());
        }
        Ok(Rows { bytes, stride, size, count: own.count })
    }
}

struct Rows<'a> {
    bytes: &'a [u8],
    stride: usize,
    size: usize,
    count: usize,
}

impl Rows<'_> {
    fn row(&self, index: usize) -> &[u8] {
        let start = index * self.stride;
        &self.bytes[start..start + self.size]
    }
}

/// A place with z upwards.
fn upright([x, y, z]: [f64; 3]) -> Vec3<f64> {
    Vec3::new(x, -z, y)
}

/// A turn, and the stretching in front of it that together give `whole`. `None` instead of
/// a stretching that leaves no volume.
fn split(whole: Mat3<f64>) -> (Mat3<f64>, Option<Mat3<f64>>) {
    let columns = whole.transpose();
    let size = columns.x.norm().max(columns.y.norm()).max(columns.z.norm());
    let volume = columns.x.dot(columns.y.cross(columns.z));
    if !volume.is_finite() || volume.abs() <= 1e-12 * size.powi(3) {
        return (Mat3::IDENTITY, None);
    }
    let x = columns.x * (1.0 / columns.x.norm());
    let y = columns.y - x * x.dot(columns.y);
    let y = y * (1.0 / y.norm());
    let rotation = Mat3::from_rows(x, y, x.cross(y)).transpose();
    let stretch = rotation.transpose() * whole;
    let rows = |own: Mat3<f64>| [own.x, own.y, own.z].map(Vec3::to_array);
    let (found, one) = (rows(stretch), rows(Mat3::IDENTITY));
    let is_one =
        found.iter().flatten().zip(one.iter().flatten()).all(|(a, b)| (a - b).abs() < 1e-6);
    // Files have seven digits.
    (rotation, Some(if is_one { Mat3::IDENTITY } else { stretch }))
}

/// Colours in glTF count amounts of light. Files and screens use the steps of sRGB
/// (IEC 61966-2-1), as do STEP files and MuJoCo.
fn on_screen(light: f64) -> f64 {
    let light = light.clamp(0.0, 1.0);
    let own =
        if light <= 0.003_130_8 { 12.92 * light } else { 1.055 * light.powf(1.0 / 2.4) - 0.055 };
    crate::write::rounded(own, 4)
}

/// A path without the escapes that addresses have.
fn plain(uri: &str) -> String {
    let mut found = Vec::with_capacity(uri.len());
    let mut rest = uri.as_bytes();
    while let [first, others @ ..] = rest {
        let digits = others.get(..2).filter(|_| *first == b'%');
        let code = digits
            .filter(|own| own.iter().all(u8::is_ascii_hexdigit))
            .and_then(|own| u8::from_str_radix(std::str::from_utf8(own).ok()?, 16).ok());
        found.push(code.unwrap_or(*first));
        rest = if code.is_some() { &others[2..] } else { others };
    }
    String::from_utf8_lossy(&found).into_owned()
}

fn from_base64(text: &str) -> Option<Vec<u8>> {
    let text = text.trim_end_matches('=').as_bytes();
    let mut found = Vec::with_capacity(text.len() / 4 * 3 + 2);
    for group in text.chunks(4) {
        let mut bits = 0_u32;
        for own in group {
            let value = match own {
                b'A'..=b'Z' => own - b'A',
                b'a'..=b'z' => own - b'a' + 26,
                b'0'..=b'9' => own - b'0' + 52,
                b'+' => 62,
                b'/' => 63,
                _ => return None,
            };
            bits = bits << 6 | u32::from(value);
        }
        if group.len() == 1 {
            return None;
        }
        bits <<= 6 * (4 - group.len());
        found.extend(&bits.to_be_bytes()[1..group.len()]);
    }
    Some(found)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn data_and_paths_are_decoded() {
        // The examples of RFC 4648.
        for (text, plain) in [("", ""), ("Zg==", "f"), ("Zm8=", "fo"), ("Zm9vYmE=", "fooba")] {
            assert_eq!(from_base64(text).as_deref(), Some(plain.as_bytes()));
        }
        assert_eq!(from_base64("Zg!="), None);
        assert_eq!(from_base64("Zm9vY"), None);
        assert_eq!(plain("a%20b%2f..%zz%é%"), "a b/..%zz%é%");
    }

    #[test]
    fn places_are_split() {
        let turn = Quat::from_axis_angle(Vec3::new(0.6, 0.0, 0.8), 1.1).to_matrix();
        let mirrored = turn * Mat3::diagonal(Vec3::new(2.0, 2.0, -2.0));
        let (rotation, stretch) = split(mirrored);
        let stretch = stretch.expect("it has a volume");
        // A real turn, and together both are the whole.
        assert!((rotation.x.dot(rotation.y.cross(rotation.z)) - 1.0).abs() < 1e-14);
        let again = rotation * stretch;
        assert!((again.x - mirrored.x).norm() + (again.z - mirrored.z).norm() < 1e-14);
        assert_eq!(split(turn).1, Some(Mat3::IDENTITY));
        assert!(split(Mat3::diagonal(Vec3::new(1.0, 0.0, 1.0))).1.is_none());
        assert!(split(Mat3::diagonal(Vec3::splat(f64::NAN))).1.is_none());
    }
}
