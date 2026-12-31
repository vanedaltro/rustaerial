//! The files of meshes: binary STL, OBJ and MuJoCo's own MSH.
//!
//! What is accepted follows the readers of MuJoCo 4.2.0. The reader of OBJ is
//! adapted from tinyobjloader, which MuJoCo uses, because the way in which it cuts
//! polygons into triangles changes the mass. See THIRD-PARTY.md.

use std::collections::HashMap;

/// Corners as in the files, and triangles with their numbers.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Triangles {
    pub vertices: Vec<[f32; 3]>,
    pub faces: Vec<[u32; 3]>,
    /// Places in a flat picture.
    pub texture_points: Vec<[f32; 2]>,
    /// Their numbers for each corner. If there are none, the points are those of the
    /// vertices.
    pub texture_faces: Vec<[u32; 3]>,
}

/// A corner of a face: its vertex, and its place in a picture if it has one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Corner {
    vertex: u32,
    texture: Option<u32>,
}

/// How a file is written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Format {
    Stl,
    Obj,
    Msh,
}

impl Format {
    /// The format that `content_type` names, or the ending of the file if that is
    /// not given.
    pub(super) fn of(file: &str, content_type: &str) -> Option<Self> {
        let ending = file.rfind('.').map_or("", |dot| &file[dot + 1..]).to_ascii_lowercase();
        match if content_type.is_empty() { &ending } else { content_type } {
            "stl" | "model/stl" => Some(Self::Stl),
            "obj" | "model/obj" => Some(Self::Obj),
            "msh" | "model/vnd.mujoco.msh" => Some(Self::Msh),
            _ => None,
        }
    }

    /// The error completes the sentence "the file ...".
    pub(super) fn read(self, content: &[u8]) -> Result<Triangles, String> {
        match self {
            Self::Stl => stl(content),
            Self::Obj => obj(content),
            Self::Msh => msh(content),
        }
    }
}

impl Triangles {
    /// Joins corners in the same place. The first one keeps its order. Checks that
    /// all numbers make sense, and gives each triangle its own places in a picture.
    ///
    /// The error completes the sentence "the mesh ...".
    pub(super) fn joined(self) -> Result<Self, String> {
        let mut places = HashMap::new();
        let mut vertices = Vec::new();
        let mut numbers = Vec::with_capacity(self.vertices.len());
        let (mut texture_points, mut texture_faces) = (self.texture_points, self.texture_faces);
        // One for each vertex: they do not become one with the vertices.
        let has_one_each = !texture_points.is_empty() && texture_faces.is_empty();
        if has_one_each && texture_points.len() != self.vertices.len() {
            return Err("needs two numbers of texture for each vertex, or for each corner".into());
        }
        let mut firsts = Vec::new();
        for (index, vertex) in self.vertices.iter().enumerate() {
            if !vertex.iter().all(|value| value.is_finite()) {
                return Err(format!("has a vertex that is not finite, number {index}"));
            }
            // Adding zero makes -0 the same as 0.
            let place = vertex.map(|value| (value + 0.0).to_bits());
            let next = u32::try_from(vertices.len()).map_err(|_| "has too many vertices")?;
            let number = *places.entry(place).or_insert(next);
            if number == next {
                vertices.push(*vertex);
                firsts.push(index);
            }
            numbers.push(number);
        }
        let mut faces = self.faces;
        if has_one_each && faces.is_empty() {
            // The caller makes triangles of the joined vertices.
            texture_points = firsts.into_iter().map(|index| texture_points[index]).collect();
        } else if has_one_each {
            texture_faces.clone_from(&faces);
        }
        for (index, face) in faces.iter_mut().enumerate() {
            for corner in face {
                let Some(&number) = numbers.get(*corner as usize) else {
                    let count = numbers.len();
                    return Err(format!(
                        "has a triangle with a vertex that does not exist: triangle {index} has \
                         {corner}, but there are {count} vertices"
                    ));
                };
                *corner = number;
            }
        }
        if !texture_points.as_flattened().iter().all(|value| value.is_finite()) {
            return Err("has a place in its texture that is not finite".into());
        }
        let exists = |corner: &u32| (*corner as usize) < texture_points.len();
        let is_complete = texture_faces.len() == faces.len();
        let is_fine = is_complete && texture_faces.iter().flatten().all(exists);
        if !(texture_faces.is_empty() || is_fine) {
            return Err("needs a place in its texture for each corner of its triangles".into());
        }
        Ok(Self { vertices, faces, texture_points, texture_faces })
    }
}

/// Reads four bytes at a time. The caller has checked the length.
fn words(bytes: &[u8]) -> impl Iterator<Item = [u8; 4]> + '_ {
    bytes.as_chunks::<4>().0.iter().copied()
}

fn stl(content: &[u8]) -> Result<Triangles, String> {
    const HEADER: usize = 84;
    const TRIANGLE: usize = 50;
    const MOST: usize = 200_000;
    /// 2 to the power of 30.
    const FARTHEST: f32 = 1_073_741_824.0;

    if content.len() < HEADER {
        return Err("is too short for a binary STL file".into());
    }
    let count = words(&content[HEADER - 4..HEADER]).next().map_or(0, u32::from_le_bytes) as usize;
    if count == 0 || count > MOST || content.len() - HEADER != count * TRIANGLE {
        return Err(format!(
            "is not a binary STL file with 1 to {MOST} triangles; STL files with text are not \
             supported"
        ));
    }
    let mut mesh = Triangles::default();
    for triangle in content[HEADER..].as_chunks::<TRIANGLE>().0 {
        // The normal comes first. Three corners follow, and two bytes.
        let numbers: Vec<f32> = words(&triangle[12..48]).map(f32::from_le_bytes).collect();
        if numbers.iter().any(|number| number.abs() > FARTHEST) {
            return Err("has a vertex that is too far away".into());
        }
        let first = u32::try_from(mesh.vertices.len()).unwrap_or(u32::MAX);
        mesh.vertices.extend(numbers.as_chunks::<3>().0);
        mesh.faces.push([first, first + 1, first + 2]);
    }
    Ok(mesh)
}

fn msh(content: &[u8]) -> Result<Triangles, String> {
    let mut words = words(content);
    let mut count = || words.next().map(i32::from_le_bytes).and_then(|n| usize::try_from(n).ok());
    let (Some(vertices), Some(normals), Some(texture), Some(faces)) =
        (count(), count(), count(), count())
    else {
        return Err("has no valid header of an MSH file".into());
    };
    let is_same = |count: usize| count == 0 || count == vertices;
    if vertices < 4 || !is_same(normals) || !is_same(texture) {
        return Err("has numbers of vertices that do not fit together".into());
    }
    // Each is below 2^31, so this cannot overflow in 64 bits.
    let size = [4, 3 * vertices as u64, 3 * normals as u64, 2 * texture as u64, 3 * faces as u64];
    if content.len() as u64 != 4 * size.iter().sum::<u64>() {
        return Err("does not have the size that its header says".into());
    }
    let numbers: Vec<f32> = words.by_ref().take(3 * vertices).map(f32::from_le_bytes).collect();
    let points = words.by_ref().skip(3 * normals).take(2 * texture).map(f32::from_le_bytes);
    let points: Vec<f32> = points.collect();
    let corners: Vec<u32> = words.map(u32::from_le_bytes).collect();
    Ok(Triangles {
        vertices: numbers.as_chunks::<3>().0.to_vec(),
        faces: corners.as_chunks::<3>().0.to_vec(),
        texture_points: points.as_chunks::<2>().0.to_vec(),
        texture_faces: Vec::new(),
    })
}

/// The first group counts, but the vertices of all groups do. Without faces the
/// caller makes the hull of the vertices.
fn obj(content: &[u8]) -> Result<Triangles, String> {
    let mut mesh = Triangles::default();
    let mut group = Group::default();
    let mut is_complete = false;
    for (line, text) in (1..).zip(content.split(|&byte| byte == b'\n')) {
        // A carriage return alone also ends a line.
        for text in text.split(|&byte| byte == b'\r') {
            let mut words =
                text.split(|&byte| byte == b' ' || byte == b'\t').filter(|word| !word.is_empty());
            let first = words.next();
            if first == Some(b"v") {
                // What is missing or no number is zero.
                let mut next = || words.next().map_or(0.0, number);
                mesh.vertices.push([next(), next(), next()]);
            } else if first == Some(b"vt") {
                let mut next = || words.next().map_or(0.0, number);
                // Files count from the bottom of a picture, and MuJoCo from its top.
                mesh.texture_points.push([next(), 1.0 - next()]);
            }
            if is_complete {
                continue;
            }
            match first {
                Some(b"f") => {
                    let known = [mesh.vertices.len(), mesh.texture_points.len()];
                    let corners = words.map(|word| corner(word, known));
                    let Some(corners) = corners.collect() else {
                        return Err(format!("has a face with an impossible vertex in line {line}"));
                    };
                    group.polygons.push(corners);
                }
                Some(b"l") => group.has_lines = true,
                Some(b"p") => group.has_points = true,
                Some(name @ (b"g" | b"o")) => {
                    is_complete = group.has_faces()
                        || (name == b"o" && (group.has_lines || group.has_points));
                    if !is_complete {
                        group = Group::default();
                    }
                }
                _ => {}
            }
        }
    }
    if group.has_lines && !group.has_faces() {
        return Err("has lines instead of faces in its first group".into());
    }
    let mut triangles = Vec::new();
    for polygon in group.polygons {
        cut(&polygon, &mesh.vertices, &mut triangles);
    }
    mesh.faces = triangles.iter().map(|corners| corners.map(|corner| corner.vertex)).collect();
    let places = triangles.iter().map(|corners| {
        let [a, b, c] = corners.map(|corner| corner.texture);
        Some([a?, b?, c?])
    });
    // Some files have places for a part of their faces only, or for none.
    match places.collect::<Option<Vec<_>>>() {
        Some(places) if !places.is_empty() => mesh.texture_faces = places,
        _ => mesh.texture_points.clear(),
    }
    Ok(mesh)
}

/// What follows a `g` or `o` in an OBJ file.
#[derive(Default)]
struct Group {
    polygons: Vec<Vec<Corner>>,
    has_lines: bool,
    has_points: bool,
}

impl Group {
    fn has_faces(&self) -> bool {
        self.polygons.iter().any(|polygon| polygon.len() > 2)
    }
}

/// The number at the beginning of a word, zero if there is none.
#[allow(clippy::cast_possible_truncation, reason = "MuJoCo keeps 32 bits too")]
fn number(word: &[u8]) -> f32 {
    let is_part = |byte: &u8| byte.is_ascii_digit() || b"+-.eE".contains(byte);
    let length = word.iter().position(|byte| !is_part(byte)).unwrap_or(word.len());
    let text = std::str::from_utf8(&word[..length]).unwrap_or_default();
    text.parse::<f64>().map_or(0.0, |number| number as f32)
}

/// A corner such as `3/1/2`: vertex, place in the texture and normal, counted from zero. The
/// file counts from one, and numbers below zero count back from the last of the `known`
/// vertices and places.
fn corner(word: &[u8], known: [usize; 2]) -> Option<Corner> {
    let mut parts = word.split(|&byte| byte == b'/').zip(known).map(|(part, known)| {
        let number: i64 = std::str::from_utf8(part).ok()?.parse().ok()?;
        let index = match number {
            0 => return None,
            1.. => number - 1,
            _ => i64::try_from(known).ok()?.checked_add(number)?,
        };
        u32::try_from(index).ok()
    });
    Some(Corner { vertex: parts.next()??, texture: parts.next().flatten() })
}

/// Cuts a polygon into triangles as tinyobjloader does.
fn cut(polygon: &[Corner], vertices: &[[f32; 3]], faces: &mut Vec<[Corner; 3]>) {
    let place = |corner: Corner| vertices.get(corner.vertex as usize).copied();
    match *polygon {
        // A missing vertex is reported later.
        [a, b, c] => faces.push([a, b, c]),
        [a, b, c, d] => {
            let (Some(pa), Some(pb), Some(pc), Some(pd)) = (place(a), place(b), place(c), place(d))
            else {
                return;
            };
            let square = |[x, y, z]: [f32; 3]| x * x + y * y + z * z;
            let diagonal =
                |p: [f32; 3], q: [f32; 3]| square([q[0] - p[0], q[1] - p[1], q[2] - p[2]]);
            // Along the shorter diagonal.
            if diagonal(pa, pc) < diagonal(pb, pd) {
                faces.extend([[a, b, c], [a, c, d]]);
            } else {
                faces.extend([[a, b, d], [b, c, d]]);
            }
        }
        [] | [_] | [_, _] => {}
        _ => cut_ears(polygon.to_vec(), &place, faces),
    }
}

/// Cuts off corners that have no other corner of the polygon inside.
fn cut_ears(
    mut rest: Vec<Corner>,
    place: &impl Fn(Corner) -> Option<[f32; 3]>,
    faces: &mut Vec<[Corner; 3]>,
) {
    let axes = flat_axes(&rest, place);
    let flat = |corner: Corner| place(corner).map_or([0.0; 2], |p| [p[axes[0]], p[axes[1]]]);
    let mut guess = 0;
    let mut tries = rest.len();
    while rest.len() > 3 && tries > 0 {
        let count = rest.len();
        guess %= count;
        tries -= 1;
        let ear = [0, 1, 2].map(|next| rest[(guess + next) % count]);
        let [a, b, c] = ear.map(flat);
        let turn = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]);
        let area = (a[0] * b[1] - a[1] * b[0]) * 0.5;
        let is_inside = |other: usize| contains([a, b, c], flat(rest[(guess + other) % count]));
        if turn * area < 0.0 || (3..count).any(is_inside) {
            guess += 1;
            continue;
        }
        faces.push(ear);
        rest.remove((guess + 1) % count);
        tries = rest.len();
    }
    if let [a, b, c] = rest[..] {
        faces.push([a, b, c]);
    }
}

/// The two axes in which a polygon is looked at, from its first real corner.
fn flat_axes(polygon: &[Corner], place: &impl Fn(Corner) -> Option<[f32; 3]>) -> [usize; 2] {
    let count = polygon.len();
    for index in 0..count {
        let corners = [0, 1, 2].map(|next| place(polygon[(index + next) % count]));
        let [Some(a), Some(b), Some(c)] = corners else { continue };
        let (u, v) = ([0, 1, 2].map(|i| b[i] - a[i]), [0, 1, 2].map(|i| c[i] - b[i]));
        let across = |i: usize, j: usize| (u[i] * v[j] - u[j] * v[i]).abs();
        let (x, y, z) = (across(1, 2), across(2, 0), across(0, 1));
        if x > f32::EPSILON || y > f32::EPSILON || z > f32::EPSILON {
            return match () {
                () if x > y && x > z => [1, 2],
                () if z > x && z > y => [0, 1],
                () => [0, 2],
            };
        }
    }
    [1, 2]
}

/// Whether a point is in a triangle, by counting the edges to one side of it.
fn contains(triangle: [[f32; 2]; 3], [x, y]: [f32; 2]) -> bool {
    let mut is_inside = false;
    for (index, [ax, ay]) in triangle.into_iter().enumerate() {
        let [bx, by] = triangle[(index + 2) % 3];
        if (ay > y) != (by > y) && x < (bx - ax) * (y - ay) / (by - ay) + ax {
            is_inside = !is_inside;
        }
    }
    is_inside
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read_obj(text: &str) -> Result<Vec<[u32; 3]>, String> {
        obj(text.as_bytes()).map(|mesh| mesh.faces)
    }

    #[test]
    fn faces_of_obj_files_are_cut_into_triangles() {
        let corners = "v 0 0 0\nv 2 0 0\nv 2 1 0\n v 0 1 0 0.5\r\nv 1 0.2 x\n";
        let faces = |faces: &str| read_obj(&format!("{corners}{faces}"));
        assert_eq!(faces("f 1 2/1/1 3//1 4"), Ok(vec![[0, 1, 3], [1, 2, 3]]));
        assert_eq!(faces("f -5 -4 -3\ng next\nf 1 2 4"), Ok(vec![[0, 1, 2]]));
        assert_eq!(faces("g\no\nf 1 2\nf 1 2 4"), Ok(vec![[0, 1, 3]]));
        // Not convex: the fifth corner is inside the rectangle.
        assert_eq!(faces("f 1 5 2 3 4").map(|faces| faces.len()), Ok(3));
        assert_eq!(faces("p 1\no a\nf 1 2 3"), Ok(vec![]));
        for wrong in ["f 0 1 2", "f 1 2 -9", "f a b c", "l 1 2"] {
            assert!(faces(wrong).is_err(), "{wrong}");
        }
    }

    #[test]
    fn corners_of_obj_files_keep_their_place_in_the_picture() {
        let corners = "v 0 0 0\nv 2 0 0\nv 2 1 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 1 1\nvt 0 0.75\n";
        let mesh = obj(format!("{corners}f 1/4 2/-3/1 3/2 4/1").as_bytes()).unwrap();
        assert_eq!(mesh.faces, [[0, 1, 3], [1, 2, 3]]);
        assert_eq!(mesh.texture_faces, [[3, 1, 0], [1, 1, 0]]);
        assert_eq!(mesh.texture_points[3], [0.0, 0.25]);
        // Places for a part of the corners are of no use.
        let mesh = obj(format!("{corners}f 1/1 2/2 3").as_bytes()).unwrap();
        assert!(mesh.texture_points.is_empty() && mesh.texture_faces.is_empty());
    }

    #[test]
    fn numbers_of_obj_files_end_where_letters_begin() {
        for (word, value) in [("1.5", 1.5), ("-.5e1x", -5.0), ("nan", 0.0), ("", 0.0), ("1e", 0.0)]
        {
            assert_eq!(number(word.as_bytes()), value, "{word}");
        }
    }

    #[test]
    fn equal_vertices_become_one() {
        let vertices = vec![[0.0; 3], [1.0, 0.0, 0.0], [-0.0, 0.0, 0.0], [1.0, 2.0, 3.0]];
        let mesh = Triangles { vertices, faces: vec![[2, 1, 3]], ..Triangles::default() };
        let joined = mesh.clone().joined().unwrap();
        assert_eq!((joined.vertices.len(), &joined.faces), (3, &vec![[0, 1, 2]]));
        // What belongs to a vertex stays apart, as at the seam of a picture around a ball.
        let points = vec![[0.0; 2], [0.5; 2], [1.0; 2], [0.2; 2]];
        let joined = Triangles { texture_points: points.clone(), ..mesh.clone() }.joined().unwrap();
        assert_eq!(
            (joined.texture_points, joined.texture_faces),
            (points.clone(), vec![[2, 1, 3]])
        );
        let loose = Triangles { faces: vec![], texture_points: points, ..mesh.clone() };
        assert_eq!(loose.joined().unwrap().texture_points, [[0.0; 2], [0.5; 2], [0.2; 2]]);
        let wrong = Triangles { faces: vec![[0, 1, 4]], ..mesh.clone() };
        assert!(wrong.joined().unwrap_err().contains("does not exist"));
        let wrong = Triangles { vertices: vec![[f32::NAN; 3]], ..mesh };
        assert!(wrong.joined().unwrap_err().contains("not finite"));
    }

    #[test]
    fn damaged_files_are_refused() {
        let mut file = vec![0; 84 + 50];
        file[80] = 1;
        assert_eq!(stl(&file).unwrap().faces, [[0, 1, 2]]);
        assert!(stl(&file[..133]).is_err());
        assert!(stl(&file[..83]).is_err());
        file[80] = 2;
        assert!(stl(&file).is_err());

        let header = |counts: [i32; 4]| counts.map(i32::to_le_bytes).concat();
        let file = [header([4, 0, 4, 1]), vec![0; 4 * (12 + 8 + 3)]].concat();
        let mesh = msh(&file).unwrap();
        assert_eq!((mesh.vertices.len(), mesh.faces), (4, vec![[0; 3]]));
        for counts in [[4, 0, 0, 1], [3, 0, 3, 1], [4, 3, 0, 1], [-1; 4], [i32::MAX; 4]] {
            assert!(msh(&header(counts)).is_err(), "{counts:?}");
        }
    }
}
