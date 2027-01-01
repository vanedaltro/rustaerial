//! What a shape looks like: its triangles, its material and the picture on it.

use rustaerial_math::Vec3;
use rustaerial_model::scene::{
    HeightField, Lens, LightKind, Material, Mesh, Scene, Shape, ShapeKind, Texture, TextureKind,
    TextureRole,
};

use crate::geometry::{Geometry, Solid};
use crate::instance::{Look, Mapping, narrow};
use crate::lights::MOST_LIGHTS;
use crate::pictures::Shown;

/// How far a plane without end is drawn, in metres. At a height of 10 m, its edge is
/// then less than half a pixel below the horizon in a picture of 1080 rows.
pub(crate) const FAR: f64 = 100_000.0;

/// The cosine of the angle between two triangles of a mesh, 37 degrees, from which on there is
/// an edge between them. MuJoCo has the same.
const SMOOTH: f64 = 0.8;
/// Terrain is shown with the flat triangles that things touch, as in MuJoCo. Only those in one
/// plane belong together.
const FLAT: f64 = 1.0 - 1e-9;

/// The triangles of a shape, and how to stretch them.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Form {
    /// Their number in the geometry.
    pub geometry: usize,
    pub size: Vec3<f64>,
    pub half_length: f64,
    /// The radius of a sphere around its centre that has all of it. Infinite for a plane
    /// without end.
    pub radius: f64,
}

/// Collects triangles and pictures, each only once, and what cannot be drawn.
#[derive(Default)]
pub(crate) struct Builder {
    pub geometry: Geometry,
    pub pictures: Vec<Shown>,
    pub left_out: Vec<String>,
    /// The number of a texture in the scene, whether its opacity counts, and its number here.
    known: Vec<(usize, bool, Option<usize>)>,
    meshes: Vec<Option<usize>>,
    fields: Vec<Option<usize>>,
}

impl Builder {
    pub fn new(scene: &Scene) -> Self {
        Self {
            geometry: Geometry::basic(),
            meshes: vec![None; scene.meshes.len()],
            fields: vec![None; scene.height_fields.len()],
            ..Self::default()
        }
    }

    /// The triangles of a shape. `None` for one that names something that does not exist,
    /// which no loader makes.
    pub fn form(&mut self, shape: &Shape, scene: &Scene) -> Option<Form> {
        let form = |solid: Solid, size: Vec3<f64>, half_length: f64, radius: f64| {
            Some(Form { geometry: solid as usize, size, half_length, radius })
        };
        let round = |radius: f64| Vec3::splat(radius);
        match shape.kind {
            ShapeKind::Plane { shown } => {
                let [x, y] = shown.map(|side| if side > 0.0 { side } else { FAR });
                let size = Vec3::new(x, y, 1.0);
                if shown.iter().any(|side| *side <= 0.0) {
                    form(Solid::Endless, size, 0.0, f64::INFINITY)
                } else {
                    form(Solid::Square, size, 0.0, x.hypot(y))
                }
            }
            ShapeKind::Sphere { radius } => form(Solid::Ball, round(radius), 0.0, radius),
            ShapeKind::Capsule { radius, half_length } => {
                form(Solid::Capsule, round(radius), half_length, radius + half_length)
            }
            ShapeKind::Cylinder { radius, half_length } => {
                let size = Vec3::new(radius, radius, half_length);
                form(Solid::Cylinder, size, 0.0, radius.hypot(half_length))
            }
            ShapeKind::Ellipsoid { semi_axes: size } => {
                form(Solid::Ball, size, 0.0, size.x.max(size.y).max(size.z))
            }
            ShapeKind::Box { half_lengths } => {
                form(Solid::Cube, half_lengths, 0.0, half_lengths.norm())
            }
            ShapeKind::Mesh { mesh: number } => {
                let mesh = scene.meshes.get(number)?;
                let known = &mut self.meshes[number];
                let geometry = *known.get_or_insert_with(|| add_mesh(&mut self.geometry, mesh));
                let far = mesh.vertices.iter().map(|&vertex| wide(vertex).norm());
                let radius = far.fold(0.0, f64::max);
                Some(Form { geometry, size: round(1.0), half_length: 0.0, radius })
            }
            ShapeKind::HeightField { field: number } => {
                let field = scene.height_fields.get(number)?;
                let known = &mut self.fields[number];
                let geometry = *known.get_or_insert_with(|| add_field(&mut self.geometry, field));
                let grid = &field.grid;
                let high = grid.heights.iter().copied().fold(grid.depth, f64::max);
                let radius = Vec3::new(grid.half_lengths[0], grid.half_lengths[1], high).norm();
                Some(Form { geometry, size: round(1.0), half_length: 0.0, radius })
            }
        }
    }

    /// The triangles of a straight part of a tendon. Its length follows from the state.
    pub fn rope(width: f64) -> Form {
        let size = Vec3::splat(width);
        Form { geometry: Solid::Capsule as usize, size, half_length: 0.0, radius: width }
    }

    /// The picture on a shape with this material: its number, or 0 if it has none, and how it
    /// lies there.
    pub fn picture(
        &mut self,
        shape: &Shape,
        material: &Material,
        scene: &Scene,
    ) -> (usize, Mapping) {
        let of = |role| material.textures.iter().find(|(other, _)| *other == role);
        let with_opacity = of(TextureRole::ColorAndOpacity);
        let Some(&(_, texture)) = with_opacity.or(of(TextureRole::Color)) else {
            return (0, Mapping::None);
        };
        let has_opacity = with_opacity.is_some();
        let number = self.show(texture, has_opacity, scene);
        let Some((number, picture)) = number.zip(scene.textures.get(texture)) else {
            return (0, Mapping::None);
        };
        (number + 1, mapping(shape, material, picture.kind, scene))
    }

    /// The number of a texture here. `None` if it has no pixels to show.
    pub fn show(&mut self, texture: usize, has_opacity: bool, scene: &Scene) -> Option<usize> {
        let is_it = |known: &&(usize, bool, _)| (known.0, known.1) == (texture, has_opacity);
        if let Some((.., number)) = self.known.iter().find(is_it) {
            return *number;
        }
        let picture = scene.textures.get(texture)?.clone();
        let shown = Shown { picture, has_opacity };
        let number = shown.is_whole().then_some(self.pictures.len());
        if number.is_some() {
            self.pictures.push(shown);
        } else {
            let name = named("texture", &shown.picture.name, texture);
            self.left_out.push(format!("{name} is not drawn: KTX files are not read"));
        }
        self.known.push((texture, has_opacity, number));
        number
    }

    /// Names what is in the scene and looks different here, or is not there. Each thing once,
    /// however many shapes have it.
    pub fn compare(&mut self, scene: &Scene) {
        let mut say = |text: String| self.left_out.push(text);
        let used = |number: usize| scene.shapes.iter().any(|shape| shape.material == Some(number));
        for (number, material) in scene.materials.iter().enumerate().filter(|(it, _)| used(*it)) {
            let name = named("material", &material.name, number);
            if material.reflectance > 0.0 {
                say(format!("{name} is drawn without 'reflectance': nothing is mirrored"));
            }
            let roles = material.textures.iter().filter_map(|(role, _)| role_name(*role));
            let roles: Vec<_> = roles.collect();
            if !roles.is_empty() {
                let roles = roles.join(", ");
                say(format!("{name} is drawn without its textures for {roles}"));
            }
        }
        for (number, camera) in scene.cameras.iter().enumerate() {
            let has = [
                (camera.lens == Lens::Orthographic, "'orthographic'"),
                (camera.lens == Lens::Fisheye, "'fisheye'"),
                (camera.distortion != [0.0; 8], "'distortion'"),
                (camera.lens_shift != [0.0; 2], "'principal'"),
            ];
            let has: Vec<_> = has.iter().filter(|(has, _)| *has).map(|(_, name)| *name).collect();
            if !has.is_empty() {
                let name = named("camera", &camera.name, number);
                let has = has.join(" and ");
                say(format!("{name} sees like one without {has}: straight, and to its middle"));
            }
        }
        for (number, camera) in scene.cameras.iter().enumerate().filter(|(_, it)| !has_width(it)) {
            let name = named("camera", &camera.name, number);
            say(format!("{name} has no focal length for its width: that for its height counts"));
        }
        let lights = || scene.lights.iter().enumerate();
        for (number, light) in lights() {
            let name = named("light", &light.name, number);
            if light.kind == LightKind::Image {
                say(format!("{name} is not drawn: light from a picture is not possible"));
            } else if light.intensity > 0.0 {
                say(format!("{name} is drawn without 'intensity': 'diffuse' is its strength"));
            }
        }
        let shining = || lights().filter(|(_, light)| is_shining(light));
        if shining().count() > MOST_LIGHTS {
            say(format!("only the first {MOST_LIGHTS} lights are drawn"));
        }
        let mut casting = shining().take(MOST_LIGHTS).filter(|(_, light)| light.casts_shadow);
        if let (Some((number, light)), Some(_)) = (casting.next(), casting.next()) {
            let name = named("light", &light.name, number);
            say(format!("only {name} casts a shadow: there is room for one"));
        }
        let skies = scene.textures.iter().filter(|texture| texture.kind == TextureKind::Sky);
        if skies.count() > 1 {
            say("only the first texture for the sky is drawn".into());
        }
    }
}

/// Whether it is known how wide a camera sees.
pub(crate) fn has_width(camera: &rustaerial_model::scene::Camera) -> bool {
    camera.stretch > 0.0 && camera.stretch.is_finite()
}

/// Whether a light can be drawn, and is on.
pub(crate) fn is_shining(light: &rustaerial_model::scene::Light) -> bool {
    light.is_active && light.kind != LightKind::Image
}

/// How people find something: its name, or its number without one.
pub(crate) fn named(kind: &str, name: &str, number: usize) -> String {
    if name.is_empty() { format!("{kind} {number}") } else { format!("{kind} '{name}'") }
}

/// The roles of textures that change nothing here.
fn role_name(role: TextureRole) -> Option<&'static str> {
    match role {
        TextureRole::Color | TextureRole::ColorAndOpacity => None,
        TextureRole::Occlusion => Some("occlusion"),
        TextureRole::Roughness => Some("roughness"),
        TextureRole::Metallic => Some("metallic"),
        TextureRole::Normal => Some("normal"),
        TextureRole::Opacity => Some("opacity"),
        TextureRole::Emissive => Some("emissive"),
        TextureRole::Packed => Some("orm"),
    }
}

fn wide(vertex: Vec3<f32>) -> Vec3<f64> {
    Vec3::from_array(vertex.to_array().map(f64::from))
}

/// The places in a picture of a surface that brings none: straight from above.
fn from_above(vertex: Vec3<f64>) -> [f64; 2] {
    [0.5 * vertex.x, -0.5 * vertex.y]
}

/// Whether a mesh says where its corners are in a picture.
fn has_places(mesh: &Mesh) -> bool {
    !mesh.texture_points.is_empty() && mesh.texture_triangles.len() == mesh.triangles.len()
}

fn add_mesh(geometry: &mut Geometry, mesh: &Mesh) -> usize {
    let vertices: Vec<_> = mesh.vertices.iter().map(|&vertex| wide(vertex)).collect();
    let has_places = has_places(mesh);
    geometry.surface(&vertices, &mesh.triangles, SMOOTH, |triangle, corner| {
        if has_places {
            let point = mesh.texture_triangles[triangle][corner] as usize;
            return mesh.texture_points.get(point).map_or([0.0; 2], |point| point.map(f64::from));
        }
        from_above(vertices[mesh.triangles[triangle][corner] as usize])
    });
    geometry.parts.len() - 1
}

/// The top of terrain with the same triangles that contacts have, its walls and its bottom.
fn add_field(geometry: &mut Geometry, field: &HeightField) -> usize {
    let grid = &field.grid;
    let (rows, columns) = (grid.rows, grid.columns);
    let mut vertices = Vec::with_capacity(rows * columns + 4 * (rows + columns));
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    // More than 2^32 corners fit into no card. Then the triangles make no sense and are not
    // there, instead of an overflow.
    let index = |at: usize| u32::try_from(at).unwrap_or(u32::MAX);
    #[allow(clippy::cast_precision_loss, reason = "there is no memory for so many lines")]
    let along = |line: usize, lines: usize, half: f64| {
        half * (2.0 * line as f64 / lines.saturating_sub(1).max(1) as f64 - 1.0)
    };
    for row in 0..rows {
        for column in 0..columns {
            let height = grid.heights.get(row * columns + column).copied().unwrap_or(0.0);
            vertices.push(Vec3::new(
                along(column, columns, grid.half_lengths[0]),
                along(row, rows, grid.half_lengths[1]),
                height,
            ));
        }
    }
    let at = |row: usize, column: usize| row * columns + column;
    for row in 1..rows {
        for column in 1..columns {
            let (low, high) = (index(at(row - 1, column - 1)), index(at(row, column)));
            triangles.push([index(at(row, column - 1)), low, high]);
            triangles.push([low, index(at(row - 1, column)), high]);
        }
    }
    // Around the border, against the clock from above, with corners of their own, so that the
    // edge stays sharp.
    if rows > 1 && columns > 1 {
        let border = (0..columns - 1)
            .map(|column| at(0, column))
            .chain((0..rows - 1).map(|row| at(row, columns - 1)))
            .chain((1..columns).rev().map(|column| at(rows - 1, column)))
            .chain((1..rows).rev().map(|row| at(row, 0)));
        let mut border: Vec<_> = border.collect();
        border.push(border[0]);
        let first = vertices.len();
        for corner in border {
            let top = vertices[corner];
            vertices.extend([Vec3 { z: -grid.depth, ..top }, top]);
        }
        for low in (first..vertices.len() - 2).step_by(2) {
            let [low, high, next, next_high] = [low, low + 1, low + 2, low + 3].map(index);
            triangles.push([low, next, next_high]);
            triangles.push([low, next_high, high]);
        }
        let bottom = index(vertices.len());
        let [x, y] = grid.half_lengths;
        for (x, y) in [(-x, -y), (-x, y), (x, y), (x, -y)] {
            vertices.push(Vec3::new(x, y, -grid.depth));
        }
        triangles.push([bottom, bottom.saturating_add(1), bottom.saturating_add(2)]);
        triangles.push([bottom, bottom.saturating_add(2), bottom.saturating_add(3)]);
    }
    geometry.surface(&vertices, &triangles, FLAT, |triangle, corner| {
        from_above(vertices[triangles[triangle][corner] as usize])
    });
    geometry.parts.len() - 1
}

/// How a picture lies on a shape. These are the rules of MuJoCo's own renderer, measured with
/// version 4.2.0. Its documentation says less, and for `texuniform` of a cube the opposite.
fn mapping(shape: &Shape, material: &Material, kind: TextureKind, scene: &Scene) -> Mapping {
    let [across, up] = material.texture_repeat;
    let is_uniform = material.is_texture_uniform;
    let mesh = match shape.kind {
        ShapeKind::Mesh { mesh } => scene.meshes.get(mesh),
        _ => None,
    };
    // Half the size of the shape, as MuJoCo keeps it.
    let size = match shape.kind {
        ShapeKind::Plane { shown: [x, y] } => Vec3::new(x, y, 1.0),
        ShapeKind::Sphere { radius } => Vec3::splat(radius),
        ShapeKind::Capsule { radius, half_length }
        | ShapeKind::Cylinder { radius, half_length } => Vec3::new(radius, radius, half_length),
        ShapeKind::Ellipsoid { semi_axes } => semi_axes,
        ShapeKind::Box { half_lengths } => half_lengths,
        ShapeKind::HeightField { field } => {
            scene.height_fields.get(field).map_or(Vec3::splat(1.0), |field| {
                let grid = &field.grid;
                let highest = grid.heights.iter().copied().fold(0.0, f64::max);
                let [x, y] = grid.half_lengths;
                Vec3::new(x, y, 0.25 * highest + 0.5 * grid.depth)
            })
        }
        ShapeKind::Mesh { .. } => {
            let vertices = mesh.map_or(&[][..], |mesh| &mesh.vertices);
            vertices.iter().fold(Vec3::ZERO, |most: Vec3<f64>, vertex| {
                let vertex = wide(*vertex);
                Vec3::new(
                    most.x.max(vertex.x.abs()),
                    most.y.max(vertex.y.abs()),
                    most.z.max(vertex.z.abs()),
                )
            })
        }
    };
    let is_surface = matches!(shape.kind, ShapeKind::Mesh { .. } | ShapeKind::HeightField { .. });
    let one_by = |size: f64| 1.0 / size.max(1e-9);
    if kind != TextureKind::Flat {
        return Mapping::Cube(match (is_surface, is_uniform) {
            (true, true) => size,
            (true, false) | (false, true) => Vec3::splat(1.0),
            (false, false) => Vec3::new(one_by(size.x), one_by(size.y), one_by(size.z)),
        });
    }
    let factor = |size: f64| if is_uniform { size } else { 1.0 };
    let scale = [across * factor(size.x), up * factor(size.y)];
    match shape.kind {
        // The triangles have the place from the middle, in parts of half the size.
        ShapeKind::Plane { shown } if shown.iter().any(|side| *side <= 0.0) => {
            let repeat = [across, up];
            let is_endless = shown.map(|side| side <= 0.0);
            let each = |axis: usize| {
                if is_endless[axis] {
                    // `World::draw` adds how far the plane went along with the camera.
                    (repeat[axis] * FAR, 0.5)
                } else {
                    // Measured too: half a picture away from where that of a square begins.
                    (scale[axis], 0.5 * scale[axis] + 0.5)
                }
            };
            let [(a, c), (b, d)] = [each(0), each(1)];
            Mapping::Flat { scale: [a, b], offset: [c, d] }
        }
        _ if is_surface && !mesh.is_some_and(has_places) => {
            let factor = |size: f64| if is_uniform { 1.0 } else { one_by(size) };
            let scale = [across * factor(size.x), up * factor(size.y)];
            Mapping::Flat { scale, offset: [0.5; 2] }
        }
        _ => Mapping::Flat { scale, offset: [0.0; 2] },
    }
}

/// How a shape looks. MuJoCo's `shininess` is an exponent of Phong's model divided by
/// 128; the roughness with the same width of highlights is from B. Walter et al.,
/// "Microfacet Models for Refraction through Rough Surfaces", EGSR 2007, section 5.
pub(crate) fn look(color: [f64; 4], material: &Material) -> Look {
    let from_shininess = (2.0 / (material.shininess.max(0.0) * 128.0 + 2.0)).powf(0.25);
    let share = |value: f64| narrow(value.clamp(0.0, 1.0));
    Look {
        color: color.map(share),
        metallic: share(material.metallic.unwrap_or(0.0)),
        roughness: share(material.roughness.unwrap_or(from_shininess)),
        emission: narrow(material.emission.max(0.0)),
        specular: share(material.specular),
        is_lit: true,
    }
}

/// The first texture for the sky.
pub(crate) fn sky(textures: &[Texture]) -> Option<usize> {
    textures.iter().position(|texture| texture.kind == TextureKind::Sky)
}

#[cfg(test)]
mod tests {
    use rustaerial_model::HeightFieldSpec;

    use super::*;

    #[test]
    fn terrain_is_closed_and_faces_outwards() {
        let heights = vec![0.0, 1.0, 0.5, 2.0, 0.25, 0.0];
        let grid = HeightFieldSpec {
            rows: 2,
            columns: 3,
            half_lengths: [2.0, 0.5],
            depth: 0.75,
            heights: heights.clone(),
        };
        let mut geometry = Geometry::default();
        add_field(&mut geometry, &HeightField { grid, ..HeightField::default() });
        let corners = |triangle: &[u32; 3]| {
            triangle.map(|at| {
                let [x, y, z, ..] = geometry.vertices[at as usize].map(f64::from);
                Vec3::new(x, y, z)
            })
        };
        let triangles = geometry.indices.as_chunks::<3>().0.iter().map(corners);
        let volume: f64 = triangles.map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum();
        // Under a triangle is its area times the mean of its corners.
        let h = &heights;
        let tops = [[3, 0, 4], [0, 1, 4], [4, 1, 5], [1, 2, 5]];
        let above: f64 = tops.iter().map(|t| (h[t[0]] + h[t[1]] + h[t[2]]) / 3.0).sum();
        // Each triangle covers 2 m by 1 m by a half.
        assert!((volume - (above + 4.0 * 0.75)).abs() < 1e-6, "{volume}");
    }
}
