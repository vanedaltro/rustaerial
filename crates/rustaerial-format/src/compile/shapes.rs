//! `geom`: the shapes of bodies, and the mass that they have.
//!
//! The formulas and checks are those of `mjCGeom` in `user_objects.cc` of MuJoCo
//! 4.2.0, see THIRD-PARTY.md.

use std::f64::consts::PI;

use rustaerial_math::Vec3;
use rustaerial_model::scene::{Shape, ShapeKind};
use rustaerial_model::{EllipsoidSpec, FluidCoefficients, MassProperties};

use super::assets::{Assets, Extent, reference};
use super::bodies::Item;
use super::contact::Surface;
use super::mass::LEAST;
use super::{Context, Source};
use crate::document::Element;
use crate::names::Kind;
use crate::pose::{Pose, check_position, from_z};
use crate::report::Report;
use crate::settings::Settings;
use crate::value::Layers;

/// The kinds of shapes as they are written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Form {
    Plane,
    HeightField,
    Sphere,
    Capsule,
    Ellipsoid,
    Cylinder,
    Box,
    Mesh,
    Sdf,
}

pub(super) const FORMS: [(&str, Form); 9] = [
    ("plane", Form::Plane),
    ("hfield", Form::HeightField),
    ("sphere", Form::Sphere),
    ("capsule", Form::Capsule),
    ("ellipsoid", Form::Ellipsoid),
    ("cylinder", Form::Cylinder),
    ("box", Form::Box),
    ("mesh", Form::Mesh),
    ("sdf", Form::Sdf),
];

/// A shape with what the scene does not say about it.
#[derive(Clone, Debug)]
pub(super) struct Solid<'a> {
    pub item: Item<'a>,
    /// The number of its body is set at the end.
    pub shape: Shape,
    /// Without that of the material.
    pub own_color: [f64; 4],
    /// The mesh that it has or was fitted to.
    pub mesh: Option<usize>,
    /// In the axes of the body, like the shape.
    pub mass: MassProperties<f64>,
    /// Of MuJoCo's ellipsoid fluid model, if it has that.
    pub fluid: Option<FluidCoefficients<f64>>,
    pub surface: Surface,
}

/// The attributes of a shape that do not refer to others.
struct Values {
    form: Form,
    place: Place,
    mass: Option<f64>,
    density: f64,
    is_shell: bool,
    fluid: Option<FluidCoefficients<f64>>,
    surface: Surface,
    collision_type: i32,
    collision_affinity: i32,
    casts_shadow: bool,
    group: i32,
    color: [f64; 4],
    fit_scale: f64,
    /// Whether it takes the size of the box around a mesh instead of that of the
    /// box with the same inertia.
    fits_box: bool,
}

/// Where a shape or site is, and its size.
pub(super) struct Place {
    pub size: [f64; 3],
    pub pose: Pose,
    /// The two points of `fromto`.
    pub ends: Option<[f64; 6]>,
}

impl Place {
    pub(super) fn read(
        layers: &Layers<'_>,
        size: f64,
        settings: &Settings,
        report: &mut Report,
    ) -> Self {
        Self {
            size: layers.some_numbers("size", [size; 3], report),
            pose: Pose::read(layers, settings, report),
            ends: layers.numbers("fromto", report),
        }
    }

    /// Uses `fromto`, if it is given. The error completes the sentence "'fromto'
    /// ...".
    pub(super) fn resolve(&mut self, form: Form) -> Result<(), &'static str> {
        let Some([ax, ay, az, bx, by, bz]) = self.ends else { return Ok(()) };
        if !matches!(form, Form::Capsule | Form::Cylinder | Form::Ellipsoid | Form::Box) {
            return Err("is only possible for a capsule, cylinder, ellipsoid or box");
        }
        if self.pose.position != Vec3::ZERO {
            return Err("already gives the position, so 'pos' cannot be given too");
        }
        let (a, b) = (Vec3::new(ax, ay, az), Vec3::new(bx, by, bz));
        let half_length = (a - b).norm() / 2.0;
        if half_length < LEAST {
            return Err("needs two points that are apart");
        }
        let radius = self.size[0];
        self.size = match form {
            Form::Ellipsoid | Form::Box => [radius, radius, half_length],
            _ => [radius, half_length, 0.0],
        };
        let attitude = from_z(a - b)?;
        self.pose = Pose { position: (a + b) * 0.5, attitude };
        Ok(())
    }
}

/// The shape of this form, if that has a size of its own.
pub(super) fn kind(form: Form, [x, y, z]: [f64; 3]) -> Result<Option<ShapeKind>, String> {
    let (kind, needed) = match form {
        Form::Plane if z > 0.0 => (ShapeKind::Plane { shown: [x, y] }, 0),
        Form::Plane => {
            return Err("needs a third number above zero, the distance of the lines that are \
                        drawn on it"
                .into());
        }
        Form::Sphere => (ShapeKind::Sphere { radius: x }, 1),
        Form::Capsule => (ShapeKind::Capsule { radius: x, half_length: y }, 2),
        Form::Cylinder => (ShapeKind::Cylinder { radius: x, half_length: y }, 2),
        Form::Ellipsoid => (ShapeKind::Ellipsoid { semi_axes: Vec3::new(x, y, z) }, 3),
        Form::Box => (ShapeKind::Box { half_lengths: Vec3::new(x, y, z) }, 3),
        Form::Mesh | Form::Sdf | Form::HeightField => return Ok(None),
    };
    if let Some(wrong) = [x, y, z].iter().take(needed).find(|size| size.is_nan() || **size <= 0.0) {
        let numbers = if needed == 1 { "1 number".into() } else { format!("{needed} numbers") };
        return Err(format!("must have {numbers} above zero for this shape, but has {wrong}"));
    }
    if [x, y, z].iter().any(|size| size.is_infinite()) {
        return Err("must be finite".into());
    }
    Ok(Some(kind))
}

fn read(layers: &Layers<'_>, settings: &Settings, report: &mut Report) -> Values {
    let fluid = layers.word("fluidshape", &[("none", false), ("ellipsoid", true)], report);
    let [blunt_drag, slender_drag, angular_drag, kutta_lift, magnus_lift] =
        layers.some_numbers("fluidcoef", [0.5, 0.25, 1.5, 1.0, 1.0], report);
    let coefficients =
        FluidCoefficients { blunt_drag, slender_drag, angular_drag, kutta_lift, magnus_lift };
    Values {
        form: layers.word("type", &FORMS, report).unwrap_or(Form::Sphere),
        place: Place::read(layers, 0.0, settings, report),
        mass: layers.number("mass", report),
        density: layers.number("density", report).unwrap_or(1000.0),
        is_shell: layers.boolean("shellinertia", report).unwrap_or(false),
        fluid: fluid.unwrap_or(false).then_some(coefficients),
        surface: Surface::read(layers, report),
        collision_type: layers.integer("contype", report).unwrap_or(1),
        collision_affinity: layers.integer("conaffinity", report).unwrap_or(1),
        casts_shadow: layers.boolean("castshadow", report).unwrap_or(true),
        group: layers.integer("group", report).unwrap_or(0),
        color: layers.numbers("rgba", report).unwrap_or(NO_COLOR),
        fit_scale: layers.number("fitscale", report).unwrap_or(1.0),
        fits_box: settings.fits_bounding_box,
    }
}

/// The colour of shapes that give none. MuJoCo then shows that of the material.
const NO_COLOR: [f64; 4] = [0.5, 0.5, 0.5, 1.0];

pub(super) fn check_default(layers: &Layers<'_>, source: &Source<'_>, report: &mut Report) {
    read(layers, &source.settings, report);
}

/// Compiles a shape. There is none if something about it is wrong or not
/// supported, which was then reported.
///
/// `has_mass` says whether its body takes the mass from its shapes.
pub(super) fn compile<'a>(
    context: &mut Context<'a, '_>,
    item: &Item<'a>,
    assets: &Assets,
    has_mass: bool,
) -> Option<Solid<'a>> {
    let Item { element, scope } = item;
    let errors = context.report.errors();
    let layers = context.layers(*element, scope);
    let settings = &context.sources[scope.source].settings;
    let mut values = read(&layers, settings, context.report);
    let index = context.scene.shapes.len();
    let name = context.names.add(Kind::Geom, *element, scope, index, context.report);
    let material = reference(context, item, &layers, Kind::Material, "material");
    let mesh = reference(context, item, &layers, Kind::Mesh, "mesh");
    let form = values.form;

    let field = reference(context, item, &layers, Kind::HeightField, "hfield");
    if form == Form::Sdf {
        let text = "shapes of this type are not supported. This one has no effect";
        context.report.warn(*element, text);
        return None;
    }
    let names_field = layers.text("hfield").is_some_and(|name| !name.is_empty());
    if (form == Form::HeightField) != names_field {
        let text = "a shape of type 'hfield' needs the name of one in 'hfield', and no other \
                    shape can have it";
        context.report.error(*element, text);
        return None;
    }
    if let Err(problem) = values.place.resolve(form) {
        context.report.error_at(*element, "fromto", format!("'fromto' {problem}"));
        return None;
    }
    let mut extent = None;
    if layers.text("mesh").is_some_and(|mesh| !mesh.is_empty()) {
        let found = fit_to_mesh(context, *element, &mut values, mesh?, assets)?;
        extent = (form == Form::Mesh).then_some(found);
    } else if form == Form::Mesh {
        context.report.error(*element, "a shape of type 'mesh' needs the name of one in 'mesh'");
        return None;
    }
    let kind = match (kind(form, values.place.size), mesh) {
        (Ok(Some(kind)), _) => kind,
        (Ok(None), _) if form == Form::HeightField => {
            let field = field?;
            // A wrong or unsupported one was reported.
            if context.scene.height_fields[field].grid.heights.is_empty() {
                return None;
            }
            ShapeKind::HeightField { field }
        }
        (Ok(None), Some(mesh)) => ShapeKind::Mesh { mesh },
        (Ok(None), None) => return None,
        (Err(problem), _) => {
            // It can follow from another mistake, such as a class that is missing.
            if context.report.errors() == errors {
                context.report.error_at(*element, "size", format!("'size' {problem}"));
            }
            return None;
        }
    };

    // For the mass, MuJoCo takes terrain as a box of about the same size.
    let solid = match kind {
        ShapeKind::HeightField { field } => {
            let grid = &context.scene.height_fields[field].grid;
            let ([x, y], highest) = (grid.half_lengths, assets.highest[field]);
            let height = 0.25 * highest + 0.5 * grid.depth;
            ShapeKind::Box { half_lengths: Vec3::new(x, y, height) }
        }
        _ => kind,
    };
    let (mass, principal) = mass(solid, extent.as_ref(), &values);
    let least = [mass, principal.x, principal.y, principal.z, values.density];
    if has_mass && least.into_iter().any(|value| value < 0.0) {
        context.report.error(*element, "the mass and density of a shape cannot be below zero");
    }
    let pose = scope.frame.then(values.place.pose);
    check_position(pose.position, *element, context.report);
    let (center, attitude) = (pose.position, pose.attitude);
    let from_mesh = || mesh.and_then(|mesh| assets.materials.get(mesh).copied()?);
    let material = material.or_else(from_mesh);
    let color = match material.and_then(|material| context.scene.materials.get(material)) {
        Some(material) if values.color == NO_COLOR => material.color,
        _ => values.color,
    };
    let shape = Shape {
        name,
        body: 0,
        position: center,
        attitude,
        kind,
        color,
        material,
        group: values.group,
        // A row of bits, whatever the sign.
        collision_type: values.collision_type.cast_unsigned(),
        collision_affinity: values.collision_affinity.cast_unsigned(),
        casts_shadow: values.casts_shadow,
    };
    let mass = MassProperties { mass, center, principal, attitude };
    let Values { color: own_color, fluid, surface, .. } = values;
    Some(Solid { item: item.clone(), shape, own_color, mesh, mass, fluid, surface })
}

/// Moves a shape to where a mesh is, and gives it the size of the mesh if it is
/// not a mesh itself.
fn fit_to_mesh(
    context: &mut Context<'_, '_>,
    element: Element<'_>,
    values: &mut Values,
    index: usize,
    assets: &Assets,
) -> Option<Extent> {
    let report = &mut *context.report;
    let Some(extent) = *assets.extents.get(index)? else {
        // If the mesh has a mistake, that is enough.
        if !report.has_errors() {
            let text = "the mesh of this shape is not supported, so it has no effect";
            report.warn_at(element, "mesh", text);
        }
        return None;
    };
    if values.place.ends.is_some() {
        report.error_at(element, "fromto", "'fromto' cannot be used with a mesh");
    }
    let mut center = Vec3::ZERO;
    match values.form {
        Form::Plane => {
            report.error_at(element, "mesh", "a plane cannot be fitted to a mesh");
            return None;
        }
        Form::Mesh if values.is_shell => {
            let text = "the inertia of a mesh is chosen with 'inertia' of the <mesh>";
            report.error_at(element, "shellinertia", text);
        }
        Form::Mesh => {}
        _ => center = fit(&extent, values),
    }
    let mesh = &context.scene.meshes[index];
    let within = Pose { position: mesh.position, attitude: mesh.attitude };
    let pose = values.place.pose.then(within);
    values.place.pose = Pose { position: pose.point(center), ..pose };
    Some(extent)
}

/// Gives a shape the size of a mesh. Returns its centre in the mesh.
fn fit(mesh: &Extent, values: &mut Values) -> Vec3<f64> {
    let to_box = values.fits_box;
    let size = &mut values.place.size;
    let center = if to_box { (mesh.lower + mesh.upper) * 0.5 } else { Vec3::ZERO };
    let Vec3 { x, y, z } = if to_box { mesh.upper - center } else { mesh.half_lengths };
    let across = if to_box { x.max(y) } else { f64::midpoint(x, y) };
    match values.form {
        Form::Sphere if to_box => size[0] = x.max(y).max(z),
        Form::Sphere => size[0] = (x + y + z) / 3.0,
        Form::Capsule if to_box => (size[0], size[1]) = (across, z - across),
        Form::Capsule => (size[0], size[1]) = (across, (z - across / 2.0).max(0.0)),
        Form::Cylinder => (size[0], size[1]) = (across, z),
        _ => *size = [x, y, z],
    }
    for size in size {
        *size *= values.fit_scale;
    }
    center
}

/// The mass of a shape and its moments of inertia about its own axes.
fn mass(kind: ShapeKind, mesh: Option<&Extent>, values: &Values) -> (f64, Vec3<f64>) {
    let is_shell = values.is_shell;
    let amount = mesh.map_or_else(|| amount(kind, is_shell), |mesh| mesh.amount);
    let mass = match values.mass {
        Some(mass) if mass == 0.0 || amount <= LEAST => 0.0,
        Some(mass) => mass,
        None => values.density * amount,
    };
    if mass == 0.0 {
        return (0.0, Vec3::ZERO);
    }
    let principal = match mesh {
        Some(mesh) => box_moments(mass, mesh.half_lengths),
        None if is_shell => shell_moments(kind, mass),
        None => solid_moments(kind, mass),
    };
    (mass, principal)
}

/// The volume of a shape, or its area if its mass is all on the surface.
fn amount(kind: ShapeKind, is_shell: bool) -> f64 {
    match kind {
        ShapeKind::Plane { .. } | ShapeKind::Mesh { .. } | ShapeKind::HeightField { .. } => 0.0,
        ShapeKind::Sphere { radius: r } if is_shell => 4.0 * PI * r * r,
        ShapeKind::Sphere { radius: r } => 4.0 * PI * r * r * r / 3.0,
        ShapeKind::Capsule { radius: r, half_length: h } if is_shell => {
            4.0 * PI * r * r + 4.0 * PI * r * h
        }
        ShapeKind::Capsule { radius: r, half_length: h } => {
            PI * (2.0 * r * r * h + 4.0 * r * r * r / 3.0)
        }
        ShapeKind::Cylinder { radius: r, half_length: h } if is_shell => {
            2.0 * PI * r * r + 4.0 * PI * r * h
        }
        ShapeKind::Cylinder { radius: r, half_length: h } => 2.0 * PI * r * r * h,
        ShapeKind::Ellipsoid { semi_axes: Vec3 { x, y, z } } if is_shell => {
            // The approximation of Thomsen, up to 1.2 % away from the area.
            let p = 1.6075;
            let sum = (x * y).powf(p) + (y * z).powf(p) + (z * x).powf(p);
            4.0 * PI * (sum / 3.0).powf(1.0 / p)
        }
        ShapeKind::Ellipsoid { semi_axes: Vec3 { x, y, z } } => 4.0 * PI * x * y * z / 3.0,
        ShapeKind::Box { half_lengths: Vec3 { x, y, z } } if is_shell => {
            8.0 * (x * y + y * z + z * x)
        }
        ShapeKind::Box { half_lengths: Vec3 { x, y, z } } => 8.0 * x * y * z,
    }
}

fn box_moments(mass: f64, half_lengths: Vec3<f64>) -> Vec3<f64> {
    let Vec3 { x, y, z } = half_lengths.component_mul(half_lengths);
    Vec3::new(y + z, x + z, x + y) * (mass / 3.0)
}

fn ellipsoid_moments(mass: f64, semi_axes: Vec3<f64>) -> Vec3<f64> {
    let Vec3 { x, y, z } = semi_axes.component_mul(semi_axes);
    Vec3::new(y + z, x + z, x + y) * (mass / 5.0)
}

fn solid_moments(kind: ShapeKind, mass: f64) -> Vec3<f64> {
    match kind {
        ShapeKind::Plane { .. } | ShapeKind::Mesh { .. } | ShapeKind::HeightField { .. } => {
            Vec3::ZERO
        }
        ShapeKind::Sphere { radius: r } => Vec3::splat(2.0 * mass * r * r / 5.0),
        ShapeKind::Capsule { radius: r, half_length: h } => {
            let length = 2.0 * h;
            let ends = mass * 4.0 * r / (4.0 * r + 3.0 * length);
            let middle = mass - ends;
            let ends_along = 2.0 * ends * r * r / 5.0;
            let along = middle * r * r / 2.0 + ends_along;
            let across = middle * (3.0 * r * r + length * length) / 12.0
                + ends_along
                + ends * length * (3.0 * r + 2.0 * length) / 8.0;
            Vec3::new(across, across, along)
        }
        ShapeKind::Cylinder { radius: r, half_length: h } => {
            let across = mass * (3.0 * r * r + 4.0 * h * h) / 12.0;
            Vec3::new(across, across, mass * r * r / 2.0)
        }
        ShapeKind::Ellipsoid { semi_axes } => ellipsoid_moments(mass, semi_axes),
        ShapeKind::Box { half_lengths } => box_moments(mass, half_lengths),
    }
}

/// The moments of a shape whose mass is all on its surface.
fn shell_moments(kind: ShapeKind, mass: f64) -> Vec3<f64> {
    match kind {
        ShapeKind::Plane { .. } | ShapeKind::Mesh { .. } | ShapeKind::HeightField { .. } => {
            Vec3::ZERO
        }
        ShapeKind::Sphere { radius: r } => Vec3::splat(2.0 * mass * r * r / 3.0),
        ShapeKind::Capsule { radius: r, half_length: h } => {
            let ends = mass * r / (r + h);
            let middle = mass - ends;
            // The centre of a half sphere without inside is at half its radius.
            let offset = r / 2.0;
            let far = h + offset;
            let ends_along = 2.0 * ends * r * r / 3.0;
            let across = middle * (6.0 * r * r + 4.0 * h * h) / 12.0
                + ends_along
                + ends * (far * far - offset * offset);
            Vec3::new(across, across, middle * r * r + ends_along)
        }
        ShapeKind::Cylinder { radius: r, half_length: h } => {
            let disk = mass * r / (2.0 * r + 4.0 * h);
            let side = mass - 2.0 * disk;
            let across = side * (6.0 * r * r + 4.0 * h * h) / 12.0
                + 2.0 * (disk * r * r / 4.0 + disk * h * h);
            Vec3::new(across, across, side * r * r + disk * r * r)
        }
        ShapeKind::Ellipsoid { semi_axes } => {
            // The difference between two solid ones, one of them a little larger.
            let larger = semi_axes + Vec3::splat(1e-6);
            let volume = |Vec3 { x, y, z }: Vec3<f64>| 4.0 * PI * x * y * z / 3.0;
            let (inner, outer) = (volume(semi_axes), volume(larger));
            let density = mass / (outer - inner);
            ellipsoid_moments(outer * density, larger)
                - ellipsoid_moments(inner * density, semi_axes)
        }
        ShapeKind::Box { half_lengths: Vec3 { x, y, z } } => {
            let area = x * y + y * z + z * x;
            // The mass of one of the two sides across each axis.
            let [mx, my, mz] = [y * z, z * x, x * y].map(|side| mass * side / (2.0 * area));
            let (xx, yy, zz) = (x * x, y * y, z * z);
            Vec3::new(
                2.0 * (mz * (zz + yy / 3.0) + my * (yy + zz / 3.0) + mx * (yy + zz) / 3.0),
                2.0 * (mz * (zz + xx / 3.0) + mx * (xx + zz / 3.0) + my * (xx + zz) / 3.0),
                2.0 * (mx * (xx + yy / 3.0) + my * (yy + xx / 3.0) + mz * (xx + yy) / 3.0),
            )
        }
    }
}

/// The shape as the ellipsoid fluid model of MuJoCo sees it.
pub(super) fn ellipsoid(solid: &Solid<'_>, assets: &Assets) -> Option<EllipsoidSpec> {
    let coefficients = solid.fluid?;
    let semi_axes = match solid.shape.kind {
        // It cannot move, so no force on it matters.
        ShapeKind::Plane { .. } | ShapeKind::HeightField { .. } => return None,
        ShapeKind::Sphere { radius } => Vec3::splat(radius),
        ShapeKind::Capsule { radius, half_length } => {
            Vec3::new(radius, radius, half_length + radius)
        }
        ShapeKind::Cylinder { radius, half_length } => Vec3::new(radius, radius, half_length),
        ShapeKind::Ellipsoid { semi_axes: size } | ShapeKind::Box { half_lengths: size } => size,
        ShapeKind::Mesh { mesh } => {
            let Extent { lower, upper, .. } = assets.extents.get(mesh)?.as_ref()?;
            let farthest = |a: f64, b: f64| a.abs().max(b.abs());
            Vec3::new(
                farthest(lower.x, upper.x),
                farthest(lower.y, upper.y),
                farthest(lower.z, upper.z),
            )
        }
    };
    let Shape { position, attitude, .. } = solid.shape;
    Some(EllipsoidSpec { position, attitude, semi_axes, coefficients })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Moments of shells, compared with the exact difference of two solids.
    #[test]
    fn shells_are_thin_solids() {
        let step = 1e-5;
        let shapes: [fn(f64) -> ShapeKind; 4] = [
            |s| ShapeKind::Sphere { radius: 0.3 + s },
            |s| ShapeKind::Cylinder { radius: 0.3 + s, half_length: 0.5 + s },
            |s| ShapeKind::Capsule { radius: 0.3 + s, half_length: 0.5 },
            |s| ShapeKind::Box { half_lengths: Vec3::new(0.3, 0.4, 0.5) + Vec3::splat(s) },
        ];
        for shape in shapes {
            let (inner, outer) = (amount(shape(0.0), false), amount(shape(step), false));
            let mass = outer - inner;
            let difference = solid_moments(shape(step), outer) - solid_moments(shape(0.0), inner);
            let shell = shell_moments(shape(0.0), mass);
            assert!((shell - difference).norm() < 1e-3 * shell.norm(), "{:?}", shape(0.0));
            let area = amount(shape(0.0), true);
            assert!((area * step - mass).abs() < 1e-3 * mass);
        }
    }
}
