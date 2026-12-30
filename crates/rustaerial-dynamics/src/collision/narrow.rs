//! The exact points at which two shapes touch.

use rustaerial_math::{Frame, Real};
use rustaerial_model::{Form, Model};

use super::convex::{self, Core};
use super::{Placed, Points, boxes, faces, height_field, plane, round};

/// Adds the points at which two shapes touch, up to [`Points::reach`] apart. The form of
/// `first` never comes after that of `second` in [`Form`]. Pairs that can never touch are
/// not in the model.
///
/// `model` has the vertices of meshes and the heights of terrain.
pub(super) fn collide<T: Real>(
    model: &Model<T>,
    first: &Placed<'_, T>,
    second: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    // Far away from the origin of the world, numbers have fewer digits for small things.
    // So everything is relative to the second shape.
    let origin = second.pose.position;
    points.set_origin(origin);
    let near = |placed: &Placed<'_, T>| Frame {
        position: placed.pose.position - origin,
        rotation: placed.pose.rotation,
    };
    let first = &Placed { shape: first.shape, pose: near(first) };
    let second = &Placed { shape: second.shape, pose: near(second) };

    match (first.shape.form, second.shape.form) {
        (Form::Plane, Form::Sphere) => plane::plane_and_sphere(first, second, points),
        (Form::Plane, Form::Capsule) => plane::plane_and_capsule(first, second, points),
        (Form::Plane, Form::Ellipsoid) => {
            plane::plane_and_ellipsoid(model, first, second, points);
        }
        (Form::Plane, Form::Cylinder) => plane::plane_and_cylinder(first, second, points),
        (Form::Plane, Form::Box) => plane::plane_and_box(first, second, points),
        (Form::Plane, Form::Mesh) => plane::plane_and_mesh(model, first, second, points),
        // There are no such pairs.
        (Form::Plane, _) | (_, Form::Plane | Form::HeightField) => {}
        (Form::HeightField, _) => height_field::collide(model, first, second, points),
        (Form::Sphere, Form::Sphere) => round::sphere_and_sphere(first, second, points),
        (Form::Sphere, Form::Capsule) => round::sphere_and_capsule(first, second, points),
        (Form::Sphere, Form::Cylinder) => round::sphere_and_cylinder(first, second, points),
        (Form::Sphere, Form::Box) => boxes::sphere_and_box(first, second, points),
        (Form::Capsule, Form::Capsule) => round::capsule_and_capsule(first, second, points),
        (Form::Capsule, Form::Box) => boxes::capsule_and_box(first, second, points),
        (Form::Box, Form::Box) => boxes::box_and_box(first, second, points),
        _ => convex_pair(model, first, second, points),
    }
}

fn convex_pair<T: Real>(
    model: &Model<T>,
    first: &Placed<'_, T>,
    second: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let several = model.options().constraints.several_contacts;
    let reach = points.reach();
    let (first, second) = (Core::new(model, first), Core::new(model, second));
    let Some(touch) = convex::touch(model, &first, &second, reach, &mut points.search) else {
        return;
    };
    faces::spread(&first, &second, &touch, reach, several, &mut points.faces);
    for index in 0..points.faces.found.len() {
        points.push(points.faces.found[index]);
    }
}
