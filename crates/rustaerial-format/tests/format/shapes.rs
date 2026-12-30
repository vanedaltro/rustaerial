//! Shapes, meshes, cameras and lights.

use rustaerial_format::Loaded;
use rustaerial_math::Vec3;
use rustaerial_model::scene::{Aim, LightKind, ShapeKind};

use crate::compare::{Expected, number};

/// Compares what the scene has, apart from sites and joints.
pub fn compare(loaded: &Loaded, expected: &mut Expected<'_>) {
    shapes(loaded, expected);
    sites(loaded, expected);
    meshes(loaded, expected);
    cameras(loaded, expected);
    lights(loaded, expected);
    let guided = |body: usize| loaded.scene.guided_bodies.iter().position(|other| *other == body);
    let bodies = 0..loaded.model.bodies().len();
    expected.same("body_mocapid", bodies.map(|body| guided(body).map_or(-1.0, number)));
}

/// The number that MuJoCo has for a kind of shape, and its three sizes.
fn kind(kind: ShapeKind, loaded: &Loaded) -> (f64, [f64; 3]) {
    match kind {
        ShapeKind::Plane { shown: [x, y] } => (0.0, [x, y, 0.0]),
        ShapeKind::Sphere { radius } => (2.0, [radius, 0.0, 0.0]),
        ShapeKind::Capsule { radius, half_length } => (3.0, [radius, half_length, 0.0]),
        ShapeKind::Ellipsoid { semi_axes } => (4.0, semi_axes.to_array()),
        ShapeKind::Cylinder { radius, half_length } => (5.0, [radius, half_length, 0.0]),
        ShapeKind::Box { half_lengths } => (6.0, half_lengths.to_array()),
        ShapeKind::HeightField { field } => {
            // MuJoCo keeps a box with about the same size.
            let grid = &loaded.scene.height_fields[field].grid;
            let highest = grid.heights.iter().copied().fold(0.0, f64::max);
            let [x, y] = grid.half_lengths;
            (1.0, [x, y, 0.25 * highest + 0.5 * grid.depth])
        }
        ShapeKind::Mesh { mesh } => {
            let vertices = &loaded.scene.meshes[mesh].vertices;
            let farthest = vertices.iter().fold([0.0f64; 3], |most, vertex| {
                let vertex = vertex.to_array();
                std::array::from_fn(|axis| most[axis].max(f64::from(vertex[axis]).abs()))
            });
            (7.0, farthest)
        }
    }
}

/// The sizes of MuJoCo without those that have no meaning for the shape, and
/// ours. Those of a mesh are compared with its vertices, which have 32 bits.
fn sizes(
    array: &str,
    kinds: impl Iterator<Item = ShapeKind>,
    loaded: &Loaded,
    expected: &mut Expected<'_>,
) {
    let mut theirs = expected.vectors(array).into_iter().map(Vec3::to_array).collect::<Vec<_>>();
    let mut ours = Vec::new();
    for (index, shape) in kinds.enumerate() {
        let mut size = kind(shape, loaded).1;
        if let Some(theirs) = theirs.get_mut(index) {
            match shape {
                ShapeKind::Sphere { .. } => (theirs[1], theirs[2]) = (0.0, 0.0),
                ShapeKind::Plane { .. }
                | ShapeKind::Capsule { .. }
                | ShapeKind::Cylinder { .. } => {
                    theirs[2] = 0.0;
                }
                ShapeKind::Mesh { .. } if array == "geom_size" => {
                    for (ours, theirs) in size.iter_mut().zip(theirs) {
                        if (*ours - *theirs).abs() < 1e-6 * theirs.max(1.0) {
                            *ours = *theirs;
                        }
                    }
                }
                // Not calculated for sites.
                ShapeKind::Mesh { .. } => (size, *theirs) = ([0.0; 3], [0.0; 3]),
                _ => {}
            }
        }
        ours.push(size);
    }
    expected.close(array, theirs.as_flattened(), ours.as_flattened());
}

fn shapes(loaded: &Loaded, expected: &mut Expected<'_>) {
    let shapes = &loaded.scene.shapes;
    let kinds = || shapes.iter().map(|shape| shape.kind);
    expected.names("geom", shapes.iter().map(|shape| shape.name.as_str()));
    expected.same("geom_type", kinds().map(|shape| kind(shape, loaded).0));
    expected.same("geom_bodyid", shapes.iter().map(|shape| number(shape.body)));
    expected.same("geom_pos", shapes.iter().flat_map(|shape| shape.position.to_array()));
    expected.attitudes("geom_quat", shapes.iter().map(|shape| shape.attitude));
    sizes("geom_size", kinds(), loaded, expected);
    let or_none = |index: Option<usize>| index.map_or(-1.0, number);
    let materials = &loaded.scene.materials;
    expected.same("geom_matid", shapes.iter().map(|shape| or_none(shape.material)));
    // MuJoCo keeps the colour of the shape, and shows that of the material if the
    // shape has the usual one.
    let mut colors = expected.numbers("geom_rgba");
    for (color, shape) in colors.chunks_mut(4).zip(shapes) {
        if let Some(material) = shape.material
            && *color == [0.5, 0.5, 0.5, 1.0]
        {
            color.copy_from_slice(&short(materials[material].color));
        }
    }
    let ours: Vec<_> = shapes.iter().flat_map(|shape| short(shape.color)).collect();
    expected.close("geom_rgba", &colors, &ours);
    expected.same("geom_group", shapes.iter().map(|shape| f64::from(shape.group)));
    let bits = |bits: u32| f64::from(bits.cast_signed());
    expected.same("geom_contype", shapes.iter().map(|shape| bits(shape.collision_type)));
    expected.same("geom_conaffinity", shapes.iter().map(|shape| bits(shape.collision_affinity)));

    // MuJoCo also names the mesh that another shape was fitted to.
    let mut meshes = expected.numbers("geom_dataid");
    let mut ours = Vec::new();
    for (mesh, shape) in meshes.iter_mut().zip(shapes) {
        if let ShapeKind::Mesh { mesh } = shape.kind {
            ours.push(number(mesh));
        } else {
            *mesh = -1.0;
            ours.push(-1.0);
        }
    }
    expected.close("geom_dataid", &meshes, &ours);

    fluid(loaded, expected);
}

/// The ellipsoids of the fluid model, in the order of the shapes that have one.
fn fluid(loaded: &Loaded, expected: &mut Expected<'_>) {
    let numbers = expected.numbers("geom_fluid");
    let rows = numbers.chunks(12).filter(|row| row[0] > 0.0);
    let expected_ones: Vec<f64> = rows.flat_map(|row| row[1..6].to_vec()).collect();
    let ellipsoids = loaded.builder.build::<f64>().unwrap();
    let ours = ellipsoids.ellipsoids().iter().flat_map(|ellipsoid| {
        let c = ellipsoid.coefficients;
        [c.blunt_drag, c.slender_drag, c.angular_drag, c.kutta_lift, c.magnus_lift]
    });
    expected.close("geom_fluid", &expected_ones, &ours.collect::<Vec<_>>());

    // The function `mju_geomSemiAxes` says which ellipsoid stands for a shape.
    let (kinds, sizes) = (expected.numbers("geom_type"), expected.vectors("geom_size"));
    let all = numbers.chunks(12).zip(kinds.iter().zip(sizes)).filter(|(row, _)| row[0] > 0.0);
    let axes = all.flat_map(|(_, (kind, Vec3 { x, y, z }))| match kind {
        2.0 => [x, x, x],
        3.0 => [x, x, y + x],
        5.0 => [x, x, y],
        _ => [x, y, z],
    });
    let axes: Vec<_> = axes.collect();
    let ours = ellipsoids.ellipsoids().iter().flat_map(|e| e.semi_axes.to_array());
    expected.close("semi-axes", &axes, &ours.collect::<Vec<_>>());
}

/// MuJoCo keeps colours and vertices with 32 bits.
#[allow(clippy::cast_possible_truncation, reason = "that is the purpose")]
fn short(color: [f64; 4]) -> [f64; 4] {
    color.map(|value| f64::from(value as f32))
}

fn sites(loaded: &Loaded, expected: &mut Expected<'_>) {
    let kinds = || loaded.scene.sites.iter().map(|site| site.kind);
    expected.same("site_type", kinds().map(|site| kind(site, loaded).0));
    sizes("site_size", kinds(), loaded, expected);
}

fn meshes(loaded: &Loaded, expected: &mut Expected<'_>) {
    let materials = &loaded.scene.materials;
    expected.names("material", materials.iter().map(|material| material.name.as_str()));
    expected.same("mat_rgba", materials.iter().flat_map(|material| short(material.color)));
    let meshes = &loaded.scene.meshes;
    expected.names("mesh", meshes.iter().map(|mesh| mesh.name.as_str()));
    expected.same("mesh_pos", meshes.iter().flat_map(|mesh| mesh.position.to_array()));
    expected.attitudes("mesh_quat", meshes.iter().map(|mesh| mesh.attitude));
    expected.same("mesh_vertnum", meshes.iter().map(|mesh| number(mesh.vertices.len())));
    expected.same("mesh_facenum", meshes.iter().map(|mesh| number(mesh.triangles.len())));
    // The faces of a hull come in no special order, and begin with any corner.
    let mut theirs = expected.vectors("mesh_face").into_iter();
    for mesh in meshes {
        let sorted = |mut faces: Vec<[f64; 3]>| {
            for face in &mut faces {
                while face[0] > face[1].min(face[2]) {
                    face.rotate_left(1);
                }
            }
            faces.sort_by(|a, b| a.partial_cmp(b).unwrap());
            faces
        };
        let count = mesh.triangles.len();
        let theirs = sorted(theirs.by_ref().take(count).map(Vec3::to_array).collect());
        let ours = sorted(mesh.triangles.iter().map(|face| face.map(f64::from)).collect());
        expected.close("mesh_face", theirs.as_flattened(), ours.as_flattened());
    }
    // The last of the 32 bits depends on the order of the last operations.
    let theirs = expected.numbers("mesh_vert");
    let ours = meshes.iter().flat_map(|mesh| &mesh.vertices).flat_map(|v| v.to_array());
    let near = |(ours, theirs): (f32, &f64)| {
        let ours = f64::from(ours);
        if (ours - theirs).abs() < 3e-7 * theirs.abs().max(1.0) { *theirs } else { ours }
    };
    let ours: Vec<_> = ours.zip(&theirs).map(near).collect();
    expected.close("mesh_vert", &theirs, &ours);
}

fn aims(kind: &str, aims: impl Iterator<Item = Aim> + Clone, expected: &mut Expected<'_>) {
    let split = |aim| match aim {
        Aim::Fixed => (0.0, -1.0),
        Aim::Track => (1.0, -1.0),
        Aim::TrackCenter => (2.0, -1.0),
        Aim::Body(body) => (3.0, number(body)),
        Aim::BodyCenter(body) => (4.0, number(body)),
    };
    // Without a target, or with one that has no effect.
    let modes = expected.numbers(&format!("{kind}_mode"));
    let mut targets = expected.numbers(&format!("{kind}_targetbodyid"));
    for (mode, target) in modes.iter().zip(&mut targets) {
        if *mode < 3.0 {
            *target = -1.0;
        }
    }
    let ours: Vec<_> = aims.map(split).collect();
    let (ours_modes, ours_targets): (Vec<_>, Vec<_>) = ours.into_iter().unzip();
    expected.close(&format!("{kind}_mode"), &modes, &ours_modes);
    expected.close(&format!("{kind}_targetbodyid"), &targets, &ours_targets);
}

fn cameras(loaded: &Loaded, expected: &mut Expected<'_>) {
    let cameras = &loaded.scene.cameras;
    expected.names("camera", cameras.iter().map(|camera| camera.name.as_str()));
    expected.same("cam_bodyid", cameras.iter().map(|camera| number(camera.body)));
    expected.same("cam_pos", cameras.iter().flat_map(|camera| camera.position.to_array()));
    expected.attitudes("cam_quat", cameras.iter().map(|camera| camera.attitude));
    // MuJoCo calculates it from the sensor with 32 bits. The last of them, 1.2e-7,
    // depends on the platform.
    let fovy: Vec<_> = cameras.iter().map(|camera| camera.field_of_view.to_degrees()).collect();
    let stored = expected.numbers("cam_fovy");
    expected.close_within(2e-7, "cam_fovy", &stored, &fovy);
    aims("cam", cameras.iter().map(|camera| camera.aim), expected);
}

fn lights(loaded: &Loaded, expected: &mut Expected<'_>) {
    let lights = &loaded.scene.lights;
    expected.names("light", lights.iter().map(|light| light.name.as_str()));
    expected.same("light_bodyid", lights.iter().map(|light| number(light.body)));
    expected.same("light_pos", lights.iter().flat_map(|light| light.position.to_array()));
    expected.same("light_dir", lights.iter().flat_map(|light| light.direction.to_array()));
    let kind = |kind| match kind {
        LightKind::Spot => 0.0,
        LightKind::Directional => 1.0,
        LightKind::Point => 2.0,
        LightKind::Image => 3.0,
    };
    expected.same("light_type", lights.iter().map(|light| kind(light.kind)));
    aims("light", lights.iter().map(|light| light.aim), expected);
}
