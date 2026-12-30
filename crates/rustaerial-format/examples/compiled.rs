//! Prints what the reader makes of model files: a line of JSON for each, with the
//! names that MuJoCo gives to these arrays. `tests/data/public.py` compares them.

use rustaerial_format::{Loaded, load_file};
use rustaerial_model::JointKind;
use rustaerial_model::scene::ShapeKind;
use serde_json::{Value, json};

fn main() {
    for path in std::env::args().skip(1) {
        let line = match load_file(&path) {
            Ok(loaded) => arrays(&loaded),
            Err(error) => json!({ "error": error.to_string() }),
        };
        println!("{line}");
    }
}

fn arrays(loaded: &Loaded) -> Value {
    let Loaded { model, scene, .. } = loaded;
    let bodies = model.bodies();
    let joints = model.joints();
    let joint_kind = |kind| match kind {
        JointKind::Free => 0,
        JointKind::Ball => 1,
        JointKind::Slide => 2,
        JointKind::Hinge => 3,
    };
    let shape_kind = |kind| match kind {
        ShapeKind::Plane { .. } => 0,
        ShapeKind::HeightField { .. } => 1,
        ShapeKind::Sphere { .. } => 2,
        ShapeKind::Capsule { .. } => 3,
        ShapeKind::Ellipsoid { .. } => 4,
        ShapeKind::Cylinder { .. } => 5,
        ShapeKind::Box { .. } => 6,
        ShapeKind::Mesh { .. } => 7,
    };
    macro_rules! list {
        ($all:expr, $one:ident => $value:expr) => {
            $all.iter().map(|$one| $value).collect::<Vec<_>>()
        };
    }
    let (shapes, sites, meshes) = (&scene.shapes, &scene.sites, &scene.meshes);
    json!({
        "body_parentid": list!(bodies, body => body.parent),
        "body_mass": list!(bodies, body => body.mass.mass),
        "body_pos": list!(bodies, body => body.position.to_array()),
        "body_quat": list!(bodies, body => body.attitude.to_array()),
        "body_ipos": list!(bodies, body => body.mass.center.to_array()),
        "body_iquat": list!(bodies, body => body.mass.attitude.to_array()),
        "body_inertia": list!(bodies, body => body.mass.principal.to_array()),
        "jnt_type": list!(joints, joint => joint_kind(joint.kind)),
        "jnt_bodyid": list!(joints, joint => joint.body),
        "jnt_pos": list!(joints, joint => joint.anchor.to_array()),
        "jnt_axis": list!(joints, joint => joint.axis.to_array()),
        "geom_type": list!(shapes, shape => shape_kind(shape.kind)),
        "geom_bodyid": list!(shapes, shape => shape.body),
        "geom_pos": list!(shapes, shape => shape.position.to_array()),
        "geom_quat": list!(shapes, shape => shape.attitude.to_array()),
        "site_bodyid": list!(sites, site => site.body),
        "site_pos": list!(sites, site => site.position.to_array()),
        "site_quat": list!(sites, site => site.attitude.to_array()),
        "mesh_pos": list!(meshes, mesh => mesh.position.to_array()),
        "mesh_quat": list!(meshes, mesh => mesh.attitude.to_array()),
        "qpos0": model.reference_positions(),
    })
}
