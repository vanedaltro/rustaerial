use std::fs;

use rustaerial_format::{Loader, Memory, load_file};
use rustaerial_model::scene::ShapeKind;
use serde_json::Value;

use crate::compare;

const MODELS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/models");
const INERTIAL: &str = r#"<inertial><mass value="1"/>
    <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>"#;

/// A tetrahedron.
const MESH: &str = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";

/// Other formats are told apart by the first element.
#[test]
fn other_formats_are_refused_with_the_reason() {
    let error = Loader::new().with_files(&Memory::new()).load_text("<sdf/>", "a");
    let error = error.unwrap_err().to_string();
    assert!(error.contains("or with <fdm_config> in JSBSim"), "{error}");
}

#[test]
fn robots_are_those_of_mujoco() {
    compare::folder("urdf");
}

/// With its usual settings, MuJoCo has fewer bodies than we do.
#[test]
fn links_that_mujoco_joins_change_neither_joints_nor_mass() {
    let loaded = load_file(format!("{MODELS}/joined/vehicle.urdf")).unwrap();
    let stored = fs::read_to_string(format!("{MODELS}/joined/compiled.json")).unwrap();
    let stored: Value = serde_json::from_str(&stored).unwrap();
    let theirs = &stored["vehicle.urdf"];
    let numbers = |name: &str| -> Vec<f64> {
        theirs[name].as_array().unwrap().iter().map(|value| value.as_f64().unwrap()).collect()
    };
    let model = &loaded.model;
    let joints: Vec<_> = (0..model.joints().len()).map(|joint| model.joint_name(joint)).collect();
    assert_eq!(theirs["joint_names"], serde_json::json!(joints));
    assert_eq!(numbers("body_mass").len(), 3);
    assert_eq!(model.bodies().len(), 6);

    // It ignores the mass of what cannot move.
    let moving = |name: &str| model.bodies()[model.body_named(name).unwrap()].mass.mass;
    let ours = [moving("vehicle") + moving("payload"), moving("gimbal")];
    for (ours, theirs) in ours.iter().zip(&numbers("body_mass")[1..]) {
        assert!((ours - theirs).abs() < 1e-12, "{ours} {theirs}");
    }
    // The start holds the pose of the vehicle in the world. Its size is about 5
    // and it takes a few dozen operations.
    let start = numbers("qpos0");
    assert_eq!(start.len(), model.reference_positions().len());
    for (ours, theirs) in model.reference_positions().iter().zip(&start) {
        assert!((ours - theirs).abs() < 1e-13, "{ours} {theirs}");
    }
}

fn with_shape(kind: &str, shape: &str) -> String {
    format!(
        "<robot><link name='a'>{INERTIAL}<{kind}><geometry>{shape}</geometry></{kind}></link></robot>"
    )
}

/// The path that each way to write a file leads to.
#[test]
fn meshes_are_found_in_packages() {
    let files = Memory::new()
        .with("/ros/arm/meshes/a.obj", MESH)
        .with("/ros/hand/meshes/b.obj", MESH)
        .with("/ros/arm/urdf/c.obj", MESH)
        .with("C:/ros/d.obj", MESH);
    let load = |kind: &str, file: &str| {
        let text = with_shape(kind, &format!("<mesh filename='{file}' scale='2 2 2'/>"));
        Loader::new().with_files(&files).load_text(&text, "/ros/arm/urdf/arm.urdf")
    };
    for file in [
        "package://arm/meshes/a.obj",
        "package://hand/meshes/b.obj",
        "model://arm/meshes/a.obj",
        "../meshes/a.obj",
        "c.obj",
        "file:///ros/hand/meshes/b.obj",
        "file:///C:/ros/d.obj",
    ] {
        let loaded = load("visual", file).unwrap();
        assert!(loaded.warnings.is_empty(), "{file}: {}", loaded.warnings);
        assert_eq!(loaded.scene.shapes[0].kind, ShapeKind::Mesh { mesh: 0 }, "{file}");
    }
    // The folder of the package has another name.
    let loaded = load("visual", "package://robot_arm/meshes/a.obj").unwrap();
    assert_eq!(
        loaded.warnings.to_string(),
        "/ros/arm/urdf/arm.urdf:2:98: warning: <mesh>: there is no folder 'robot_arm' around the \
         model, so '../meshes/a.obj' is used"
    );
    assert_eq!(loaded.scene.shapes.len(), 1);

    // A picture is not needed, but a shape to collide with is.
    for (file, problem) in [
        ("package://arm/meshes/x.obj", "is not in the 5 folders above the model"),
        ("x.obj", "cannot be found"),
        ("c.dae", "is not in the format"),
    ] {
        let loaded = load("visual", file).unwrap();
        assert!(loaded.warnings.to_string().contains(problem), "{}", loaded.warnings);
        assert_eq!(loaded.scene.shapes, []);
        assert!(load("collision", file).is_err(), "{file}");
    }
}

/// The settings that MuJoCo reads in a URDF file.
#[test]
fn the_compiler_settings_say_where_meshes_are() {
    let files = Memory::new().with("m/parts/a.obj", MESH);
    for (settings, file) in [
        ("meshdir='parts'", "a.obj"),
        ("meshdir='parts' strippath='true'", "package://x/y/a.obj"),
        ("assetdir='parts' angle='radian'", "./a.obj"),
    ] {
        let text = with_shape("collision", &format!("<mesh filename='{file}'/>"));
        let extension = format!("<robot><mujoco><compiler {settings}/></mujoco>");
        let text = text.replace("<robot>", &extension);
        let loaded = Loader::new().with_files(&files).load_text(&text, "m/a.urdf").unwrap();
        assert_eq!(loaded.scene.meshes.len(), 1, "{settings}");
    }
}

#[test]
fn colours_come_from_the_visual_shapes() {
    let ball = "<geometry><sphere radius='1'/></geometry>";
    let text = format!(
        "<robot><link name='a'>{INERTIAL}<collision>{ball}</collision>
         <visual><material name='red'/>{ball}</visual><collision>{ball}</collision>
         <visual><material name='x'><color rgba='0 1 0 1'/></material>{ball}</visual></link>
         <material name='red'><color rgba='1 0 0 1'/></material></robot>"
    );
    let loaded = Loader::new().strict().load_text(&text, "").unwrap();
    let colors: Vec<_> = loaded.scene.shapes.iter().map(|shape| shape.color).collect();
    let (gray, red) = ([0.5, 0.5, 0.5, 1.0], [1.0, 0.0, 0.0, 1.0]);
    assert_eq!(colors, [gray, red, red, [0.0, 1.0, 0.0, 1.0]]);
}
