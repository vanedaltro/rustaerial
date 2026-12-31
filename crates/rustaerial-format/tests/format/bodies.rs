use rustaerial_format::{Loader, Memory};

use crate::compare;

#[test]
fn bodies_joints_and_frames_are_those_of_mujoco() {
    compare::folder("basics");
}

#[test]
fn shapes_and_their_mass_are_those_of_mujoco() {
    compare::folder("shapes");
}

#[test]
fn meshes_are_those_of_mujoco() {
    compare::folder("meshes");
}

#[test]
fn copies_and_attached_models_are_those_of_mujoco() {
    compare::folder("copies");
}

#[test]
fn settings_change_mass_as_in_mujoco() {
    compare::folder("settings");
}

#[test]
fn cameras_and_lights_are_those_of_mujoco() {
    compare::folder("views");
}

#[test]
fn textures_and_materials_are_those_of_mujoco() {
    compare::folder("textures");
}

/// The example of the format, whose bodies do not need its shapes.
#[test]
fn the_example_loads() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
    let loaded = rustaerial_format::load_file(path).unwrap();
    assert_eq!(loaded.model.body_named("chassis"), Some(1));
    assert_eq!(loaded.scene.sites.len(), 5);
    assert!(Loader::new().strict().load_file(path).is_ok());
}

/// The model can be built again with changes, and for other numbers.
#[test]
fn the_builder_gives_the_same_model() {
    let text = "<mujoco><option timestep='0.01'/><worldbody><body name='a'><freejoint/>\
                <inertial pos='0 0 0' mass='2' diaginertia='1 1 1'/></body></worldbody></mujoco>";
    let mut loaded = Loader::new().with_files(&Memory::new()).load_text(text, "").unwrap();
    assert_eq!(loaded.builder.build::<f64>().as_ref(), Ok(&loaded.model));
    loaded.builder.options.timestep = 0.5;
    assert_eq!(loaded.builder.build::<f32>().unwrap().options().timestep, 0.5);
}
