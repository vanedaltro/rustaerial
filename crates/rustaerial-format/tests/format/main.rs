//! Loads models and compares them with what MuJoCo makes of the same files.

mod actuators;
mod aerial;
mod bodies;
mod compare;
mod contact;
mod copies_and_files;
mod defaults;
#[path = "../fuzz/mod.rs"]
mod fuzz;
mod jsbsim;
mod memory;
mod messages;
mod mistakes;
mod robustness;
mod rotors;
mod schema;
mod sensors;
mod shapes;
mod urdf;
