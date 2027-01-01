//! Loads models and compares them with what MuJoCo makes of the same files.

mod actuators;
mod aerial;
mod air;
mod air_fields;
mod air_turbulence;
mod bodies;
mod compare;
mod contact;
mod copies_and_files;
mod defaults;
mod equality;
mod forces;
#[path = "../fuzz/mod.rs"]
mod fuzz;
mod jsbsim;
mod memory;
mod messages;
mod mistakes;
mod robustness;
mod ropes;
mod rotors;
mod schema;
mod sensors;
mod servos;
mod shapes;
mod tendon;
mod ties;
mod urdf;
