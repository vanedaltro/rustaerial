//! Loads the example quadrotor, lets its motors carry its weight, and prints the
//! height for five seconds.
//!
//! ```sh
//! cargo run -p rustaerial-format --example hover
//! ```

use std::error::Error;
use std::sync::Arc;

use rustaerial_model::State;
use rustaerial_sim::Simulation;

fn main() -> Result<(), Box<dyn Error>> {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
    let loaded = rustaerial_format::load_file(path)?;
    // The rotors, the battery and the sensors have no effect yet.
    eprintln!("{}", loaded.warnings);

    let model = Arc::new(loaded.model);
    let mass: f64 = model.bodies().iter().map(|body| body.mass.mass).sum();
    // The control value of each motor is its thrust in newtons.
    let motors = f64::from(u32::try_from(model.actuators().len())?);
    let thrust = -mass * model.options().gravity.z / motors;
    println!("thrust {thrust:.6} N");

    let mut state = State::new(&model);
    state.controls.fill(thrust);
    let mut simulation = Simulation::new(Arc::clone(&model), 1)?;
    simulation.states_mut().store(0, &state)?;
    for _ in 0..=5 {
        simulation.states().load(0, &mut state)?;
        println!("{:.3} s: height {:.12} m", state.time, state.positions[2]);
        simulation.step(500)?;
    }
    Ok(())
}
