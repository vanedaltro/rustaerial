//! How results call the parts of a model.

use rustaerial_model::Model;
use rustaerial_model::aircraft::AircraftSpec;

/// How results call a joint.
pub(crate) fn name_of_joint(model: &Model<f64>, joint: usize) -> String {
    match model.joint_name(joint) {
        "" => format!("joint {joint}"),
        name => format!("joint {name}"),
    }
}

/// How results call a number of an aircraft. `specs` are the descriptions of the aircraft in the
/// order of the model. It can be empty.
pub(crate) fn name_of_number(model: &Model<f64>, specs: &[AircraftSpec], place: usize) -> String {
    let mut aircraft = model.aircraft().iter().enumerate();
    let Some((number, aircraft)) = aircraft.find(|(_, own)| own.numbers.contains(&place)) else {
        return format!("number {place}");
    };
    let stored = place.checked_sub(aircraft.stored).filter(|at| *at < aircraft.stored_count);
    let named = stored.and_then(|at| specs.get(number)?.properties.stored().get(at));
    match named {
        Some(stored) => stored.name.clone(),
        None => format!("number {} of aircraft {number}", place - aircraft.numbers.start),
    }
}
