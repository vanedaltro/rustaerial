//! Holding bodies together where they are at this moment.

use rustaerial_math::{Quat, Real};
use rustaerial_model::{EqualityKind, HeldPlace, Model, State, StateError};

use crate::{Workspace, motion};

/// Lets an equality of places hold its two bodies as they are now. It moves its second place in
/// this state to where the first one is, so no force pulls them anywhere: from the next step
/// on they only stop moving against each other, and what one gains in momentum the other one
/// loses. To release them, set [`State::equalities`] to false.
///
/// The forces act at the first place, so that should be where the gripper is. How far the other
/// body is from it does not matter here, so look first whether they touch: an equality is a bit
/// soft, and at the end of a long lever a load swings before it comes to rest.
///
/// Allocates nothing, unless `workspace` was made for a model of another size.
///
/// # Errors
///
/// When there is no such equality, when it makes no places equal, when the state is of another
/// model, and when it is not finite. Nothing is changed then.
pub fn attach<T: Real>(
    model: &Model<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
    equality: usize,
) -> Result<(), StateError> {
    let equalities = model.equalities().len();
    let no_such = StateError::NoSuchEquality { equality, equalities };
    let kind = &model.equalities().get(equality).ok_or(no_such)?.kind;
    let (EqualityKind::Connect([first, second])
    | EqualityKind::Weld { places: [first, second], .. }) = kind
    else {
        return Err(StateError::HoldsNoPlaces { equality });
    };
    motion(model, state, workspace)?;
    if let Some(quantity) = state.not_finite() {
        return Err(StateError::NotFinite { quantity });
    }
    let [from, to] = [first.body, second.body].map(|body| workspace.bodies()[body].pose);
    // The difference of the positions first: far from the origin, the rest would be rounded.
    let back = to.rotation.transpose();
    let apart = from.position - to.position + from.rotation * first.frame.position;
    state.held_places[equality] = HeldPlace {
        position: back * apart,
        attitude: Quat::from_matrix(back * from.rotation * first.frame.rotation).normalized(),
    };
    state.equalities[equality] = true;
    Ok(())
}
