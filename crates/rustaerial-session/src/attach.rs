//! Taking a load where it is, and letting it go.

use rustaerial::State;
use rustaerial::dynamics::{Workspace, attach};
use rustaerial::model::Quantity;

use crate::{Change, Data, Session, SessionError};

impl Session {
    /// Lets an equality of two bodies, such as `equality/gripper`, hold them from now on as they
    /// are at this moment, in one copy or in all that have not failed. Nothing jumps, and the
    /// momentum of both bodies together stays.
    ///
    /// The forces act at the first place of the equality, for example between the fingers. It does
    /// not look at how far the other body is from there. [`contacts`](Self::contacts) tells
    /// whether they touch; a load that is far away swings before it comes to rest.
    ///
    /// It is the same as a [change](Self::change) of `held_position`, `held_attitude` and `active`
    /// of the equality. So before the first step it belongs to the start, and later it lasts
    /// until the reset.
    ///
    /// # Errors
    ///
    /// When there is no such equality or copy, when the equality holds joints or tendons, when
    /// the copy has failed, and as for [`change`](Self::change). Nothing is changed then.
    pub fn attach(&mut self, equality: &str, copy: Option<usize>) -> Result<(), SessionError> {
        let number = self.equality_number(equality)?;
        let copies = match copy {
            Some(copy) => {
                self.check_copy(copy)?;
                copy..copy + 1
            }
            None => 0..self.info().copies,
        };
        let model = self.simulation.model();
        let mut state = State::new(model);
        let mut workspace = Workspace::new(model);
        let mut changes = Vec::new();
        for own in copies {
            let has_failed = self.simulation.failures().any(|failure| failure.copy == own);
            if has_failed && copy.is_none() {
                continue;
            }
            let problem = |error: rustaerial::model::StateError| {
                SessionError::value(equality, error.to_string())
            };
            self.simulation.states().load(own, &mut state).map_err(problem)?;
            attach(model, &mut state, &mut workspace, number).map_err(problem)?;
            let place = state.held_places[number];
            for (name, to) in [
                ("held_position", Data::Vector(place.position.to_array().to_vec())),
                ("held_attitude", Data::Vector(place.attitude.to_array().to_vec())),
                ("active", Data::Flag(true)),
            ] {
                changes.push(Change { path: format!("{equality}/{name}"), to, copy: Some(own) });
            }
        }
        self.change(&changes)
    }

    /// Lets go of what an equality, such as `equality/gripper`, holds, in one copy or in all.
    /// Both bodies keep their velocities.
    ///
    /// # Errors
    ///
    /// When there is no such equality or copy, and as for [`change`](Self::change). Nothing is
    /// changed then.
    pub fn release(&mut self, equality: &str, copy: Option<usize>) -> Result<(), SessionError> {
        self.equality_number(equality)?;
        self.change(&[Change { path: format!("{equality}/active"), to: Data::Flag(false), copy }])
    }

    /// The number of the equality whose values begin with this path.
    fn equality_number(&self, equality: &str) -> Result<usize, SessionError> {
        let path = format!("{equality}/active");
        let slots = self.values.slots(self.values.find(&path)?);
        let slots = slots.filter(|slots| slots.quantity == Quantity::Equalities);
        let unknown = || SessionError::value(equality, "it is not an equality".to_owned());
        slots.map(|slots| slots.first).ok_or_else(unknown)
    }
}
