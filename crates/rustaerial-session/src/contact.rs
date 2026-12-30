//! What touches, and what the user must know about the limits of the engine.

use rustaerial::Model;
use rustaerial::dynamics::Contact;
use serde::Serialize;

use crate::names::segment;
use crate::{Session, SessionError};

/// A place where two shapes touch or are about to.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ContactInfo {
    /// The bodies, such as `body/world` and `body/chassis`.
    pub bodies: [String; 2],
    /// Their shapes that touch, such as `shape/floor`.
    pub shapes: [String; 2],
    /// The distance between the surfaces in m, below zero if they overlap.
    pub distance: f64,
    /// The middle between the two surfaces in m, in the world.
    pub position: [f64; 3],
    /// The direction from the first shape to the second, in the world.
    pub normal: [f64; 3],
    /// The force on the second body in N, in the world. The first body gets the opposite.
    /// Zero if contacts are only detected.
    pub force: [f64; 3],
}

/// The first two shapes of a copy that touched.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct TouchInfo {
    /// Their bodies, such as `body/world` and `body/chassis`.
    pub bodies: [String; 2],
    /// The shapes, such as `shape/floor`.
    pub shapes: [String; 2],
}

/// About how many copies a run has warned already.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Warned {
    left_out: usize,
    unsolved: usize,
}

/// The paths of a shape, and of its body.
fn paths(model: &Model<f64>, shape: usize) -> (String, String) {
    let body = model.shapes()[shape].body;
    let body = if body == 0 { "world".into() } else { segment(model.body_name(body), body) };
    (format!("shape/{}", segment(model.shape_name(shape), shape)), format!("body/{body}"))
}

impl TouchInfo {
    fn new(model: &Model<f64>, shapes: [usize; 2]) -> Self {
        let [(first, its_body), (second, other_body)] = shapes.map(|shape| paths(model, shape));
        Self { bodies: [its_body, other_body], shapes: [first, second] }
    }
}

impl Session {
    /// Where the shapes of a copy touch now, with the forces there. This calculates the
    /// forces of the present state once more, so it is not for every step of a run.
    ///
    /// # Errors
    ///
    /// When there is no such copy.
    pub fn contacts(&mut self, copy: usize) -> Result<Vec<ContactInfo>, SessionError> {
        self.check_copy(copy)?;
        let model = std::sync::Arc::clone(self.simulation.model());
        let contacts = self.simulation.contacts(copy);
        let contacts = contacts.map_err(|error| SessionError::Engine(error.to_string()))?;
        let describe = |contact: &Contact<f64>| {
            let TouchInfo { bodies, shapes } = TouchInfo::new(&model, contact.shapes);
            ContactInfo {
                bodies,
                shapes,
                distance: contact.distance,
                position: contact.position.to_array(),
                normal: contact.normal().to_array(),
                force: contact.world_force().to_array(),
            }
        };
        Ok(contacts.iter().map(describe).collect())
    }

    /// What touched first in a copy since the start, or nothing. A task in which a touch
    /// means a crash can ask this after each step.
    ///
    /// # Errors
    ///
    /// When there is no such copy.
    pub fn first_touch(&self, copy: usize) -> Result<Option<TouchInfo>, SessionError> {
        self.check_copy(copy)?;
        let model = self.simulation.model();
        let record = self.simulation.states().copy(copy).and_then(|copy| copy.record());
        let pair = record.and_then(|record| model.shape_pairs().get(record.first_touch?));
        Ok(pair.map(|pair| TouchInfo::new(model, pair.shapes)))
    }

    /// Limits of the engine that copies exceeded. Each copy gives each warning only once
    /// until the next start, however many runs there are.
    pub(crate) fn new_warnings(&mut self) -> Vec<String> {
        let states = self.simulation.states();
        // The number of copies, the first of them, and the largest number of all.
        let (mut left_out, mut unsolved) = ((0, 0, 0), (0, 0, 0));
        for copy in 0..states.copies() {
            let record = states.copy(copy).and_then(|copy| copy.record()).unwrap_or_default();
            for (sum, own) in [(&mut left_out, record.left_out), (&mut unsolved, record.unsolved)] {
                if own > 0 {
                    let first = if sum.0 == 0 { copy } else { sum.1 };
                    *sum = (sum.0 + 1, first, own.max(sum.2));
                }
            }
        }
        let who = |count: usize, first: usize| match (states.copies(), count) {
            (1, _) => "The simulation".to_owned(),
            (_, 1) => format!("Copy {first}"),
            (all, _) => format!("{count} of {all} copies, the first of them copy {first},"),
        };
        let mut warnings = Vec::new();
        if left_out.0 > self.warned.left_out {
            let (count, first, most) = left_out;
            let capacity = self.simulation.model().contact_capacity();
            warnings.push(format!(
                "{} had more than {capacity} contacts at one moment, so only the deepest \
                 counted. Up to {most} were left out; set 'contact/most' to {} or more",
                who(count, first),
                capacity.saturating_add(most),
            ));
        }
        if unsolved.0 > self.warned.unsolved {
            let (count, first, most) = unsolved;
            warnings.push(format!(
                "{} made up to {most} step{} in which the forces of contacts and limits are \
                 not exact; try a smaller step, or more of 'solver/iterations'",
                who(count, first),
                if most == 1 { "" } else { "s" },
            ));
        }
        self.warned = Warned { left_out: left_out.0, unsolved: unsolved.0 };
        warnings
    }
}
