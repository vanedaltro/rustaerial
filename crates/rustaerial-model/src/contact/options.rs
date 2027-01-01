use rustaerial_math::Real;

use super::Softness;

/// Whether and how bodies touch.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ContactMode {
    /// Nothing touches. Bodies go through each other.
    Off,
    /// Contacts are found and noted, but have no force. For tasks in which a touch
    /// means a crash. This saves the solver.
    Detect,
    /// Bodies push each other away.
    #[default]
    Solve,
}

/// The shape of the limit of friction, MuJoCo's `cone`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Cone {
    /// A pyramid inside the real cone. Friction depends a little on the direction.
    #[default]
    Pyramidal,
    /// The real cone.
    Elliptic,
}

/// How the friction of two shapes of equal priority makes one, MuJoCo's `fricmix`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FrictionMix {
    /// The larger one.
    #[default]
    Max,
    /// The geometric mean.
    Geometric,
    /// The smaller one.
    Min,
}

/// How the softness of two shapes of equal priority makes one, MuJoCo's `solmix`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SoftnessMix {
    /// The mean.
    #[default]
    Average,
    /// Like two springs one behind the other.
    Series,
}

/// Values that replace those of all shapes and pairs, MuJoCo's `override`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactOverride<T> {
    /// Replaces [`ContactParameters::margin`](super::ContactParameters::margin).
    pub margin: T,
    /// Replaces the softness.
    pub softness: Softness<T>,
    /// Replaces the friction.
    pub friction: [T; 5],
}

/// The settings for contacts, joint limits and friction loss. The defaults are
/// MuJoCo's.
#[allow(clippy::struct_excessive_bools, reason = "they are the switches of MuJoCo")]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConstraintOptions<T> {
    /// What contacts do. [`ContactMode::Off`] is MuJoCo's `contact="disable"`.
    pub contact: ContactMode,
    /// Whether joints have limits. MuJoCo's `limit`.
    pub limits: bool,
    /// Whether joints have friction loss. MuJoCo's `frictionloss`.
    pub friction_loss: bool,
    /// Whether equalities do something. MuJoCo's `equality`.
    pub equalities: bool,
    /// Whether a body goes through its parent, unless that is fixed to the world.
    /// MuJoCo's `filterparent`.
    pub skip_parents: bool,
    /// Whether pairs with flat faces get several contacts, where that needs extra work.
    /// MuJoCo's `multiccd`.
    pub several_contacts: bool,
    /// The most contacts of a copy at one moment. `None` takes what fits the model, see
    /// [`Model::contact_capacity`](crate::Model::contact_capacity).
    pub contact_capacity: Option<usize>,
    /// The shape of the limit of friction.
    pub cone: Cone,
    /// How much harder friction is than the normal direction. MuJoCo's `impratio`.
    pub friction_ratio: T,
    /// How friction is mixed.
    pub friction_mix: FrictionMix,
    /// How softness is mixed.
    pub softness_mix: SoftnessMix,
    /// Values that replace those of all shapes and pairs.
    pub replace: Option<ContactOverride<T>>,
    /// Whether a time constant is at least two steps, without which contacts can be
    /// unstable. MuJoCo's `refsafe`.
    pub safe_reference: bool,
    /// Whether the solver starts from the result of the step before. MuJoCo's
    /// `warmstart`.
    pub warm_start: bool,
    /// The most iterations of the solver, of which there are never more than 10,000.
    pub iterations: usize,
    /// How exact the accelerations must be for the solver to stop: about half the mean
    /// square of the errors that are left. Each velocity counts relative to its own
    /// inertia, while MuJoCo's `tolerance` counts all relative to the mean one.
    pub tolerance: T,
    /// The most iterations of the search along a line. MuJoCo's `ls_iterations`.
    pub line_iterations: usize,
    /// The slope at which that search stops, relative to the slope at its start. MuJoCo's
    /// `ls_tolerance`.
    pub line_tolerance: T,
    /// The most iterations of the search for contact between convex shapes, of which
    /// there are never more than 200. MuJoCo's `ccd_iterations`.
    pub convex_iterations: usize,
    /// The distance at which that search stops. MuJoCo's `ccd_tolerance`.
    pub convex_tolerance: T,
}

impl<T: Real> Default for ConstraintOptions<T> {
    fn default() -> Self {
        Self {
            contact: ContactMode::default(),
            limits: true,
            friction_loss: true,
            equalities: true,
            skip_parents: true,
            several_contacts: true,
            contact_capacity: None,
            cone: Cone::default(),
            friction_ratio: T::ONE,
            friction_mix: FrictionMix::default(),
            softness_mix: SoftnessMix::default(),
            replace: None,
            safe_reference: true,
            warm_start: true,
            iterations: 100,
            tolerance: T::from_f64(1e-8),
            line_iterations: 50,
            line_tolerance: T::from_f64(0.01),
            convex_iterations: 35,
            convex_tolerance: T::from_f64(1e-6),
        }
    }
}

impl ConstraintOptions<f64> {
    pub(crate) fn cast<T: Real>(&self) -> ConstraintOptions<T> {
        ConstraintOptions {
            contact: self.contact,
            limits: self.limits,
            friction_loss: self.friction_loss,
            equalities: self.equalities,
            skip_parents: self.skip_parents,
            several_contacts: self.several_contacts,
            contact_capacity: self.contact_capacity,
            cone: self.cone,
            friction_ratio: T::from_f64(self.friction_ratio),
            friction_mix: self.friction_mix,
            softness_mix: self.softness_mix,
            replace: self.replace.map(|replace| ContactOverride {
                margin: T::from_f64(replace.margin),
                softness: replace.softness.cast(),
                friction: replace.friction.map(T::from_f64),
            }),
            safe_reference: self.safe_reference,
            warm_start: self.warm_start,
            iterations: self.iterations,
            tolerance: T::from_f64(self.tolerance),
            line_iterations: self.line_iterations,
            line_tolerance: T::from_f64(self.line_tolerance),
            convex_iterations: self.convex_iterations,
            convex_tolerance: T::from_f64(self.convex_tolerance),
        }
    }
}
