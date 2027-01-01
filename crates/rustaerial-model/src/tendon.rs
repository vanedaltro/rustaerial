//! Tendons: lengths that depend on several joints, or on the way through places in bodies.
//!
//! All parts of all tendons are in one flat list, [`Model::tendon_parts`].

mod chain;

use std::ops;

use rustaerial_math::Real;

use crate::Range;
use crate::builder::{fits, fits_and_not_negative};
use crate::contact::{check_friction_loss, check_limit};
use crate::equality::joint_number;
use crate::{FrictionLoss, JointKind, JointPlace, Limit, Model, ModelBuilder, Mount, MountSpec};

/// The description of a tendon.
#[derive(Clone, Debug, PartialEq)]
pub struct TendonSpec {
    /// Empty, or a name that no other tendon has.
    pub name: String,
    /// What its length depends on.
    pub path: TendonPathSpec,
    /// Force per length of its spring.
    pub stiffness: f64,
    /// Force per velocity.
    pub damping: f64,
    /// The lengths between which the spring does nothing. They can be the same. `None` takes
    /// the length that the tendon has when the springs of all joints are at rest.
    ///
    /// From 0 to a number above it, a tendon through places is a cable, as in MuJoCo: it only
    /// pulls, also with its damping.
    pub rest: Option<Range<f64>>,
    /// How long it can be. `None` means without end.
    pub limit: Option<Limit<f64>>,
    /// Dry friction along it.
    pub friction_loss: FrictionLoss<f64>,
    /// Inertia of the change of its length.
    pub armature: f64,
    /// The limits of the sum of all actuator forces on it.
    pub actuator_force_range: Option<Range<f64>>,
}

/// A tendon without a path that does nothing.
impl Default for TendonSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            path: TendonPathSpec::Fixed(Vec::new()),
            stiffness: 0.0,
            damping: 0.0,
            rest: None,
            limit: None,
            friction_loss: FrictionLoss::default(),
            armature: 0.0,
            actuator_force_range: None,
        }
    }
}

/// What the length of a described tendon depends on.
#[derive(Clone, Debug, PartialEq)]
pub enum TendonPathSpec {
    /// The positions of hinge and slide joints, each times its number, added up.
    Fixed(Vec<(JointPlace, f64)>),
    /// The shortest way through these places, one after the other.
    Spatial(Vec<TendonPointSpec>),
}

/// A part of the way of a described tendon.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TendonPointSpec {
    /// A place that it goes through.
    Site(MountSpec),
    /// Something round that it goes around if that is in its way. The points before and after
    /// it must be sites or other round things.
    Around {
        /// The centre. The axis of a cylinder is its z axis.
        place: MountSpec,
        /// The radius, above zero.
        radius: f64,
        /// Which shape it has.
        drum: Drum,
        /// A place on the side on which the tendon goes. If it is inside the shape, the tendon
        /// goes through the inside. Without it, it takes the shorter side.
        side: Option<MountSpec>,
    },
    /// The tendon begins again after it, with several branches of which this one stands for
    /// `1 / divisor`: its length counts that much, and so does its force.
    Pulley {
        /// Above zero.
        divisor: f64,
    },
}

/// The shapes that a tendon can go around.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drum {
    /// A sphere.
    Sphere,
    /// A cylinder without ends.
    Cylinder,
}

impl TendonSpec {
    /// Whether a shape is on its path.
    pub(crate) fn goes_around(&self) -> bool {
        let is_round = |point: &_| matches!(point, TendonPointSpec::Around { .. });
        matches!(&self.path, TendonPathSpec::Spatial(points) if points.iter().any(is_round))
    }
}

/// A compiled tendon. [`TendonSpec`] explains the fields that both have.
#[derive(Clone, Debug, PartialEq)]
pub struct Tendon<T> {
    /// Whether it goes through places. If not, it adds up the positions of joints.
    pub is_spatial: bool,
    /// Its part of [`Model::tendon_parts`].
    pub parts: ops::Range<usize>,
    /// Force per length of its spring.
    pub stiffness: T,
    /// Force per velocity.
    pub damping: T,
    /// The lengths between which the spring does nothing.
    pub rest: Option<Range<T>>,
    /// How long it can be. `None` also if the model has no limits.
    pub limit: Option<Limit<T>>,
    /// Dry friction along it. Its force is zero also if the model has no friction loss.
    pub friction_loss: FrictionLoss<T>,
    /// Inertia of the change of its length.
    pub armature: T,
    /// The limits of the sum of all actuator forces on it.
    pub actuator_force_range: Option<Range<T>>,
}

impl<T: Real> Tendon<T> {
    /// Whether it can need the constraint solver.
    #[must_use]
    pub fn has_constraints(&self) -> bool {
        self.limit.is_some() || self.friction_loss.force > T::ZERO
    }
}

/// A part of a compiled tendon.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TendonPart<T> {
    /// A hinge or slide joint. Only in tendons that are not spatial, which have no others.
    Joint {
        /// Its number in [`Model::joints`].
        joint: usize,
        /// How much its position counts.
        coefficient: T,
    },
    /// A place that the tendon goes through.
    Site(Mount<T>),
    /// Something round that it goes around.
    Around {
        /// The centre, with the axis of a cylinder along z.
        place: Mount<T>,
        /// The radius.
        radius: T,
        /// Which shape it has.
        drum: Drum,
        /// A place on the side on which the tendon goes.
        side: Option<Mount<T>>,
    },
    /// The beginning of a new branch.
    Pulley {
        /// What the length and force of the branch are divided by.
        divisor: T,
    },
}

type Check = Result<(), &'static str>;

impl ModelBuilder {
    /// Checks a tendon without its name. The rules for paths are MuJoCo's.
    pub(crate) fn check_tendon<T: Real>(&self, spec: &TendonSpec) -> Check {
        match &spec.path {
            TendonPathSpec::Fixed(joints) => self.check_fixed::<T>(joints)?,
            TendonPathSpec::Spatial(points) => {
                self.check_spatial::<T>(points)?;
                if spec.armature > 0.0 && spec.goes_around() {
                    return Err("a tendon that goes around a shape cannot have armature");
                }
            }
        }
        if !fits_and_not_negative::<T>(&[spec.stiffness, spec.damping, spec.armature]) {
            return Err("stiffness, damping and armature must be finite and not negative");
        }
        if let Some(rest) = spec.rest
            && !(fits::<T>(&[rest.lower, rest.upper]) && rest.lower <= rest.upper)
        {
            return Err("the length at rest must be finite, the smaller number first");
        }
        if let Some(limit) = &spec.limit {
            check_limit::<T>(limit, JointKind::Slide)?;
        }
        if let Some(range) = spec.actuator_force_range {
            let Range { lower, upper } = range;
            if !(fits::<T>(&[lower, upper]) && lower <= 0.0 && upper >= 0.0 && lower < upper) {
                return Err("the range of actuator forces must be finite and have zero in it");
            }
        }
        check_friction_loss::<T>(&spec.friction_loss)
    }

    fn check_fixed<T: Real>(&self, joints: &[(JointPlace, f64)]) -> Check {
        if joints.is_empty() {
            return Err("its path is empty");
        }
        let mut seen = std::collections::HashSet::new();
        for (place, coefficient) in joints {
            match self.joint_kind(*place) {
                None => return Err("there is no such joint"),
                Some(JointKind::Hinge | JointKind::Slide) => {}
                Some(_) => return Err("only hinge and slide joints can be in a tendon"),
            }
            if !seen.insert(*place) {
                return Err("a joint is in it twice");
            }
            if !fits::<T>(&[*coefficient]) {
                return Err("the coefficients of its joints must be finite");
            }
        }
        Ok(())
    }

    fn check_spatial<T: Real>(&self, points: &[TendonPointSpec]) -> Check {
        use TendonPointSpec::{Around, Pulley, Site};
        if points.len() < 2 {
            return Err("its path needs at least two points");
        }
        for (at, point) in points.iter().enumerate() {
            let before = at.checked_sub(1).map(|at| &points[at]);
            let after = points.get(at + 1);
            let is_end = |other: Option<&_>| matches!(other, None | Some(Pulley { .. }));
            match point {
                Site(place) => {
                    self.check_place::<T>(place)?;
                    if is_end(before) && is_end(after) {
                        return Err("a place on its path stands alone between pulleys or ends");
                    }
                }
                Around { place, radius, side, drum } => {
                    let is_chained = [before, after]
                        .into_iter()
                        .any(|other| matches!(other, Some(Around { .. })));
                    if is_chained && (*drum != Drum::Cylinder || side.is_none()) {
                        return Err(
                            "only cylinders that all have a 'sidesite' can follow each other \
                             without a site between them",
                        );
                    }
                    [Some(place), side.as_ref()]
                        .into_iter()
                        .flatten()
                        .try_for_each(|mount| self.check_place::<T>(mount))?;
                    if !fits::<T>(&[*radius]) || T::from_f64(*radius) <= T::ZERO {
                        return Err("what it goes around needs a finite radius above zero");
                    }
                    if is_end(before) || is_end(after) {
                        return Err("what it goes around must stand between two places");
                    }
                }
                Pulley { divisor } => {
                    if !fits::<T>(&[*divisor]) || T::from_f64(*divisor) <= T::ZERO {
                        return Err("the divisor of a pulley must be finite and above zero");
                    }
                    if is_end(after) {
                        return Err("a pulley needs a place behind it, and not another pulley");
                    }
                }
            }
        }
        self.check_chains(points)
    }
}

/// Adds a tendon to a model that has all bodies.
pub(crate) fn add_tendon<T: Real>(model: &mut Model<T>, spec: &TendonSpec) {
    let first = model.tendon_parts.len();
    let n = T::from_f64;
    let part = |model: &Model<T>, point: &TendonPointSpec| match point {
        TendonPointSpec::Site(place) => TendonPart::Site(Mount::compiled(model, place)),
        TendonPointSpec::Around { place, radius, drum, side } => TendonPart::Around {
            place: Mount::compiled(model, place),
            radius: n(*radius),
            drum: *drum,
            side: side.as_ref().map(|side| Mount::compiled(model, side)),
        },
        TendonPointSpec::Pulley { divisor } => TendonPart::Pulley { divisor: n(*divisor) },
    };
    let (is_spatial, parts): (_, Vec<_>) = match &spec.path {
        TendonPathSpec::Fixed(joints) => {
            let joint = |(place, coefficient): &(JointPlace, f64)| TendonPart::Joint {
                joint: joint_number(model, *place),
                coefficient: n(*coefficient),
            };
            (false, joints.iter().map(joint).collect())
        }
        TendonPathSpec::Spatial(points) => (true, points.iter().map(|p| part(model, p)).collect()),
    };
    model.tendon_parts.extend(parts);
    let options = &model.options.constraints;
    let mut friction_loss = spec.friction_loss.cast();
    if !options.friction_loss {
        friction_loss.force = T::ZERO;
    }
    let tendon = Tendon {
        is_spatial,
        parts: first..model.tendon_parts.len(),
        stiffness: n(spec.stiffness),
        damping: n(spec.damping),
        rest: spec.rest.map(Range::cast),
        limit: spec.limit.filter(|_| options.limits).map(Limit::cast),
        friction_loss,
        armature: n(spec.armature),
        actuator_force_range: spec.actuator_force_range.map(Range::cast),
    };
    model.tendons.push(tendon);
    model.tendon_names.push(spec.name.clone());
}
