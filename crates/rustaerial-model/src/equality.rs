//! Equalities: what holds two things together.
//!
//! They are rows of the constraint solver, so they are as hard as their [`Softness`] says and
//! no harder. Each copy of a model can switch each of them on and off, without new memory:
//! this is how a gripper with a magnet takes a load, and how a drone drops one.

use rustaerial_math::{Quat, Real, Vec3};

use crate::builder::fits;
use crate::contact::check_softness;
use crate::{BodyHandle, JointKind, Model, ModelBuilder, Mount, MountSpec, Softness};

/// The description of an equality.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualitySpec {
    /// Empty, or a name that no other equality has.
    pub name: String,
    /// What it makes equal.
    pub kind: EqualityKindSpec,
    /// How hard it is.
    pub softness: Softness<f64>,
    /// Whether it holds in a new state. See
    /// [`CopyMut::set_equality`](crate::CopyMut::set_equality).
    pub is_active: bool,
}

/// What a described equality makes equal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EqualityKindSpec {
    /// Two places. The bodies can still turn about them, as with a ball joint.
    Connect([MountSpec; 2]),
    /// Two places and their attitudes, so that the bodies are one.
    Weld {
        /// The places. [`DescribedPoses::seen_from`] helps to find the second one.
        places: [MountSpec; 2],
        /// How much a turn counts against a distance, in metres for each half radian. With zero
        /// the attitude is free. The sign makes no difference. MuJoCo's `torquescale`.
        torque_scale: f64,
    },
    /// The positions of two hinge or slide joints, or of one and a number.
    Joints {
        /// The joint that follows.
        follower: JointPlace,
        /// The joint that it follows, or `None` if it stays where it is.
        leader: Option<JointPlace>,
        /// See [`Polynomial`].
        polynomial: [f64; 5],
    },
    /// The lengths of two tendons, or of one and a number.
    Tendons {
        /// The number of the tendon that follows.
        follower: usize,
        /// That of the tendon that it follows.
        leader: Option<usize>,
        /// See [`Polynomial`].
        polynomial: [f64; 5],
    },
}

/// A joint of a described body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct JointPlace {
    /// The body that has it.
    pub body: BodyHandle,
    /// Its number among the joints of the body.
    pub joint: usize,
}

/// A compiled equality.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Equality<T> {
    /// What it makes equal.
    pub kind: EqualityKind<T>,
    /// How hard it is.
    pub softness: Softness<T>,
    /// Whether it holds in a new state.
    pub is_active: bool,
}

/// How one number follows another: with `x` as how far the leader is from its reference, the
/// follower should be at `p[0] + p[1] x + p[2] x^2 + p[3] x^3 + p[4] x^4` from its own.
/// Without a leader only `p[0]` counts.
pub type Polynomial<T> = [T; 5];

/// What a compiled equality makes equal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EqualityKind<T> {
    /// Two places.
    Connect([Mount<T>; 2]),
    /// Two places and their attitudes.
    Weld {
        /// The places.
        places: [Mount<T>; 2],
        /// How much a turn counts against a distance.
        torque_scale: T,
    },
    /// The positions of joints in [`Model::joints`].
    Joints {
        /// The joint that follows.
        follower: usize,
        /// The joint that it follows.
        leader: Option<usize>,
        /// How it follows.
        polynomial: Polynomial<T>,
    },
    /// The lengths of tendons in [`Model::tendons`].
    Tendons {
        /// The tendon that follows.
        follower: usize,
        /// The tendon that it follows.
        leader: Option<usize>,
        /// How it follows.
        polynomial: Polynomial<T>,
    },
}

impl<T> EqualityKind<T> {
    /// How many numbers it makes equal.
    #[must_use]
    pub const fn rows(&self) -> usize {
        match self {
            Self::Connect(_) => 3,
            Self::Weld { .. } => 6,
            Self::Joints { .. } | Self::Tendons { .. } => 1,
        }
    }
}

/// The numbers of a [`HeldPlace`].
pub(crate) const PLACE_SIZE: usize = 7;

/// Where an equality holds its second body, in the axes of that body. Each copy has its own, so
/// that a gripper can take a load the way it lies there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeldPlace<T> {
    /// The position in the body.
    pub position: Vec3<T>,
    /// The attitude in the body, of length one. Only
    /// [`Weld`](EqualityKind::Weld) looks at it.
    pub attitude: Quat<T>,
}

impl<T: Real> HeldPlace<T> {
    /// The second place of an equality of the model.
    #[must_use]
    pub fn of(equality: &Equality<T>) -> Self {
        match equality.kind {
            EqualityKind::Connect([_, second]) | EqualityKind::Weld { places: [_, second], .. } => {
                Self { position: second.frame.position, attitude: second.attitude }
            }
            EqualityKind::Joints { .. } | EqualityKind::Tendons { .. } => {
                Self { position: Vec3::ZERO, attitude: Quat::IDENTITY }
            }
        }
    }

    pub(crate) fn to_array(self) -> [T; PLACE_SIZE] {
        let ([x, y, z], [a, b, c, d]) = (self.position.to_array(), self.attitude.to_array());
        [x, y, z, a, b, c, d]
    }

    pub(crate) fn from_array([x, y, z, a, b, c, d]: [T; PLACE_SIZE]) -> Self {
        Self { position: Vec3::new(x, y, z), attitude: Quat::new(a, b, c, d) }
    }

    /// Leaves alone what has length one already, so that storing it again changes no bit.
    pub(crate) fn with_unit_attitude(self) -> Self {
        let error = (self.attitude.norm() - T::ONE).abs();
        if error <= T::from_f64(4.0) * T::EPSILON {
            return self;
        }
        Self { attitude: self.attitude.normalized(), ..self }
    }
}

/// The poses of the bodies of a [`ModelBuilder`], see [`ModelBuilder::described_poses`].
#[derive(Clone, Debug)]
pub struct DescribedPoses(Vec<(Vec3<f64>, Quat<f64>)>);

impl DescribedPoses {
    /// The same place and attitude as `place`, as another body sees it. `None` if one of the
    /// two bodies does not exist.
    #[must_use]
    pub fn seen_from(&self, body: BodyHandle, place: &MountSpec) -> Option<MountSpec> {
        let (from, to) = (self.0.get(place.body.0)?, self.0.get(body.0)?);
        let position = from.0 + from.1.rotate(place.position);
        let back = to.1.conjugate();
        Some(MountSpec {
            body,
            position: back.rotate(position - to.0),
            attitude: back * (from.1 * place.attitude.normalized()),
        })
    }
}

impl ModelBuilder {
    /// Where all bodies are when all joints are at their reference. This helps to find places
    /// in two bodies that are at the same point.
    #[must_use]
    pub fn described_poses(&self) -> DescribedPoses {
        let mut poses = vec![(Vec3::ZERO, Quat::IDENTITY)];
        for (parent, body) in self.parents_and_bodies() {
            let (position, attitude) = poses[parent.0];
            let own = attitude * body.attitude.normalized();
            poses.push((position + attitude.rotate(body.position), own));
        }
        DescribedPoses(poses)
    }

    /// Checks an equality without its name.
    pub(crate) fn check_equality<T: Real>(&self, spec: &EqualitySpec) -> Result<(), &'static str> {
        check_softness::<T>(&spec.softness)?;
        let check_numbers = |numbers: &[f64]| {
            if fits::<T>(numbers) { Ok(()) } else { Err("its polynomial must be finite") }
        };
        match &spec.kind {
            EqualityKindSpec::Connect(places) => {
                places.iter().try_for_each(|place| self.check_place::<T>(place))
            }
            EqualityKindSpec::Weld { places, torque_scale } => {
                if !fits::<T>(&[*torque_scale]) {
                    return Err("the scale of the torque must be finite");
                }
                places.iter().try_for_each(|place| self.check_place::<T>(place))
            }
            EqualityKindSpec::Joints { follower, leader, polynomial } => {
                for place in [Some(follower), leader.as_ref()].into_iter().flatten() {
                    let kind = self.joint_kind(*place).ok_or("there is no such joint")?;
                    if !matches!(kind, JointKind::Hinge | JointKind::Slide) {
                        return Err("only hinge and slide joints can be equal");
                    }
                }
                if Some(follower) == leader.as_ref() {
                    return Err("a joint cannot follow itself");
                }
                check_numbers(polynomial)
            }
            EqualityKindSpec::Tendons { follower, leader, polynomial } => {
                let tendons = self.tendons().len();
                if [Some(follower), leader.as_ref()].into_iter().flatten().any(|t| *t >= tendons) {
                    return Err("there is no such tendon");
                }
                if Some(follower) == leader.as_ref() {
                    return Err("a tendon cannot follow itself");
                }
                check_numbers(polynomial)
            }
        }
    }

    /// Like [`check_mount`](Self::check_mount), and also after rounding to `T`.
    pub(crate) fn check_place<T: Real>(&self, place: &MountSpec) -> Result<(), &'static str> {
        self.check_mount(place)?;
        if fits::<T>(&place.position.to_array()) { Ok(()) } else { Err("its place is too far") }
    }

    pub(crate) fn joint_kind(&self, place: JointPlace) -> Option<JointKind> {
        let (_, body) = self.parent_and_body(place.body)?;
        body.joints.get(place.joint).map(|joint| joint.kind)
    }
}

/// The number of a described joint in a model that has all bodies.
pub(crate) fn joint_number<T: Real>(model: &Model<T>, place: JointPlace) -> usize {
    model.bodies[model.numbers[place.body.0]].joints.start + place.joint
}

/// Adds an equality to a model that has all bodies.
pub(crate) fn add_equality<T: Real>(model: &mut Model<T>, spec: &EqualitySpec) {
    let kind = match spec.kind {
        EqualityKindSpec::Connect(places) => {
            EqualityKind::Connect(places.map(|place| Mount::compiled(model, &place)))
        }
        EqualityKindSpec::Weld { places, torque_scale } => EqualityKind::Weld {
            places: places.map(|place| Mount::compiled(model, &place)),
            torque_scale: T::from_f64(torque_scale),
        },
        EqualityKindSpec::Joints { follower, leader, polynomial } => EqualityKind::Joints {
            follower: joint_number(model, follower),
            leader: leader.map(|leader| joint_number(model, leader)),
            polynomial: polynomial.map(T::from_f64),
        },
        EqualityKindSpec::Tendons { follower, leader, polynomial } => {
            EqualityKind::Tendons { follower, leader, polynomial: polynomial.map(T::from_f64) }
        }
    };
    let softness = spec.softness.cast();
    model.equalities.push(Equality { kind, softness, is_active: spec.is_active });
    model.equality_names.push(spec.name.clone());
}
