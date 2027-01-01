//! What bodies can touch with, and what happens then.
//!
//! The builder takes a [`ShapeSpec`] for each shape, explicit [`PairSpec`]s and
//! exclusions. It chooses once which shapes can touch and what holds for each two of
//! them. So the compiled model has a list of [`ShapePair`]s, and a step only goes
//! through that list. A model in which nothing can touch has an empty one.
//!
//! The meaning of all values is that of MuJoCo 4.2.0, and so is the choice of pairs.

mod check;
mod choose;
mod hull;
mod mesh;
mod mix;
mod options;
mod record;
mod shape;
mod softness;

#[cfg(test)]
mod tests;

pub(crate) use check::check_solid;
pub(crate) use check::{check_exclusion, check_field, check_options, check_pair, check_shape};
pub(crate) use check::{check_friction_loss, check_limit, check_softness};
pub use choose::{ShapePair, most_contacts_between};
pub(crate) use choose::{choose, tested_pairs};
pub use hull::convex_hull;
pub use mesh::{ConvexMesh, ConvexPart, HeightField, HeightFieldSpec, MeshFace};
pub(crate) use mesh::{compile_field, compile_mesh};
pub use options::{
    Cone, ConstraintOptions, ContactMode, ContactOverride, FrictionMix, SoftnessMix,
};
pub use record::ConstraintRecord;
pub(crate) use record::RECORD_SIZE;
pub(crate) use shape::compile_shape;
pub use shape::{Form, PairSpec, Shape, ShapeSpec, Solid, Visibility};
pub use softness::{
    ContactParameters, Dimensions, FrictionLoss, JointFrictionLoss, JointLimit, Limit, Softness,
};
