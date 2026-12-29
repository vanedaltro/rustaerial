//! The elements and attributes of URDF, and of the `mujoco` element that
//! MuJoCo reads in it.
//!
//! The names are those of <https://wiki.ros.org/urdf/XML>, with `capsule` and
//! the joint type `spherical`, which MuJoCo and others added.

use super::{Attributes, Known, Status, actuators, other, quiet, reason, settings, used};

const ROBOT_ONLY: &str = "it is for the real robot";

const fn once(name: &'static str, attributes: &'static [Attributes]) -> Known {
    Known::new(name, Status::Used, attributes).once()
}

/// The root of a URDF file.
pub(crate) static URDF: Known = Known::new(
    "robot",
    Status::Used,
    &[used("name"), quiet("there is only one version so far", "version")],
)
.with(&[
    known!(once("mujoco", &[]).with(&[
        known!(settings::COMPILER.once()),
        known!(actuators::OPTION.once()),
        known!(other::SIZE.once()),
    ])),
    &MATERIAL,
    known!(Known::new("link", Status::Used, &[used("name")]).with(&[
        known!(once("inertial", &[]).with(&[
            &ORIGIN,
            known!(once("mass", &[used("value")])),
            known!(once("inertia", &[used("ixx iyy izz ixy ixz iyz")])),
        ])),
        known!(Known::new("visual", Status::Used, &[used("name")]).with(&[
            &ORIGIN,
            &GEOMETRY,
            known!(MATERIAL.once())
        ])),
        known!(Known::new("collision", Status::Used, &[used("name")]).with(&[&ORIGIN, &GEOMETRY])),
    ])),
    // The warnings for joints depend on their type, so `urdf` gives them.
    known!(Known::new("joint", Status::Used, &[used("name type")]).with(&[
        &ORIGIN,
        known!(once("parent", &[used("link")])),
        known!(once("child", &[used("link")])),
        known!(once("axis", &[used("xyz")])),
        known!(once("dynamics", &[used("damping friction")])),
        known!(once("limit", &[used("lower upper effort velocity")])),
        known!(once("mimic", &[used("joint multiplier offset")])),
        known!(once("calibration", &[quiet(ROBOT_ONLY, "rising falling reference_position")])),
        known!(once(
            "safety_controller",
            &[quiet(ROBOT_ONLY, "soft_lower_limit soft_upper_limit k_position k_velocity")]
        )),
    ])),
]);

static ORIGIN: Known = once("origin", &[used("xyz rpy")]);

static GEOMETRY: Known = once("geometry", &[]).with(&[
    known!(once("box", &[used("size")])),
    known!(once("cylinder", &[used("radius length")])),
    known!(once("sphere", &[used("radius")])),
    known!(once("capsule", &[used("radius length")])),
    known!(once("mesh", &[used("filename scale")])),
]);

static MATERIAL: Known = Known::new("material", Status::Used, &[used("name")]).with(&[
    known!(once("color", &[used("rgba")])),
    known!(once("texture", &[quiet(reason::DISPLAY, "filename")])),
]);
