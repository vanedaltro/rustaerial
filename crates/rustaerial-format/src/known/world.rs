//! `worldbody` with everything inside it, and `default`.

use super::{Known, Status, actuators, assets, attributes, joints, other, quiet, reason, used};

const CONTACT: Status = Status::Later("add-contact");

const POSE: &str = "pos quat axisangle xyaxes zaxis euler";

/// The elements that can stand in a body and in what stands for one.
macro_rules! in_a_body {
    ($($more:expr),*) => {
        &[
            $($more,)* &BODY, &FRAME, &REPLICATE, &GEOM_WITH_PLUGIN, &ATTACH, &SITE, &CAMERA,
            &LIGHT, &other::PLUGIN, &other::FLEXCOMP,
        ]
    };
}

pub(super) static WORLDBODY: Known = Known::new("worldbody", Status::Used, &[]).with(in_a_body!());

static BODY: Known = Known::new(
    "body",
    Status::Used,
    &[
        used("name childclass pos quat axisangle xyaxes zaxis euler"),
        used("mocap"),
        attributes(Status::NotPlanned, "gravcomp").unless("0"),
        quiet(reason::MUJOCO, "simple"),
        used("fuse"),
        quiet("it only keeps `fusestatic` from removing the body", "sleep"),
        quiet(reason::USER, "user"),
    ],
)
.with(in_a_body!(&INERTIAL, &joints::JOINT_IN_BODY, &FREEJOINT));

static FRAME: Known = Known::new(
    "frame",
    Status::Used,
    &[
        used("name childclass pos quat axisangle xyaxes zaxis euler"),
        attributes(Status::NotPlanned, "scale").unless("1"),
        quiet("it only matters with `scale`", "scaling"),
        attributes(Status::NotPlanned, "massscale").unless("0"),
    ],
)
.with(in_a_body!(&INERTIAL, &joints::JOINT_IN_BODY, &FREEJOINT));

static REPLICATE: Known =
    Known::new("replicate", Status::Used, &[used("count offset euler sep childclass")])
        .with(in_a_body!(&INERTIAL, &joints::JOINT_IN_BODY, &FREEJOINT));

static ATTACH: Known = Known::new("attach", Status::Used, &[used("model body frame prefix")]);

static INERTIAL: Known =
    Known::new("inertial", Status::Used, &[used(POSE), used("mass diaginertia fullinertia")])
        .once();

static FREEJOINT: Known = Known::new(
    "freejoint",
    Status::Used,
    &[used("name"), used("align"), quiet(reason::DISPLAY, "group")],
);

const GEOM: Known = Known::new(
    "geom",
    Status::Used,
    &[
        used("name class").not_in_defaults(),
        used(
            "type size fromto pos quat axisangle xyaxes zaxis euler mesh fitscale mass density \
             shellinertia fluidshape fluidcoef contype conaffinity group rgba material",
        ),
        quiet(reason::DISPLAY, "castshadow"),
        quiet(
            reason::CONTACT,
            "condim priority friction solmix solref solimp margin gap surfacevel adhesion",
        ),
        attributes(CONTACT, "hfield"),
        quiet(reason::USER, "user"),
    ],
);
static GEOM_WITH_PLUGIN: Known = GEOM.with(&[&other::PLUGIN]);

const SITE_CONST: Known = Known::new(
    "site",
    Status::Used,
    &[
        used("name class").not_in_defaults(),
        used("pos quat axisangle xyaxes zaxis euler"),
        used("fromto mesh type size"),
        quiet(reason::DISPLAY, "group rgba material"),
        quiet(reason::USER, "user"),
    ],
);
static SITE: Known = SITE_CONST;

const CAMERA_CONST: Known = Known::new(
    "camera",
    Status::Used,
    &[
        used("name class target").not_in_defaults(),
        used(
            "mode pos quat axisangle xyaxes zaxis euler fovy resolution focal focalpixel principal \
             principalpixel sensorsize",
        ),
        quiet(reason::DISPLAY, "projection ipd output distortion"),
        quiet(reason::USER, "user"),
    ],
);
static CAMERA: Known = CAMERA_CONST;

const LIGHT_CONST: Known = Known::new(
    "light",
    Status::Used,
    &[
        used("name class target texture").not_in_defaults(),
        used("mode pos dir directional type"),
        quiet(
            reason::DISPLAY,
            "castshadow active bulbradius intensity range attenuation cutoff softness exponent \
             ambient diffuse specular",
        ),
    ],
);
static LIGHT: Known = LIGHT_CONST;

/// What stands in a default class has the same attributes as outside, except for
/// those that belong to one element alone.
pub(super) static DEFAULT: Known = Known::new("default", Status::Used, &[used("class")]).with(&[
    &DEFAULT,
    known!(assets::MESH.as_default()),
    known!(assets::TEXTURE.as_default()),
    known!(assets::MATERIAL.as_default().with(&[&assets::LAYER])),
    known!(joints::JOINT.as_default()),
    known!(GEOM.as_default()),
    known!(SITE_CONST.as_default()),
    known!(CAMERA_CONST.as_default()),
    known!(LIGHT_CONST.as_default()),
    &other::DEFAULT_FLEX,
    known!(other::PAIR.as_default()),
    &other::DEFAULT_EQUALITY,
    &other::DEFAULT_TENDON,
    known!(actuators::GENERAL.as_default()),
    known!(actuators::MOTOR.as_default()),
    known!(actuators::POSITION.as_default()),
    known!(actuators::VELOCITY.as_default()),
    known!(actuators::INTVELOCITY.as_default()),
    known!(actuators::ORIENTATION.as_default()),
    known!(actuators::PID.as_default()),
    known!(actuators::DAMPER.as_default()),
    known!(actuators::CYLINDER.as_default()),
    known!(actuators::MUSCLE.as_default()),
    known!(actuators::ADHESION.as_default()),
    known!(actuators::DCMOTOR.as_default()),
]);
