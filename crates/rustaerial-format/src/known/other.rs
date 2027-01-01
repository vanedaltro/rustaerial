//! `size`, `statistic`, `visual`, `custom`, and the sections that
//! later changes read or that are not planned.

use super::{Attributes, Known, Status, attributes, quiet, reason, used};

const COVERED: &str = "the element gives a warning";
const DISPLAY: Status = Status::Quiet(reason::DISPLAY);

/// An element inside one that gives a warning.
const fn covered(name: &'static str, attributes: &'static [Attributes]) -> Known {
    Known::new(name, Status::Quiet(COVERED), attributes)
}

/// An element of `visual`.
const fn display(name: &'static str, attributes: &'static [Attributes]) -> Known {
    Known::new(name, DISPLAY, attributes).once()
}

pub(super) static SIZE: Known = Known::new(
    "size",
    Status::Used,
    &[
        used("nconmax"),
        quiet(
            "memory is computed",
            "memory njmax nkey nstack nuser_actuator nuser_body nuser_cam nuser_geom \
         nuser_jnt nuser_sensor nuser_site nuser_tendon nuserdata",
        ),
    ],
);

pub(super) static STATISTIC: Known = Known::new(
    "statistic",
    DISPLAY,
    &[quiet(reason::DISPLAY, "center extent meaninertia meanmass meansize")],
);

pub(super) static VISUAL: Known =
    Known::new("visual", DISPLAY, &[]).with(&[&GLOBAL, &QUALITY, &HEADLIGHT, &MAP, &SCALE, &RGBA]);
static GLOBAL: Known = display(
    "global",
    &[quiet(
        reason::DISPLAY,
        "azimuth bvactive cameraid elevation ellipsoidinertia fovy glow ipd linewidth offheight \
         offwidth orthographic realtime",
    )],
);
static QUALITY: Known = display(
    "quality",
    &[quiet(reason::DISPLAY, "numquads numslices numstacks offsamples shadowsize")],
);
static HEADLIGHT: Known =
    Known::new("headlight", Status::Used, &[used("active ambient diffuse specular")]).once();
static MAP: Known = display(
    "map",
    &[quiet(
        reason::DISPLAY,
        "actuatortendon alpha fogend fogstart force haze shadowclip shadowscale stiffness \
         stiffnessrot torque zfar znear",
    )],
);
static SCALE: Known = display(
    "scale",
    &[quiet(
        reason::DISPLAY,
        "actuatorlength actuatorwidth camera com connect constraint contactheight contactwidth \
         forcewidth framelength framewidth frustum jointlength jointwidth light selectpoint \
         slidercrank",
    )],
);
static RGBA: Known = display(
    "rgba",
    &[quiet(
        reason::DISPLAY,
        "actuator actuatornegative actuatorpositive bv bvactive camera com connect constraint \
         contactforce contactfriction contactgap contactpoint contacttorque crankbroken fog force \
         frustum haze inertia joint light rangefinder selectpoint slidercrank",
    )],
);

/// The aerial block can be in a `text`. [`aerial`](crate::aerial) looks there.
pub(super) static CUSTOM: Known = Known::new("custom", Status::Quiet(reason::USER), &[]).with(&[
    known!(Known::new("numeric", USER, &[quiet(reason::USER, "data name size")])),
    known!(Known::new("text", USER, &[quiet(reason::USER, "data name")])),
    known!(Known::new("tuple", USER, &[quiet(reason::USER, "name")]).with(&[&TUPLE_ELEMENT])),
]);
const USER: Status = Status::Quiet(reason::USER);
static TUPLE_ELEMENT: Known =
    Known::new("element", USER, &[quiet(reason::USER, "objname objtype prm")]);

pub(super) static EXTENSION: Known = Known::new("extension", Status::Used, &[]).with(&[known!(
    Known::new("plugin", Status::NotPlanned, &[quiet(COVERED, "plugin")]).with(&[&INSTANCE])
)]);
static INSTANCE: Known = covered("instance", &[quiet(COVERED, "name")]).with(&[&CONFIG]);
pub(super) static CONFIG: Known = covered("config", &[quiet(COVERED, "key value")]);
/// In a body, shape or mesh.
pub(super) static PLUGIN: Known =
    Known::new("plugin", Status::NotPlanned, &[quiet(COVERED, "instance plugin")]).with(&[&CONFIG]);

pub(super) static CONTACT: Known = Known::new("contact", Status::Used, &[]).with(&[
    &PAIR_ELEMENT,
    known!(Known::new("exclude", Status::Used, &[used("body1 body2 name")])),
]);
pub(super) const PAIR: Known = Known::new(
    "pair",
    Status::Used,
    &[
        used("class geom1 geom2 name").not_in_defaults(),
        used("condim friction gap margin solimp solref solreffriction"),
        attributes(Status::NotPlanned, "adhesion").unless("0"),
    ],
);
static PAIR_ELEMENT: Known = PAIR;

const SHARED_EQUALITY: Attributes = used("active solimp solref");
pub(super) static DEFAULT_EQUALITY: Known =
    Known::new("equality", Status::Used, &[SHARED_EQUALITY]).as_default();
pub(super) static EQUALITY: Known = Known::new("equality", Status::Used, &[]).with(&[
    known!(Known::new(
        "connect",
        Status::Used,
        &[SHARED_EQUALITY, used("anchor body1 body2 class name site1 site2")]
    )),
    known!(Known::new(
        "weld",
        Status::Used,
        &[SHARED_EQUALITY, used("anchor body1 body2 class name relpose site1 site2 torquescale")]
    )),
    known!(Known::new(
        "joint",
        Status::Used,
        &[SHARED_EQUALITY, used("class joint1 joint2 name polycoef")]
    )),
    known!(Known::new(
        "tendon",
        Status::Used,
        &[SHARED_EQUALITY, used("class name polycoef tendon1 tendon2")]
    )),
    known!(Known::new(
        "flex",
        Status::NotPlanned,
        &[SHARED_EQUALITY, quiet(COVERED, "class flex name")]
    )),
    known!(Known::new(
        "flexstrain",
        Status::NotPlanned,
        &[SHARED_EQUALITY, quiet(COVERED, "cell class flex name")]
    )),
]);

const SHARED_TENDON: &[Attributes] = &[
    used(
        "actuatorfrclimited actuatorfrcrange armature damping frictionloss limited margin range \
         solimpfriction solimplimit solreffriction solreflimit springlength stiffness",
    ),
    attributes(Status::NotPlanned, "springyield").unless("0"),
    quiet(reason::DISPLAY, "group"),
    quiet(reason::USER, "user"),
    used("class name").not_in_defaults(),
];
/// Those of `spatial`, which a default class can also have.
const DRAWN_TENDON: &[Attributes] = &[
    SHARED_TENDON[0],
    SHARED_TENDON[1],
    SHARED_TENDON[2],
    SHARED_TENDON[3],
    SHARED_TENDON[4],
    used("material rgba width"),
    quiet("it only matters with `capstan`", "tensionref"),
];
pub(super) static DEFAULT_TENDON: Known =
    Known::new("tendon", Status::Used, DRAWN_TENDON).as_default();
pub(super) static TENDON: Known = Known::new("tendon", Status::Used, &[]).with(&[
    known!(Known::new("spatial", Status::Used, DRAWN_TENDON).with(&[
        &TENDON_SITE,
        &TENDON_GEOM,
        &TENDON_PULLEY
    ])),
    known!(Known::new("fixed", Status::Used, SHARED_TENDON).with(&[&TENDON_JOINT])),
]);
const CAPSTAN: Attributes = attributes(Status::NotPlanned, "capstan").unless("0");
static TENDON_SITE: Known = Known::new("site", Status::Used, &[used("site"), CAPSTAN]);
static TENDON_GEOM: Known = Known::new(
    "geom",
    Status::Used,
    &[used("geom sidesite"), CAPSTAN, attributes(Status::NotPlanned, "turns")],
);
static TENDON_PULLEY: Known = Known::new("pulley", Status::Used, &[used("divisor")]);
static TENDON_JOINT: Known = Known::new("joint", Status::Used, &[used("coef joint")]);

const SHARED_FLEX: Attributes = quiet(COVERED, "flatskin group material radius rgba");
const FLEX_PARTS: &[&Known] = &[&FLEX_CONTACT, &FLEX_EDGE, &FLEX_ELASTICITY];
pub(super) static DEFAULT_FLEX: Known =
    covered("flex", &[SHARED_FLEX]).as_default().with(FLEX_PARTS);
static FLEX_CONTACT: Known = covered(
    "contact",
    &[quiet(
        COVERED,
        "activelayers adhesion adhesionside conaffinity condim contype friction gap ipc margin \
         priority selfcollide solimp solmix solref",
    )],
)
.once();
static FLEX_EDGE: Known = covered("edge", &[quiet(COVERED, "damping stiffness")]).once();
static FLEX_ELASTICITY: Known = covered(
    "elasticity",
    &[quiet(COVERED, "damping elastic2d poisson section sectionsize shear thickness yield young")],
)
.once();

pub(super) static DEFORMABLE: Known =
    Known::new("deformable", Status::Used, &[]).with(&[&FLEX, &SKIN]);
static FLEX: Known = Known::new(
    "flex",
    Status::NotPlanned,
    &[
        SHARED_FLEX,
        quiet(
            COVERED,
            "body cellcount class dim dof element elemtexcoord name node nodecoord texcoord vertex",
        ),
    ],
)
.with(FLEX_PARTS);
pub(super) static SKIN: Known = Known::new(
    "skin",
    DISPLAY,
    &[quiet(reason::DISPLAY, "face file group inflate material name rgba texcoord vertex")],
)
.with(&[&BONE]);
static BONE: Known = Known::new(
    "bone",
    DISPLAY,
    &[quiet(reason::DISPLAY, "bindpos bindquat body vertid vertweight")],
);

pub(super) static FLEXCOMP: Known = Known::new(
    "flexcomp",
    Status::NotPlanned,
    &[
        SHARED_FLEX,
        quiet(
            COVERED,
            "axisangle cellcount class count dim dof element euler file inertiabox mass mesh name \
             origin point pos quat rigid scale spacing texcoord type xyaxes zaxis",
        ),
    ],
)
.with(&[
    known!(covered("edge", &[quiet(COVERED, "damping equality solimp solref stiffness")]).once()),
    &FLEX_ELASTICITY,
    &FLEX_CONTACT,
    known!(covered("pin", &[quiet(COVERED, "grid gridrange id range")])),
    &PLUGIN,
]);

/// What nearly all sensors have.
const SHARED_SENSOR: Attributes = used("cutoff delay interp interval name noise nsample");
const COVERED_SENSOR: Attributes =
    quiet(COVERED, "cutoff delay interp interval name noise nsample user");

/// A sensor with these other attributes.
macro_rules! sensor {
    ($name:literal, $names:literal) => {
        known!(Known::new(
            $name,
            Status::Used,
            &[SHARED_SENSOR, quiet(reason::USER, "user"), used($names)]
        ))
    };
}

/// The same for one that has no effect.
macro_rules! other_sensor {
    ($name:literal, $status:expr, $names:literal) => {
        known!(Known::new($name, $status, &[COVERED_SENSOR, quiet(COVERED, $names)]))
    };
}

pub(super) static SENSOR: Known = Known::new("sensor", Status::Used, &[]).with(&[
    sensor!("touch", "site"),
    sensor!("accelerometer", "site"),
    sensor!("velocimeter", "site"),
    sensor!("gyro", "site"),
    sensor!("force", "site"),
    sensor!("torque", "site"),
    sensor!("magnetometer", "site"),
    other_sensor!("camprojection", Status::NotPlanned, "camera site"),
    sensor!("rangefinder", "camera data site"),
    sensor!("jointpos", "joint"),
    sensor!("jointvel", "joint"),
    sensor!("tendonpos", "tendon"),
    sensor!("tendonvel", "tendon"),
    sensor!("actuatorpos", "actuator"),
    sensor!("actuatorvel", "actuator"),
    sensor!("actuatorfrc", "actuator"),
    sensor!("jointactuatorfrc", "joint"),
    sensor!("tendonactuatorfrc", "tendon"),
    sensor!("ballquat", "joint"),
    sensor!("ballangvel", "joint"),
    sensor!("jointlimitpos", "joint"),
    sensor!("jointlimitvel", "joint"),
    sensor!("jointlimitfrc", "joint"),
    sensor!("tendonlimitpos", "tendon"),
    sensor!("tendonlimitvel", "tendon"),
    sensor!("tendonlimitfrc", "tendon"),
    sensor!("framepos", "objname objtype refname reftype"),
    sensor!("framequat", "objname objtype refname reftype"),
    sensor!("framexaxis", "objname objtype refname reftype"),
    sensor!("frameyaxis", "objname objtype refname reftype"),
    sensor!("framezaxis", "objname objtype refname reftype"),
    sensor!("framelinvel", "objname objtype refname reftype"),
    sensor!("frameangvel", "objname objtype refname reftype"),
    sensor!("framelinacc", "objname objtype"),
    sensor!("frameangacc", "objname objtype"),
    sensor!("subtreecom", "body"),
    sensor!("subtreelinvel", "body"),
    sensor!("subtreeangmom", "body"),
    sensor!("insidesite", "enclosed objname objtype site"),
    sensor!("distance", "body1 body2 geom1 geom2 site1 site2"),
    sensor!("normal", "body1 body2 geom1 geom2 site1 site2"),
    sensor!("fromto", "body1 body2 geom1 geom2 site1 site2"),
    sensor!("contact", "body1 body2 data geom1 geom2 num reduce site subtree1 subtree2"),
    sensor!("e_potential", ""),
    sensor!("e_kinetic", ""),
    sensor!("clock", ""),
    known!(Known::new(
        "tactile",
        Status::NotPlanned,
        &[quiet(COVERED, "cutoff delay geom interp interval mesh name nsample user")]
    )),
    known!(Known::new(
        "user",
        Status::NotPlanned,
        &[quiet(COVERED, "cutoff datatype dim name needstage noise objname objtype user")]
    )),
    known!(
        Known::new(
            "plugin",
            Status::NotPlanned,
            &[quiet(COVERED, "cutoff instance name objname objtype plugin refname reftype user")]
        )
        .with(&[&CONFIG])
    ),
]);
