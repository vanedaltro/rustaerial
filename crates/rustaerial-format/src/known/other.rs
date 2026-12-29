//! `size`, `statistic`, `visual`, `custom`, and the sections that
//! later changes read or that are not planned.

use super::{Attributes, Known, Status, quiet, reason};

const CONTACT_CHANGE: Status = Status::Later("add-contact");
const ARMS: Status = Status::Later("add-aerial-manipulation");
const SENSORS: Status = Status::Later("add-sensors");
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
    Status::Quiet("memory is computed"),
    &[quiet(
        "memory is computed",
        "memory nconmax njmax nkey nstack nuser_actuator nuser_body nuser_cam nuser_geom \
         nuser_jnt nuser_sensor nuser_site nuser_tendon nuserdata",
    )],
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
    display("headlight", &[quiet(reason::DISPLAY, "active ambient diffuse specular")]);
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
    known!(Known::new("exclude", CONTACT_CHANGE, &[quiet(COVERED, "body1 body2 name")])),
]);
pub(super) const PAIR: Known = Known::new(
    "pair",
    CONTACT_CHANGE,
    &[
        quiet(COVERED, "class geom1 geom2 name").not_in_defaults(),
        quiet(COVERED, "adhesion condim friction gap margin solimp solref solreffriction"),
    ],
);
static PAIR_ELEMENT: Known = PAIR;

const SHARED_EQUALITY: Attributes = quiet(COVERED, "active solimp solref");
pub(super) static DEFAULT_EQUALITY: Known = covered("equality", &[SHARED_EQUALITY]).as_default();
pub(super) static EQUALITY: Known = Known::new("equality", Status::Used, &[]).with(&[
    known!(Known::new(
        "connect",
        ARMS,
        &[SHARED_EQUALITY, quiet(COVERED, "anchor body1 body2 class name site1 site2")]
    )),
    known!(Known::new(
        "weld",
        ARMS,
        &[
            SHARED_EQUALITY,
            quiet(COVERED, "anchor body1 body2 class name relpose site1 site2 torquescale")
        ]
    )),
    known!(Known::new(
        "joint",
        ARMS,
        &[SHARED_EQUALITY, quiet(COVERED, "class joint1 joint2 name polycoef")]
    )),
    known!(Known::new(
        "tendon",
        ARMS,
        &[SHARED_EQUALITY, quiet(COVERED, "class name polycoef tendon1 tendon2")]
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

const SHARED_TENDON: Attributes = quiet(
    COVERED,
    "actuatorfrclimited actuatorfrcrange armature damping frictionloss group limited margin range \
     solimpfriction solimplimit solreffriction solreflimit springlength springyield stiffness user",
);
const DRAWN_TENDON: Attributes = quiet(COVERED, "material rgba tensionref width");
pub(super) static DEFAULT_TENDON: Known =
    covered("tendon", &[SHARED_TENDON, DRAWN_TENDON]).as_default();
pub(super) static TENDON: Known = Known::new("tendon", Status::Used, &[]).with(&[
    known!(
        Known::new("spatial", ARMS, &[SHARED_TENDON, DRAWN_TENDON, quiet(COVERED, "class name")])
            .with(&[&TENDON_SITE, &TENDON_GEOM, &TENDON_PULLEY])
    ),
    known!(
        Known::new("fixed", ARMS, &[SHARED_TENDON, quiet(COVERED, "class name")])
            .with(&[&TENDON_JOINT])
    ),
]);
static TENDON_SITE: Known = covered("site", &[quiet(COVERED, "capstan site")]);
static TENDON_GEOM: Known = covered("geom", &[quiet(COVERED, "capstan geom sidesite turns")]);
static TENDON_PULLEY: Known = covered("pulley", &[quiet(COVERED, "divisor")]);
static TENDON_JOINT: Known = covered("joint", &[quiet(COVERED, "coef joint")]);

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
const SHARED_SENSOR: Attributes =
    quiet(COVERED, "cutoff delay interp interval name noise nsample user");

/// A sensor with these other attributes.
macro_rules! sensor {
    ($name:literal, $change:expr, $names:literal) => {
        known!(Known::new($name, $change, &[SHARED_SENSOR, quiet(COVERED, $names)]))
    };
}

pub(super) static SENSOR: Known = Known::new("sensor", Status::Used, &[]).with(&[
    sensor!("touch", CONTACT_CHANGE, "site"),
    sensor!("accelerometer", SENSORS, "site"),
    sensor!("velocimeter", SENSORS, "site"),
    sensor!("gyro", SENSORS, "site"),
    sensor!("force", CONTACT_CHANGE, "site"),
    sensor!("torque", CONTACT_CHANGE, "site"),
    sensor!("magnetometer", SENSORS, "site"),
    sensor!("camprojection", SENSORS, "camera site"),
    sensor!("rangefinder", SENSORS, "camera data site"),
    sensor!("jointpos", SENSORS, "joint"),
    sensor!("jointvel", SENSORS, "joint"),
    sensor!("tendonpos", ARMS, "tendon"),
    sensor!("tendonvel", ARMS, "tendon"),
    sensor!("actuatorpos", SENSORS, "actuator"),
    sensor!("actuatorvel", SENSORS, "actuator"),
    sensor!("actuatorfrc", SENSORS, "actuator"),
    sensor!("jointactuatorfrc", SENSORS, "joint"),
    sensor!("tendonactuatorfrc", ARMS, "tendon"),
    sensor!("ballquat", SENSORS, "joint"),
    sensor!("ballangvel", SENSORS, "joint"),
    sensor!("jointlimitpos", CONTACT_CHANGE, "joint"),
    sensor!("jointlimitvel", CONTACT_CHANGE, "joint"),
    sensor!("jointlimitfrc", CONTACT_CHANGE, "joint"),
    sensor!("tendonlimitpos", ARMS, "tendon"),
    sensor!("tendonlimitvel", ARMS, "tendon"),
    sensor!("tendonlimitfrc", ARMS, "tendon"),
    sensor!("framepos", SENSORS, "objname objtype refname reftype"),
    sensor!("framequat", SENSORS, "objname objtype refname reftype"),
    sensor!("framexaxis", SENSORS, "objname objtype refname reftype"),
    sensor!("frameyaxis", SENSORS, "objname objtype refname reftype"),
    sensor!("framezaxis", SENSORS, "objname objtype refname reftype"),
    sensor!("framelinvel", SENSORS, "objname objtype refname reftype"),
    sensor!("frameangvel", SENSORS, "objname objtype refname reftype"),
    sensor!("framelinacc", SENSORS, "objname objtype"),
    sensor!("frameangacc", SENSORS, "objname objtype"),
    sensor!("subtreecom", SENSORS, "body"),
    sensor!("subtreelinvel", SENSORS, "body"),
    sensor!("subtreeangmom", SENSORS, "body"),
    sensor!("insidesite", SENSORS, "enclosed objname objtype site"),
    sensor!("distance", CONTACT_CHANGE, "body1 body2 geom1 geom2 site1 site2"),
    sensor!("normal", CONTACT_CHANGE, "body1 body2 geom1 geom2 site1 site2"),
    sensor!("fromto", CONTACT_CHANGE, "body1 body2 geom1 geom2 site1 site2"),
    sensor!(
        "contact",
        CONTACT_CHANGE,
        "body1 body2 data geom1 geom2 num reduce site subtree1 subtree2"
    ),
    sensor!("e_potential", SENSORS, ""),
    sensor!("e_kinetic", SENSORS, ""),
    sensor!("clock", SENSORS, ""),
    known!(Known::new(
        "tactile",
        CONTACT_CHANGE,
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
