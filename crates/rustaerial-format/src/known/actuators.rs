//! `actuator`, `keyframe` and `option`.

use super::{Attributes, Known, Status, attributes, other, quiet, reason, used};

const ARMS: Status = Status::Later("add-aerial-manipulation");
const COVERED: &str = "the element gives a warning";

const SDF: &str = "sdf_iterations sdf_initpoints";

pub(super) static OPTION: Known = Known::new(
    "option",
    Status::Used,
    &[
        used("timestep gravity wind density viscosity integrator actuatorgroupdisable"),
        used("cone impratio fricmix solmix o_margin o_solref o_solimp o_friction"),
        used("iterations tolerance ls_iterations ls_tolerance ccd_iterations ccd_tolerance"),
        attributes(Status::NotPlanned, "solver").unless("Newton"),
        attributes(Status::NotPlanned, "noslip_iterations").unless("0"),
        quiet("it only matters with `noslip_iterations`", "noslip_tolerance"),
        quiet("it only changes how fast MuJoCo is", "jacobian"),
        quiet("only shapes of type `sdf` use it, which have a warning", SDF),
        quiet("only sensors use it, which give their own warning", "magnetic"),
        quiet(reason::MUJOCO, "sleep_tolerance"),
    ],
)
.with(&[&FLAG]);

static FLAG: Known = Known::new(
    "flag",
    Status::Used,
    &[
        used("gravity spring damper clampctrl actuation eulerdamp"),
        used("constraint contact limit frictionloss warmstart filterparent refsafe multiccd"),
        used("override"),
        quiet("equality constraints give their own warning", "equality"),
        quiet("it only changes how fast MuJoCo is", "midphase island"),
        attributes(Status::NotPlanned, "nativeccd").unless("enable"),
        attributes(Status::NotPlanned, "diagexact ipc speculative primalnoslip").unless("disable"),
        quiet("sensors give their own warning", "sensor"),
        quiet(reason::MUJOCO, "autoreset energy fwdinv invdiscrete sleep"),
    ],
)
.once();

pub(super) static ACTUATOR: Known = Known::new("actuator", Status::Used, &[]).with(&[
    &GENERAL,
    &MOTOR,
    &POSITION,
    &VELOCITY,
    &INTVELOCITY,
    &ORIENTATION,
    &PID,
    &DAMPER,
    &CYLINDER,
    &MUSCLE,
    &ADHESION,
    &DCMOTOR,
    &PLUGIN,
]);

/// What an actuator acts on.
const TARGET: Attributes = used("name class joint jointinparent site refsite").not_in_defaults();
const TENDON: Attributes = attributes(ARMS, "tendon").not_in_defaults();
const CRANK: Attributes = attributes(Status::NotPlanned, "cranksite").not_in_defaults();
const CRANK_PARTS: Attributes =
    quiet("they only matter with `cranksite`", "slidersite").not_in_defaults();
const LENGTHS: Attributes =
    quiet("only muscles use it, which give their own warning", "lengthrange").not_in_defaults();

/// What all actuators in this change have. `group` matters because `option` can
/// turn off groups.
const COMMON: Attributes = used("ctrlrange forcelimited forcerange gear damping armature group");
const CRANK_LENGTH: Attributes = quiet("it only matters with `cranksite`", "cranklength");
const DELAY: Attributes = attributes(Status::NotPlanned, "delay").unless("0");
const SAMPLES: Attributes = quiet("they only matter with `delay`", "nsample interp");
const USER: Attributes = quiet(reason::USER, "user");

pub(super) const GENERAL: Known = Known::new(
    "general",
    Status::Used,
    &[
        TARGET,
        attributes(ARMS, "body").not_in_defaults(),
        TENDON,
        CRANK,
        CRANK_PARTS,
        LENGTHS,
        COMMON,
        CRANK_LENGTH,
        DELAY,
        SAMPLES,
        attributes(
            Status::Used,
            "ctrllimited actdim actearly actlimited actrange biasprm biastype dynprm dyntype \
             gainprm gaintype inheritrange input",
        ),
        quiet("only `pid` uses them, which gives its own warning", "ffrange velrange"),
        USER,
    ],
);

pub(super) const MOTOR: Known = Known::new(
    "motor",
    Status::Used,
    &[
        TARGET,
        TENDON,
        CRANK,
        CRANK_PARTS,
        LENGTHS,
        COMMON,
        CRANK_LENGTH,
        DELAY,
        SAMPLES,
        used("ctrllimited"),
        USER,
    ],
);

pub(super) const POSITION: Known = Known::new(
    "position",
    Status::Used,
    &[
        TARGET,
        TENDON,
        CRANK,
        CRANK_PARTS,
        LENGTHS,
        COMMON,
        CRANK_LENGTH,
        DELAY,
        SAMPLES,
        used("ctrllimited kp kv dampratio timeconst inheritrange"),
        USER,
    ],
);

pub(super) const VELOCITY: Known = Known::new(
    "velocity",
    Status::Used,
    &[
        TARGET,
        TENDON,
        CRANK,
        CRANK_PARTS,
        LENGTHS,
        COMMON,
        CRANK_LENGTH,
        DELAY,
        SAMPLES,
        used("ctrllimited kv"),
        USER,
    ],
);

pub(super) const INTVELOCITY: Known = Known::new(
    "intvelocity",
    Status::Used,
    &[
        TARGET,
        TENDON,
        CRANK,
        CRANK_PARTS,
        LENGTHS,
        COMMON,
        CRANK_LENGTH,
        DELAY,
        SAMPLES,
        used("ctrllimited actlimited actrange kp kv dampratio inheritrange"),
        USER,
    ],
);

pub(super) const DAMPER: Known = Known::new(
    "damper",
    Status::Used,
    &[
        TARGET,
        TENDON,
        CRANK,
        CRANK_PARTS,
        LENGTHS,
        COMMON,
        CRANK_LENGTH,
        DELAY,
        SAMPLES,
        used("kv"),
        USER,
    ],
);

/// The target of an actuator that gives a warning as a whole.
const COVERED_TARGET: Attributes = quiet(
    COVERED,
    "name class joint jointinparent site refsite tendon cranksite slidersite lengthrange",
)
.not_in_defaults();
const COVERED_COMMON: Attributes = quiet(
    COVERED,
    "ctrlrange ctrllimited gear damping armature cranklength delay nsample interp group user",
);

pub(super) const ORIENTATION: Known = Known::new(
    "orientation",
    ARMS,
    &[
        quiet(COVERED, "name class joint site refsite").not_in_defaults(),
        quiet(
            COVERED,
            "ctrlrange delay nsample interp group user dampratio forcelimited forcerange input kp \
             kv",
        ),
    ],
);

pub(super) const PID: Known = Known::new(
    "pid",
    ARMS,
    &[
        COVERED_TARGET,
        COVERED_COMMON,
        quiet(
            COVERED,
            "dampratio ffrange forcelimited forcerange imax inheritrange input ki kp kv posrange \
             slewmax velrange",
        ),
    ],
);

pub(super) const DCMOTOR: Known = Known::new(
    "dcmotor",
    ARMS,
    &[
        COVERED_TARGET,
        COVERED_COMMON,
        quiet(
            COVERED,
            "cogging controller inductance input lugre motorconst nominal resistance saturation \
             thermal",
        ),
    ],
);

pub(super) const ADHESION: Known = Known::new(
    "adhesion",
    ARMS,
    &[
        quiet(COVERED, "name class body").not_in_defaults(),
        quiet(COVERED, "ctrlrange delay forcelimited forcerange gain group interp nsample user"),
    ],
);

pub(super) const CYLINDER: Known = Known::new(
    "cylinder",
    Status::NotPlanned,
    &[
        COVERED_TARGET,
        COVERED_COMMON,
        quiet(COVERED, "area bias diameter forcelimited forcerange timeconst"),
    ],
);

pub(super) const MUSCLE: Known = Known::new(
    "muscle",
    Status::NotPlanned,
    &[
        quiet(
            COVERED,
            "name class joint jointinparent tendon cranksite slidersite lengthrange tausmooth",
        )
        .not_in_defaults(),
        COVERED_COMMON,
        quiet(
            COVERED,
            "force forcelimited forcerange fpmax fvmax lmax lmin range scale timeconst vmax",
        ),
    ],
);

static PLUGIN: Known = Known::new(
    "plugin",
    Status::NotPlanned,
    &[quiet(
        COVERED,
        "plugin instance name class joint jointinparent site tendon cranksite slidersite \
         lengthrange ctrlrange ctrllimited gear damping armature cranklength delay nsample interp \
         group user actdim actearly actlimited actrange dynprm dyntype forcelimited forcerange",
    )],
)
.with(&[&other::CONFIG]);

pub(super) static KEYFRAME: Known = Known::new("keyframe", Status::Used, &[]).with(&[&KEY]);

static KEY: Known = Known::new(
    "key",
    Status::Used,
    &[
        used("name time qpos qvel act ctrl"),
        quiet("bodies with `mocap` give their own warning", "mpos mquat"),
        quiet("soft bodies give their own warning", "plastic"),
    ],
);
