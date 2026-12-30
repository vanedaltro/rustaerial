//! `compiler`.

use super::{Known, Status, attributes, quiet, reason, used};

pub(super) static COMPILER: Known = Known::new(
    "compiler",
    Status::Used,
    &[
        used("angle eulerseq autolimits boundmass boundinertia balanceinertia coordinate"),
        used(
            "assetdir meshdir texturedir strippath inertiafromgeom inertiagrouprange settotalmass \
             alignfree fitaabb discardvisual fusestatic",
        ),
        attributes(Status::NotPlanned, "conflict").unless("warning"),
        quiet(reason::MUJOCO, "passthrough savecanonical savecompiled saveinertial usethread"),
    ],
)
.with(&[&LENGTHRANGE]);

static LENGTHRANGE: Known = Known::new(
    "lengthrange",
    Status::Quiet("it only matters for muscles, which give their own warning"),
    &[quiet(
        "the element has no effect",
        "accel interval inttotal maxforce mode timeconst timestep tolrange useexisting uselimit",
    )],
)
.once();
