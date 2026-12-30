//! `joint`.

use super::{Known, Status, attributes, quiet, reason, used};

const CONTACT: Status = Status::Later("add-contact");

pub(super) const JOINT: Known = Known::new(
    "joint",
    Status::Used,
    &[
        used("name class").not_in_defaults(),
        used("type pos axis ref springref armature stiffness damping limited range"),
        used("springdamper actuatorfrclimited actuatorfrcrange"),
        attributes(CONTACT, "frictionloss").unless("0"),
        quiet("it only matters with `range`", "margin solreflimit solimplimit"),
        quiet("it only matters with `frictionloss`", "solreffriction solimpfriction"),
        attributes(Status::NotPlanned, "actuatorgravcomp").unless("false"),
        attributes(Status::NotPlanned, "springyield").unless("0"),
        quiet(reason::DISPLAY, "group"),
        quiet(reason::USER, "user"),
    ],
);
pub(super) static JOINT_IN_BODY: Known = JOINT;
