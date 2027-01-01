//! The units of control values, which depend on what an actuator does.

use rustaerial::model::{
    ActuatorSpec, Dynamics, JointKind, ModelBuilder, RotorCommand, TargetSpec, TendonPathSpec,
};

/// For values whose unit follows from others, such as those of a general actuator.
pub(crate) const UNKNOWN: &str = "";

/// The units of an actuator.
pub(crate) struct ForceUnits {
    pub force: &'static str,
    /// Of the input of the force, which is the control value or the activation.
    pub input: &'static str,
    pub control: &'static str,
    pub damping: &'static str,
    pub armature: &'static str,
}

impl ForceUnits {
    /// With a gear that is not 1, a force of the actuator is that before the gear.
    pub fn of_actuator(builder: &ModelBuilder, number: usize) -> Self {
        let mut units = Self {
            force: UNKNOWN,
            input: UNKNOWN,
            control: UNKNOWN,
            damping: UNKNOWN,
            armature: UNKNOWN,
        };
        let Some(spec) = builder.actuators().get(number) else { return units };
        let rotor = builder.rotors().iter().find(|rotor| rotor.actuator == number);
        let turns = is_turning(builder, spec);
        if let Some(rotor) = rotor {
            units.force = match rotor.command {
                RotorCommand::Thrust => "N",
                RotorCommand::Speed => "rad/s",
                RotorCommand::Throttle => "1",
            };
            // Its force is a command, so length and velocity mean nothing.
            units.input = input(spec, units.force, None);
        } else {
            units.force = match turns {
                Some(true) => "N*m",
                Some(false) => "N",
                None => UNKNOWN,
            };
            (units.damping, units.armature) = match turns {
                Some(true) => ("N*m*s/rad", "kg*m2"),
                Some(false) => ("N*s/m", "kg"),
                None => (UNKNOWN, UNKNOWN),
            };
            units.input = input(spec, units.force, turns);
        }
        units.control = match (spec.dynamics, units.input) {
            (Dynamics::Integrator, "N") => "N/s",
            (Dynamics::Integrator, "N*m") => "N*m/s",
            (Dynamics::Integrator, "rad") => "rad/s",
            (Dynamics::Integrator, "m") => "m/s",
            (Dynamics::Integrator, "rad/s") => "rad/s2",
            (Dynamics::Integrator, "m/s") => "m/s2",
            (Dynamics::Integrator, "1") => "1/s",
            (_, input) => input,
        };
        units
    }
}

/// Whether the actuator turns its target instead of pushing it. `None` if it does
/// both, or nothing.
pub(super) fn is_turning(builder: &ModelBuilder, spec: &ActuatorSpec) -> Option<bool> {
    match &spec.target {
        TargetSpec::Nothing => None,
        TargetSpec::Joint { body, joint, .. } => {
            let mut bodies = builder.bodies();
            let (_, body) = bodies.find(|(handle, _)| handle == body)?;
            match body.joints.get(*joint)?.kind {
                JointKind::Hinge | JointKind::Ball => Some(true),
                JointKind::Slide => Some(false),
                JointKind::Free => by_gear(&spec.gear),
            }
        }
        TargetSpec::Site { .. } => by_gear(&spec.gear),
        // It pulls contacts together.
        TargetSpec::Body(_) => Some(false),
        // A tendon can add up angles and distances, unless it goes through places.
        TargetSpec::Tendon(tendon) => {
            let path = &builder.tendons().get(*tendon)?.path;
            matches!(path, TendonPathSpec::Spatial(_)).then_some(false)
        }
    }
}

/// The first three numbers of the gear push, the others turn. A thruster also has a
/// small torque, but its force is what counts.
fn by_gear(gear: &[f64; 6]) -> Option<bool> {
    let is_zero = |part: &[f64]| part.iter().all(|value| *value == 0.0);
    match (is_zero(&gear[..3]), is_zero(&gear[3..])) {
        (true, true) => None,
        (true, false) => Some(true),
        (false, _) => Some(false),
    }
}

/// MuJoCo's `motor`, `position` and `velocity` are known by their gain and bias.
fn input(spec: &ActuatorSpec, force: &'static str, turns: Option<bool>) -> &'static str {
    let ([gain, gain_length, gain_velocity], [bias, stiffness, damping]) = (spec.gain, spec.bias);
    if (gain_length, gain_velocity) != (0.0, 0.0) || bias != 0.0 {
        UNKNOWN
    } else if (gain, stiffness, damping) == (1.0, 0.0, 0.0) {
        force
    } else if gain != 0.0 && stiffness == -gain {
        turns.map_or(UNKNOWN, |turns| if turns { "rad" } else { "m" })
    } else if gain != 0.0 && stiffness == 0.0 && damping == -gain {
        turns.map_or(UNKNOWN, |turns| if turns { "rad/s" } else { "m/s" })
    } else {
        UNKNOWN
    }
}
