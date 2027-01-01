//! The forces of the air from functions.

use super::program::Program;
use super::view::Register;

/// What a function of the aerodynamics acts along or about, in the axes of an
/// [`AeroFrame`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AeroAxis {
    /// Force to the back. In the axes of the wind it is against the motion through the air.
    Drag,
    /// Force to the right.
    Side,
    /// Force up.
    Lift,
    /// Torque that puts the right wing down.
    Roll,
    /// Torque that puts the nose up.
    Pitch,
    /// Torque that turns the nose to the right.
    Yaw,
}

/// Axes for forces or torques.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AeroFrame {
    /// Along the path through the air.
    Wind,
    /// Those of the body, turned by the angle of attack only.
    Stability,
    /// Those of the body.
    #[default]
    Body,
}

/// One force or torque, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AeroTerm {
    /// What it acts along or about.
    pub axis: AeroAxis,
    /// Where its size is.
    pub value: Register,
    /// Whether a force acts at the centre of mass, and not at the reference point.
    pub is_at_center: bool,
}

/// The aerodynamics of an aircraft.
#[derive(Clone, Debug, PartialEq)]
pub struct Aerodynamics {
    /// Computes the values.
    pub program: Program,
    /// How many of its instructions come before the forces are known. The others can read
    /// them.
    pub before_torques: usize,
    /// Runs when everything is known.
    pub after: Program,
    /// The forces and torques. Those along one axis add up.
    pub terms: Vec<AeroTerm>,
    /// The axes of the forces.
    pub force_frame: AeroFrame,
    /// The axes of the torques.
    pub torque_frame: AeroFrame,
    /// How far aft of its place the reference point is, in metres.
    pub shift: Option<Register>,
    /// Below the first angle of attack the flow is attached again, above the second it is
    /// not. In between it stays as it was.
    pub hysteresis: Option<[f64; 2]>,
}

/// Without forces. Those that are added have the axes of the wind, and torques those of the
/// body.
impl Default for Aerodynamics {
    fn default() -> Self {
        Self {
            program: Program::default(),
            before_torques: usize::MAX,
            after: Program::default(),
            terms: Vec::new(),
            force_frame: AeroFrame::Wind,
            torque_frame: AeroFrame::Body,
            shift: None,
            hysteresis: None,
        }
    }
}

impl Aerodynamics {
    /// The first thing that is wrong. `registers` is how many there are.
    pub(crate) fn check(&self, registers: usize) -> Result<(), String> {
        let values = self.terms.iter().map(|term| term.value).chain(self.shift);
        let is_within = values.into_iter().all(|register| register.index() < registers);
        if !is_within || ![&self.program, &self.after].iter().all(|one| one.is_within(registers)) {
            return Err("its aerodynamics use a register that does not exist".into());
        }
        let limits = self.hysteresis.into_iter().flatten();
        if limits.into_iter().any(|limit| !limit.is_finite()) {
            return Err("the limits of its stall must be finite".into());
        }
        Ok(())
    }

    pub(crate) fn compile(&self) -> Self {
        Self {
            program: self.program.finished(),
            before_torques: self.before_torques.min(self.program.instructions.len()),
            after: self.after.finished(),
            terms: self.terms.clone(),
            force_frame: self.force_frame,
            torque_frame: self.torque_frame,
            shift: self.shift,
            hysteresis: self.hysteresis,
        }
    }
}
