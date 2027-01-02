//! The model, its state, and the interface for forces.
//!
//! 1. A [`ModelBuilder`] collects [`BodySpec`]s and compiles them into a
//!    [`Model`], which never changes and can be shared.
//! 2. A [`State`] holds everything that differs between copies of a model, for
//!    one copy. Physics works on it.
//! 3. A [`BatchState`] stores the states of many copies.
//! 4. A [`ForceStage`] adds forces to the bodies and joints of one copy. The
//!    integrator runs the [`Stages`] and knows nothing about them.
//! 5. An [`Actuator`] turns a control value of the state into a force. It is part
//!    of the model, not a stage.
//! 6. A [`Rotor`], a [`Battery`] and a [`Drag`] are part of the model too. A force
//!    stage has their physics, and an actuator commands each rotor.
//! 7. A [`Shape`] can touch others. The builder chooses which ones can, a
//!    [`ShapePair`] for each two, and what holds then. The dynamics find the contacts.
//! 8. A [`Sensor`] is part of the model as well. The dynamics measure during a step, and
//!    the state holds the readings.
//! 9. An [`Equality`] holds two things together, and a [`Tendon`] is a length that depends
//!    on several joints or places. Both are part of the model. Each copy switches its
//!    equalities on and off.
//! 10. An [`Aircraft`](aircraft::Aircraft) gives a body named values and the forces that
//!     functions and tables describe.
//! 11. A [`Scene`](scene::Scene) holds what a file says about a model and the
//!     engine does not need.
//!
//! # Conventions
//!
//! As in MuJoCo: SI units; x forward, y left, z up; attitudes are quaternions
//! with the scalar first, from body to world axes. Body 0 is the world. Bodies
//! are in depth-first order, so a parent comes before its children.
//!
//! | Joint | Positions | Velocities |
//! |---|---|---|
//! | free | 3 position in the world, 4 attitude | 3 linear in world axes, 3 angular in body axes |
//! | ball | 4 attitude | 3 angular in body axes |
//! | hinge | 1 angle | 1 |
//! | slide | 1 distance | 1 |

mod actuator;
pub mod air;
pub mod aircraft;
mod batch;
mod builder;
mod contact;
mod controller;
mod equality;
mod error;
mod force;
mod mass;
mod model;
mod place;
mod propulsion;
pub mod scene;
mod sensor;
mod servo;
mod state;
mod tendon;
mod variation;

#[cfg(test)]
mod tests;

pub use actuator::{
    Actuator, ActuatorSpec, Coupling, Dynamics, Mount, MountSpec, Range, Target, TargetSpec,
};
pub use batch::{BatchState, BlockMut, BlocksMut, CopyMut, CopyRef, Lane, LaneMut};
pub use builder::{BodyHandle, BodySpec, EllipsoidSpec, JointSpec, ModelBuilder};
pub use contact::{
    Cone, ConstraintOptions, ConstraintRecord, ContactMode, ContactOverride, ContactParameters,
    ConvexMesh, ConvexPart, Dimensions, Form, FrictionLoss, FrictionMix, HeightField,
    HeightFieldSpec, JointFrictionLoss, JointLimit, Limit, MeshFace, PairSpec, Shape, ShapePair,
    ShapeSpec, Softness, SoftnessMix, Solid, Visibility, convex_hull, most_contacts_between,
};
pub use controller::{ControlLevel, Controller, ControllerSettings, ControllerSpec};
pub use equality::{
    DescribedPoses, Equality, EqualityKind, EqualityKindSpec, EqualitySpec, HeldPlace, JointPlace,
    Polynomial,
};
pub use error::{BuildError, Element, MassError, StateError};
pub use force::{
    BodyLoad, BodyMotion, ForceStage, Forces, JointLoad, RotorsMut, StageInput, StageKind, Stages,
};
pub use mass::MassProperties;
pub use model::{Body, Ellipsoid, FluidCoefficients, Integrator, Joint, JointKind, Model, Options};
pub use place::{Location, MAGNETIC_YEARS, Place};
pub use propulsion::{
    Battery, BatterySpec, BatteryState, CoefficientSpec, CurvePoint, Drag, DragSpec, Motor, Rotor,
    RotorCommand, RotorDrive, RotorSpec, RotorState, Spin,
};
pub use sensor::{
    ContactFields, ContactReading, ContactReduction, Interpolation, Mapping, RayFields,
    SENSOR_CLOCK, SLOW_PROCESSES, Sensor, SensorChain, SensorErrors, SensorFault, SensorForm,
    SensorInfo, SensorKind, SensorMemory, SensorObject, SensorObjectSpec, SensorPeriod, SensorSpec,
    SensorStatus, SensorTarget, SensorTargetKind, SensorTargetSpec, SensorTiming, SlowNoise,
    ZoneSpec,
};
pub use servo::{Bristles, DcMotor, Heat, Inputs, Law, Orientation, Pid};
pub use state::{Quantity, RandomKey, SENSOR_STREAM, State};
pub use tendon::{Drum, Tendon, TendonPart, TendonPathSpec, TendonPointSpec, TendonSpec};
pub use variation::{BatteryVariation, RotorVariation, Variation};
