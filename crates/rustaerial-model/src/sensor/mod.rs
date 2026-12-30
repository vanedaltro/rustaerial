//! Sensors: what they measure, how they err, and what a copy remembers of them.
//!
//! This module only describes. The dynamics measure during a step and apply the errors.

mod check;
mod compiled;
mod kind;
mod settings;
mod status;
mod target;
#[cfg(test)]
pub(crate) mod tests;

pub(crate) use check::{check_sensor, check_sizes_of_all};
pub(crate) use compiled::add_sensor;
pub use compiled::{
    Mapping, SLOW_PROCESSES, Sensor, SensorChain, SensorMemory, SensorObject, SensorPeriod,
    SensorTarget, SlowNoise,
};
pub use kind::{
    ContactFields, ContactReading, ContactReduction, RayFields, SensorForm, SensorInfo, SensorKind,
    SensorTargetKind,
};
pub use settings::{
    Interpolation, SensorErrors, SensorObjectSpec, SensorSpec, SensorTargetSpec, SensorTiming,
    ZoneSpec,
};
pub(crate) use status::FAULT_SIZE;
pub use status::{SENSOR_CLOCK, SensorFault, SensorStatus};
pub(crate) use target::check_target;
