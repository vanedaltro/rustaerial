//! What a copy knows about a sensor besides its reading.

use rustaerial_math::{Real, Vec3};

use crate::Sensor;

/// Steps and samples are counted up to this number, 2^24, and then begin again: 32-bit
/// numbers hold every whole number up to it. That is after more than nine hours with
/// steps of 2 ms.
pub const SENSOR_CLOCK: u32 = 1 << 24;

/// How the newest reading of a sensor came about.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SensorStatus {
    /// How many readings have arrived since the start or the last reset. A caller that
    /// remembers this number sees whether the present one is new. After 16,777,215 it
    /// goes on with 1. Zero means that nothing has arrived, and the reading is zero.
    pub samples: u32,
    /// How many steps ago it was measured: times the timestep, this is how much older it
    /// is than the state. A sensor without delay and period always has 1 here, because it
    /// measures at the start of a step. `None` if nothing has arrived.
    pub age: Option<u32>,
}

impl SensorStatus {
    pub(crate) fn new<T: Real>(
        sensor: &Sensor<T>,
        steps: u64,
        memory: impl Fn(usize) -> T,
    ) -> Self {
        let read = |at: usize| to_count(memory(sensor.memory.start + at));
        let samples = read(crate::SensorMemory::SAMPLES);
        let stamp = read(crate::SensorMemory::STAMP);
        let now = u32::try_from(steps % u64::from(SENSOR_CLOCK)).unwrap_or(0);
        let age = (now + SENSOR_CLOCK - stamp.min(SENSOR_CLOCK)) % SENSOR_CLOCK;
        Self { samples, age: (samples > 0).then_some(age) }
    }
}

/// What a user may have written instead of a count becomes the nearest one.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it saturates")]
fn to_count<T: Real>(number: T) -> u32 {
    number.to_f64() as u32
}

/// The numbers of one [`SensorFault`].
pub(crate) const FAULT_SIZE: usize = 4;

/// What is wrong with a sensor of one copy. It can change between any two steps, and stays
/// until it is changed or the copy is reset.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum SensorFault<T> {
    /// Nothing.
    #[default]
    None,
    /// New readings go on arriving, but all have the value that was measured last before
    /// the fault.
    Frozen,
    /// Nothing arrives any more, and readings on their way are lost. The last one stays.
    /// Afterwards the first new reading arrives as late as the delay of the sensor.
    Dropped,
    /// This is added to every measurement, as if the bias were larger. For x, y and z as
    /// in [`SensorErrors`](crate::SensorErrors).
    Biased(Vec3<T>),
}

impl<T: Real> SensorFault<T> {
    /// The kind, 0 to 3 in the order above, and the bias.
    pub(crate) fn to_array(self) -> [T; FAULT_SIZE] {
        let (kind, Vec3 { x, y, z }) = match self {
            Self::None => (0.0, Vec3::ZERO),
            Self::Frozen => (1.0, Vec3::ZERO),
            Self::Dropped => (2.0, Vec3::ZERO),
            Self::Biased(bias) => (3.0, bias),
        };
        [T::from_f64(kind), x, y, z]
    }

    /// A kind that does not exist counts as none.
    pub(crate) fn from_array([kind, x, y, z]: [T; FAULT_SIZE]) -> Self {
        match to_count(kind) {
            1 => Self::Frozen,
            2 => Self::Dropped,
            3 => Self::Biased(Vec3::new(x, y, z)),
            _ => Self::None,
        }
    }
}
