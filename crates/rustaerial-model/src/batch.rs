//! Storage for the states of many copies.
//!
//! Each quantity is one array. Copies are grouped in blocks, and within a block
//! the copy is the last index:
//!
//! ```text
//! array[(block * size + element) * width + lane]
//!     copy = block * width + lane
//! ```
//!
//! A width of 8 lets a processor load one element of 8 copies at once, keeps a
//! copy within few cache lines, and lets threads work on different blocks
//! without unsafe code. A width of all copies gives one plain table of elements
//! by copies.

use std::iter::FusedIterator;

use rustaerial_math::{Real, SpatialForce, Vec3};

use crate::state::{FORCE_SIZE, check_sizes};
use crate::{
    Battery, BatteryState, BatteryVariation, ConstraintRecord, HeldPlace, MassProperties, Model,
    Quantity, RandomKey, RotorState, Sensor, SensorFault, SensorStatus, State, StateError,
    Variation,
};

const N: usize = Quantity::COUNT;

/// The states of many copies of a model, in one array for each quantity.
///
/// Element `e` of copy `c` of a quantity with `size` numbers is at
///
/// ```text
/// (c / width * size + e) * width + c % width
/// ```
///
/// The last block may have lanes without a copy. They hold the starting state
/// and mean nothing.
///
/// # On a GPU
///
/// All arrays have the same formula and the same number type. So any of them can
/// be put one after the other into one buffer, and a shader needs only the
/// offset and size of each. WebGPU guarantees no more than 8 storage buffers.
#[derive(Clone, Debug, PartialEq)]
pub struct BatchState<T> {
    copies: usize,
    width: usize,
    sizes: [usize; N],
    arrays: [Vec<T>; N],
    steps: Vec<u64>,
    seed: u64,
}

/// No copies. It takes no memory, so it can stand in while the real states are
/// elsewhere.
impl<T> Default for BatchState<T> {
    fn default() -> Self {
        let arrays = [const { Vec::new() }; N];
        Self { copies: 0, width: 1, sizes: [0; N], arrays, steps: Vec::new(), seed: 0 }
    }
}

impl<T: Real> BatchState<T> {
    /// The usual number of copies in a block. Fills a 512-bit register in 64 bit.
    pub const DEFAULT_WIDTH: usize = 8;

    /// This many copies in the starting state, in blocks of
    /// [`DEFAULT_WIDTH`](Self::DEFAULT_WIDTH).
    ///
    /// # Errors
    ///
    /// When there is no memory for so many.
    pub fn new(model: &Model<T>, copies: usize) -> Result<Self, StateError> {
        Self::with_width(model, copies, Self::DEFAULT_WIDTH)
    }

    /// The same with another number of copies in a block, at least 1 and at most
    /// all.
    ///
    /// # Errors
    ///
    /// When there is no memory for so many, or more than random numbers can tell
    /// apart, 2^32.
    pub fn with_width(model: &Model<T>, copies: usize, width: usize) -> Result<Self, StateError> {
        let start = State::new(model);
        let sizes = model.state_sizes;
        let width = width.clamp(1, copies.max(1));
        let blocks = copies.div_ceil(width);
        let too_many = StateError::TooManyCopies { copies };
        let lanes = blocks.checked_mul(width).ok_or(too_many)?;
        u32::try_from(lanes).map_err(|_| too_many)?;
        let mut arrays = [const { Vec::new() }; N];
        for (array, size) in arrays.iter_mut().zip(sizes) {
            *array = zeros(size.checked_mul(lanes).ok_or(too_many)?).ok_or(too_many)?;
        }
        let steps = zeros(lanes).ok_or(too_many)?;
        // As if every lane had a copy, so that the spare ones are valid too.
        let mut batch = Self { copies: lanes, width, sizes, arrays, steps, seed: 0 };
        for copy in 0..lanes {
            batch.store(copy, &start)?;
        }
        batch.copies = copies;
        Ok(batch)
    }

    /// The number of copies.
    #[must_use]
    pub fn copies(&self) -> usize {
        self.copies
    }

    /// Whether the states have the sizes of this model. Another model can have the
    /// same sizes, which this does not notice.
    ///
    /// # Errors
    ///
    /// [`StateError::WrongSize`] with the first quantity that differs.
    pub fn check(&self, model: &Model<T>) -> Result<(), StateError> {
        check_sizes(&model.state_sizes, &self.sizes)
    }

    /// The number of copies in a block.
    #[must_use]
    pub fn width(&self) -> usize {
        self.width
    }

    /// The seed of all random numbers, 0 at first.
    #[must_use]
    pub fn seed(&self) -> u64 {
        self.seed
    }

    /// Changes the seed of all random numbers.
    pub fn set_seed(&mut self, seed: u64) {
        self.seed = seed;
    }

    /// How many numbers of a quantity each copy has.
    #[must_use]
    pub fn size(&self, quantity: Quantity) -> usize {
        self.sizes[quantity as usize]
    }

    /// The whole array of a quantity.
    #[must_use]
    pub fn array(&self, quantity: Quantity) -> &[T] {
        &self.arrays[quantity as usize]
    }

    /// The whole array of a quantity, to change it. What is written is not
    /// checked. Masses must pass [`MassProperties::check`] and have an attitude of
    /// length one, otherwise the motion is wrong without a failure.
    pub fn array_mut(&mut self, quantity: Quantity) -> &mut [T] {
        &mut self.arrays[quantity as usize]
    }

    /// Writes a quantity of all copies as a plain table, for programs that want one: the
    /// numbers of copy 0, then those of copy 1, and so on. For example
    /// [`Quantity::SensorValues`] gives what a policy sees. [`array`](Self::array) gives the
    /// same numbers in blocks, without any copying.
    ///
    /// # Errors
    ///
    /// [`StateError::WrongSize`] if `table` does not have [`size`](Self::size) times
    /// [`copies`](Self::copies) numbers. It does not change then.
    pub fn write_table(&self, quantity: Quantity, table: &mut [T]) -> Result<(), StateError> {
        let size = self.size(quantity);
        let (expected, found) = (size * self.copies, table.len());
        if expected != found {
            return Err(StateError::WrongSize { quantity, expected, found });
        }
        if size == 0 {
            return Ok(());
        }
        let blocks = self.array(quantity).chunks_exact(size * self.width);
        for (block, rows) in blocks.zip(table.chunks_mut(size * self.width)) {
            for (lane, row) in rows.chunks_exact_mut(size).enumerate() {
                for (number, lanes) in row.iter_mut().zip(block.chunks_exact(self.width)) {
                    *number = lanes[lane];
                }
            }
        }
        Ok(())
    }

    /// The steps made, one number for each lane of each block.
    #[must_use]
    pub fn steps(&self) -> &[u64] {
        &self.steps
    }

    /// The steps made, to change them.
    pub fn steps_mut(&mut self) -> &mut [u64] {
        &mut self.steps
    }

    /// A view of one copy.
    #[must_use]
    pub fn copy(&self, copy: usize) -> Option<CopyRef<'_, T>> {
        let steps = self.steps[..].get(copy).filter(|_| copy < self.copies)?;
        let (block, lane) = (copy / self.width, copy % self.width);
        let lanes = std::array::from_fn(|q| {
            let start = block * self.sizes[q] * self.width;
            let end = start + self.sizes[q] * self.width;
            Lane::new(&self.arrays[q][start..end], lane, self.width)
        });
        Some(CopyRef { lanes, steps: *steps, key: key(self.seed, copy) })
    }

    /// A view of one copy, to change it.
    pub fn copy_mut(&mut self, copy: usize) -> Option<CopyMut<'_, T>> {
        let steps = self.steps[..].get_mut(copy).filter(|_| copy < self.copies)?;
        let (block, lane, width) = (copy / self.width, copy % self.width, self.width);
        let mut sizes = self.sizes.into_iter();
        let lanes = self.arrays.each_mut().map(|array| {
            let length = sizes.next().unwrap_or_default() * width;
            LaneMut::new(&mut array[block * length..][..length], lane, width)
        });
        Some(CopyMut { lanes, steps, key: key(self.seed, copy) })
    }

    /// Reads one copy into `state`. Allocates only if `state` was smaller.
    ///
    /// # Errors
    ///
    /// When there is no such copy.
    pub fn load(&self, copy: usize, state: &mut State<T>) -> Result<(), StateError> {
        let view = self.copy(copy).ok_or(StateError::NoSuchCopy { copy, copies: self.copies })?;
        view.load(state);
        Ok(())
    }

    /// Writes `state` into one copy. The seed stays that of the batch.
    ///
    /// # Errors
    ///
    /// When there is no such copy, and as [`CopyMut::store`].
    pub fn store(&mut self, copy: usize, state: &State<T>) -> Result<(), StateError> {
        let copies = self.copies;
        self.copy_mut(copy).ok_or(StateError::NoSuchCopy { copy, copies })?.store(state)
    }

    /// All blocks, for example to share them among threads.
    pub fn blocks_mut(&mut self) -> BlocksMut<'_, T> {
        BlocksMut {
            next_copy: 0,
            copies: self.copies,
            width: self.width,
            sizes: self.sizes,
            arrays: self.arrays.each_mut().map(Vec::as_mut_slice),
            steps: &mut self.steps,
            seed: self.seed,
        }
    }
}

/// [`BatchState::with_width`] made sure that the number fits.
#[allow(clippy::cast_possible_truncation, reason = "the number is small enough")]
fn key(seed: u64, copy: usize) -> RandomKey {
    RandomKey { seed, copy: copy as u32 }
}

/// `None` when there is no memory.
fn zeros<U: Clone + Default>(length: usize) -> Option<Vec<U>> {
    let mut list = Vec::new();
    list.try_reserve_exact(length).ok()?;
    list.resize(length, U::default());
    Some(list)
}

/// The blocks of a [`BatchState`].
#[derive(Debug)]
pub struct BlocksMut<'a, T> {
    next_copy: usize,
    copies: usize,
    width: usize,
    sizes: [usize; N],
    arrays: [&'a mut [T]; N],
    steps: &'a mut [u64],
    seed: u64,
}

impl<T: Real> BlocksMut<'_, T> {
    /// How many copies are in the blocks that are left.
    #[must_use]
    pub fn copies(&self) -> usize {
        self.copies - self.next_copy
    }

    /// The next `blocks` blocks, or all if there are fewer, and those after them.
    #[must_use]
    pub fn split_at(mut self, blocks: usize) -> (Self, Self) {
        let blocks = blocks.min(self.len());
        let middle = self.next_copy + (blocks * self.width).min(self.copies());
        let first = BlocksMut {
            copies: middle,
            arrays: std::array::from_fn(|q| {
                let numbers = blocks * self.sizes[q] * self.width;
                self.arrays[q].split_off_mut(..numbers).unwrap_or_default()
            }),
            steps: self.steps.split_off_mut(..blocks * self.width).unwrap_or_default(),
            ..self
        };
        self.next_copy = middle;
        (first, self)
    }
}

impl<'a, T: Real> Iterator for BlocksMut<'a, T> {
    type Item = BlockMut<'a, T>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.next_copy >= self.copies {
            return None;
        }
        let arrays = std::array::from_fn(|q| {
            self.arrays[q].split_off_mut(..self.sizes[q] * self.width).unwrap_or_default()
        });
        let block = BlockMut {
            first_copy: self.next_copy,
            copies: self.width.min(self.copies - self.next_copy),
            width: self.width,
            arrays,
            steps: self.steps.split_off_mut(..self.width).unwrap_or_default(),
            seed: self.seed,
        };
        self.next_copy += block.copies;
        Some(block)
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let left = (self.copies - self.next_copy).div_ceil(self.width);
        (left, Some(left))
    }
}

impl<T: Real> ExactSizeIterator for BlocksMut<'_, T> {}
impl<T: Real> FusedIterator for BlocksMut<'_, T> {}

/// Some copies whose numbers lie together. Different blocks can be changed by
/// different threads.
#[derive(Debug)]
pub struct BlockMut<'a, T> {
    first_copy: usize,
    copies: usize,
    width: usize,
    arrays: [&'a mut [T]; N],
    steps: &'a mut [u64],
    seed: u64,
}

impl<T: Real> BlockMut<'_, T> {
    /// The number of its first copy in the batch.
    #[must_use]
    pub fn first_copy(&self) -> usize {
        self.first_copy
    }

    /// How many copies it has. The last block may have fewer than the others.
    #[must_use]
    pub fn copies(&self) -> usize {
        self.copies
    }

    /// A view of a copy, counted from the first of this block, to change it.
    pub fn copy_mut(&mut self, lane: usize) -> Option<CopyMut<'_, T>> {
        let steps = self.steps.get_mut(lane).filter(|_| lane < self.copies)?;
        let (width, key) = (self.width, key(self.seed, self.first_copy + lane));
        let lanes = self.arrays.each_mut().map(|array| LaneMut::new(array, lane, width));
        Some(CopyMut { lanes, steps, key })
    }
}

/// The numbers of one quantity of one copy.
#[derive(Clone, Copy, Debug)]
pub struct Lane<'a, T> {
    /// Starts at the first number.
    data: &'a [T],
    stride: usize,
}

impl<'a, T: Real> Lane<'a, T> {
    fn new(block: &'a [T], lane: usize, stride: usize) -> Self {
        // A quantity without numbers has an empty block.
        Self { data: block.get(lane..).unwrap_or_default(), stride }
    }

    /// How many numbers there are.
    #[inline]
    #[must_use]
    pub fn len(self) -> usize {
        // Many models have no rotors, and a division takes time.
        if self.data.is_empty() { 0 } else { self.data.len().div_ceil(self.stride) }
    }

    /// Whether there are none.
    #[must_use]
    pub fn is_empty(self) -> bool {
        self.data.is_empty()
    }

    /// One of the numbers.
    #[inline]
    #[must_use]
    pub fn get(self, index: usize) -> Option<T> {
        self.data.get(index.checked_mul(self.stride)?).copied()
    }

    /// All of them.
    #[inline]
    pub fn iter(self) -> impl ExactSizeIterator<Item = T> + 'a {
        self.data.iter().step_by(self.stride).copied()
    }

    /// Group `index` of `SIZE` numbers each.
    fn group<const SIZE: usize>(self, index: usize) -> Option<[T; SIZE]> {
        let first = index.checked_mul(SIZE)?;
        // The last number is there, so all are.
        self.get(first.checked_add(SIZE - 1)?)?;
        Some(std::array::from_fn(|i| self.data[(first + i) * self.stride]))
    }

    #[inline]
    fn groups<const SIZE: usize>(self) -> impl Iterator<Item = [T; SIZE]> + 'a {
        (0..self.len() / SIZE).filter_map(move |index| self.group(index))
    }
}

/// The numbers of one quantity of one copy, to change them.
#[derive(Debug)]
pub struct LaneMut<'a, T> {
    data: &'a mut [T],
    stride: usize,
}

impl<'a, T: Real> LaneMut<'a, T> {
    fn new(block: &'a mut [T], lane: usize, stride: usize) -> Self {
        Self { data: block.get_mut(lane..).unwrap_or_default(), stride }
    }

    /// The same numbers, only to read.
    #[inline]
    #[must_use]
    pub fn as_ref(&self) -> Lane<'_, T> {
        Lane { data: self.data, stride: self.stride }
    }

    /// One of the numbers.
    #[inline]
    #[must_use]
    pub fn get_mut(&mut self, index: usize) -> Option<&mut T> {
        self.data.get_mut(index.checked_mul(self.stride)?)
    }

    /// All of them.
    #[inline]
    pub fn iter_mut(&mut self) -> impl ExactSizeIterator<Item = &mut T> {
        self.data.iter_mut().step_by(self.stride)
    }

    /// Writes numbers from `first` on, as far as both reach.
    fn write(&mut self, first: usize, values: impl IntoIterator<Item = T>) {
        for (slot, value) in self.iter_mut().skip(first).zip(values) {
            *slot = value;
        }
    }
}

/// One copy of a [`BatchState`].
#[derive(Clone, Copy, Debug)]
pub struct CopyRef<'a, T> {
    lanes: [Lane<'a, T>; N],
    steps: u64,
    key: RandomKey,
}

impl<'a, T: Real> CopyRef<'a, T> {
    /// The numbers of a quantity.
    #[inline]
    #[must_use]
    pub fn quantity(&self, quantity: Quantity) -> Lane<'a, T> {
        self.lanes[quantity as usize]
    }

    /// The time in seconds.
    #[must_use]
    pub fn time(&self) -> T {
        self.quantity(Quantity::Time).get(0).unwrap_or_default()
    }

    /// The number of steps made.
    #[must_use]
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// The positions of all joints.
    #[must_use]
    pub fn positions(&self) -> Lane<'a, T> {
        self.quantity(Quantity::Positions)
    }

    /// The velocities of all joints.
    #[must_use]
    pub fn velocities(&self) -> Lane<'a, T> {
        self.quantity(Quantity::Velocities)
    }

    /// The internal states of actuators.
    #[must_use]
    pub fn activations(&self) -> Lane<'a, T> {
        self.quantity(Quantity::Activations)
    }

    /// The control value of each actuator.
    #[must_use]
    pub fn controls(&self) -> Lane<'a, T> {
        self.quantity(Quantity::Controls)
    }

    /// The applied force for each velocity.
    #[must_use]
    pub fn joint_forces(&self) -> Lane<'a, T> {
        self.quantity(Quantity::JointForces)
    }

    /// The force applied to a body at its centre of mass, in world axes.
    #[must_use]
    pub fn body_force(&self, body: usize) -> Option<SpatialForce<T>> {
        self.quantity(Quantity::BodyForces).group(body).map(force_from_array)
    }

    /// The mass of a body.
    #[must_use]
    pub fn mass(&self, body: usize) -> Option<MassProperties<T>> {
        self.quantity(Quantity::Masses).group(body).map(MassProperties::from_array)
    }

    /// The speed and health of a rotor.
    #[must_use]
    pub fn rotor(&self, rotor: usize) -> Option<RotorState<T>> {
        self.quantity(Quantity::Rotors).group(rotor).map(RotorState::from_array)
    }

    /// The charge, voltage and current of a battery.
    #[must_use]
    pub fn battery(&self, battery: usize) -> Option<BatteryState<T>> {
        self.quantity(Quantity::Batteries).group(battery).map(BatteryState::from_array)
    }

    /// The battery that this copy has, which its [`Variation`] makes
    /// different from that of the model.
    #[must_use]
    pub fn varied_battery(&self, model: &Model<T>, battery: usize) -> Option<Battery<T>> {
        let first = Variation::places(model)[1];
        let numbers = self.quantity(Quantity::Variation).iter().skip(first);
        let mut numbers = numbers.skip(battery * 3);
        let factors = [numbers.next()?, numbers.next()?, numbers.next()?];
        Some(BatteryVariation::from_array(factors).of(model.batteries().get(battery)?))
    }

    /// What it remembers of its contacts and of the solver, as in [`State::record`].
    #[must_use]
    pub fn record(&self) -> Option<ConstraintRecord> {
        self.quantity(Quantity::Record).group(0).map(ConstraintRecord::from_array::<T>)
    }

    /// The readings of all sensors. Each has its part, [`Sensor::values`].
    #[must_use]
    pub fn sensor_values(&self) -> Lane<'a, T> {
        self.quantity(Quantity::SensorValues)
    }

    /// How the reading of a sensor of the model came about.
    #[must_use]
    pub fn sensor_status(&self, sensor: &Sensor<T>) -> SensorStatus {
        let memory = self.quantity(Quantity::SensorMemory);
        SensorStatus::new(sensor, self.steps, |at| memory.get(at).unwrap_or_default())
    }

    /// What is wrong with a sensor.
    #[must_use]
    pub fn sensor_fault(&self, sensor: usize) -> Option<SensorFault<T>> {
        self.quantity(Quantity::SensorFaults).group(sensor).map(SensorFault::from_array)
    }

    /// Whether an equality holds. `None` if there are fewer.
    #[must_use]
    pub fn equality(&self, equality: usize) -> Option<bool> {
        self.quantity(Quantity::Equalities).get(equality).map(|number| number != T::ZERO)
    }

    /// Where an equality holds its second body. `None` if there are fewer.
    #[must_use]
    pub fn held_place(&self, equality: usize) -> Option<HeldPlace<T>> {
        self.quantity(Quantity::HeldPlaces).group(equality).map(HeldPlace::from_array)
    }

    /// Reads everything into `state`. Allocates only if `state` was smaller.
    pub fn load(&self, state: &mut State<T>) {
        let State {
            time,
            time_carry,
            steps,
            key,
            positions,
            velocities,
            activations,
            controls,
            joint_forces,
            body_forces,
            masses,
            rotors,
            batteries,
            warm_start,
            record,
            sensor_values,
            sensor_memory,
            sensor_faults,
            variation,
            equalities,
            held_places,
            properties,
            air,
        } = state;
        *time = self.time();
        *time_carry = self.quantity(Quantity::TimeCarry).get(0).unwrap_or_default();
        *steps = self.steps;
        *key = self.key;
        refill(positions, self.positions().iter());
        refill(velocities, self.velocities().iter());
        refill(activations, self.activations().iter());
        refill(controls, self.controls().iter());
        refill(joint_forces, self.joint_forces().iter());
        refill(body_forces, self.quantity(Quantity::BodyForces).groups().map(force_from_array));
        refill(masses, self.quantity(Quantity::Masses).groups().map(MassProperties::from_array));
        refill(rotors, self.quantity(Quantity::Rotors).groups().map(RotorState::from_array));
        refill(
            batteries,
            self.quantity(Quantity::Batteries).groups().map(BatteryState::from_array),
        );
        refill(warm_start, self.quantity(Quantity::WarmStart).iter());
        *record = self.record();
        // Even empty lists take time that a model without sensors should not pay.
        let faults = self.quantity(Quantity::SensorFaults);
        if faults.len() + sensor_faults.len() > 0 {
            refill(sensor_values, self.sensor_values().iter());
            refill(sensor_memory, self.quantity(Quantity::SensorMemory).iter());
            refill(sensor_faults, faults.groups().map(SensorFault::from_array));
        }
        let numbers = self.quantity(Quantity::Variation);
        let counts = [rotors.len(), batteries.len(), sensor_faults.len()];
        variation.read(numbers.iter(), numbers.len(), counts);
        let active = self.quantity(Quantity::Equalities);
        if active.len() + equalities.len() > 0 {
            refill(equalities, active.iter().map(|number| number != T::ZERO));
            let places = self.quantity(Quantity::HeldPlaces).groups();
            refill(held_places, places.map(HeldPlace::from_array));
        }
        let numbers = self.quantity(Quantity::Properties);
        if numbers.len() + properties.len() > 0 {
            refill(properties, numbers.iter());
        }
        let numbers = self.quantity(Quantity::Air);
        if numbers.len() + air.len() > 0 {
            refill(air, numbers.iter());
        }
    }
}

/// One copy of a [`BatchState`], to change it.
#[derive(Debug)]
pub struct CopyMut<'a, T> {
    lanes: [LaneMut<'a, T>; N],
    steps: &'a mut u64,
    key: RandomKey,
}

impl<'a, T: Real> CopyMut<'a, T> {
    /// The same copy, only to read.
    #[inline]
    #[must_use]
    pub fn as_ref(&self) -> CopyRef<'_, T> {
        let lanes = self.lanes.each_ref().map(LaneMut::as_ref);
        CopyRef { lanes, steps: *self.steps, key: self.key }
    }

    /// The numbers of a quantity. What is written is not checked, as in
    /// [`BatchState::array_mut`].
    #[inline]
    #[must_use]
    pub fn quantity_mut(&mut self, quantity: Quantity) -> &mut LaneMut<'a, T> {
        &mut self.lanes[quantity as usize]
    }

    /// The positions of all joints.
    #[must_use]
    pub fn positions_mut(&mut self) -> &mut LaneMut<'a, T> {
        self.quantity_mut(Quantity::Positions)
    }

    /// The velocities of all joints.
    #[must_use]
    pub fn velocities_mut(&mut self) -> &mut LaneMut<'a, T> {
        self.quantity_mut(Quantity::Velocities)
    }

    /// The internal states of actuators.
    #[must_use]
    pub fn activations_mut(&mut self) -> &mut LaneMut<'a, T> {
        self.quantity_mut(Quantity::Activations)
    }

    /// The control value of each actuator. They stay until changed.
    #[must_use]
    pub fn controls_mut(&mut self) -> &mut LaneMut<'a, T> {
        self.quantity_mut(Quantity::Controls)
    }

    /// The applied force for each velocity.
    #[must_use]
    pub fn joint_forces_mut(&mut self) -> &mut LaneMut<'a, T> {
        self.quantity_mut(Quantity::JointForces)
    }

    /// Applies a force to a body at its centre of mass, in world axes. It stays
    /// until changed.
    ///
    /// # Errors
    ///
    /// When there is no such body.
    pub fn set_body_force(
        &mut self,
        body: usize,
        force: SpatialForce<T>,
    ) -> Result<(), StateError> {
        self.write_body(Quantity::BodyForces, body, force_to_array(force))
    }

    /// Changes the mass of a body. Its velocity stays the same.
    ///
    /// The attitude of the principal axes gets length one.
    ///
    /// # Errors
    ///
    /// When there is no such body, or no body can have this mass.
    pub fn set_mass(&mut self, body: usize, mass: &MassProperties<T>) -> Result<(), StateError> {
        self.check_mass(mass)?;
        self.write_body(Quantity::Masses, body, mass.with_unit_attitude().to_array())
    }

    /// A state does not know which body is an aircraft, only that there is one.
    fn check_mass(&self, mass: &MassProperties<T>) -> Result<(), StateError> {
        let has_aircraft = !self.as_ref().quantity(Quantity::Properties).is_empty();
        let checked = if has_aircraft { mass.check_estimate() } else { mass.check() };
        checked.map_err(StateError::Mass)
    }

    /// Changes the speed and health of a rotor, for example to let it fail.
    ///
    /// # Errors
    ///
    /// When there is no such rotor.
    pub fn set_rotor(&mut self, rotor: usize, state: &RotorState<T>) -> Result<(), StateError> {
        self.write_group(Quantity::Rotors, rotor, state.to_array())
            .map_err(|rotors| StateError::NoSuchRotor { rotor, rotors })
    }

    /// Changes the charge of a battery. The next step replaces voltage and current.
    ///
    /// # Errors
    ///
    /// When there is no such battery.
    pub fn set_battery(
        &mut self,
        battery: usize,
        state: &BatteryState<T>,
    ) -> Result<(), StateError> {
        self.write_group(Quantity::Batteries, battery, state.to_array())
            .map_err(|batteries| StateError::NoSuchBattery { battery, batteries })
    }

    /// Lets a sensor fail from the next step on, or work again with
    /// [`SensorFault::None`].
    ///
    /// # Errors
    ///
    /// When there is no such sensor.
    pub fn set_sensor_fault(
        &mut self,
        sensor: usize,
        fault: SensorFault<T>,
    ) -> Result<(), StateError> {
        self.write_group(Quantity::SensorFaults, sensor, fault.to_array())
            .map_err(|sensors| StateError::NoSuchSensor { sensor, sensors })
    }

    /// Switches an equality on or off. It holds from the next step on, or does nothing. If the
    /// places that it holds together are apart then, it pulls them to each other as fast as its
    /// softness says.
    ///
    /// # Errors
    ///
    /// When there is no such equality.
    pub fn set_equality(&mut self, equality: usize, is_active: bool) -> Result<(), StateError> {
        let number = if is_active { T::ONE } else { T::ZERO };
        self.write_group(Quantity::Equalities, equality, [number])
            .map_err(|equalities| StateError::NoSuchEquality { equality, equalities })
    }

    /// Changes where an equality holds its second body. The attitude gets length one. To hold
    /// bodies where they are now, `rustaerial_sim::Simulation::attach` finds the place.
    ///
    /// # Errors
    ///
    /// When there is no such equality.
    pub fn set_held_place(
        &mut self,
        equality: usize,
        place: &HeldPlace<T>,
    ) -> Result<(), StateError> {
        let numbers = place.with_unit_attitude().to_array();
        self.write_group(Quantity::HeldPlaces, equality, numbers)
            .map_err(|equalities| StateError::NoSuchEquality { equality, equalities })
    }

    /// Writes everything from `state`, except its random key: that belongs to the
    /// place in the batch. The attitudes of the principal axes get length one, as
    /// in [`set_mass`](Self::set_mass).
    ///
    /// # Errors
    ///
    /// When the state has other sizes, no body can have one of its masses, or a factor of
    /// its [`Variation`] is not above zero. Nothing is changed then.
    pub fn store(&mut self, state: &State<T>) -> Result<(), StateError> {
        self.check(state)?;
        state.masses.iter().try_for_each(|mass| self.check_mass(mass))?;
        if !state.variation.is_possible() {
            return Err(StateError::Variation);
        }
        self.write_motion(state);
        let State { controls, joint_forces, body_forces, masses, sensor_faults, .. } = state;
        self.controls_mut().write(0, controls.iter().copied());
        self.joint_forces_mut().write(0, joint_forces.iter().copied());
        let forces = body_forces.iter().copied().flat_map(force_to_array);
        self.quantity_mut(Quantity::BodyForces).write(0, forces);
        let masses = masses.iter().flat_map(|mass| mass.with_unit_attitude().to_array());
        self.quantity_mut(Quantity::Masses).write(0, masses);
        let faults = sensor_faults.iter().flat_map(|fault| fault.to_array());
        self.quantity_mut(Quantity::SensorFaults).write(0, faults);
        self.quantity_mut(Quantity::Variation).write(0, state.variation.numbers());
        let active = state.equalities.iter().map(|&on| if on { T::ONE } else { T::ZERO });
        self.quantity_mut(Quantity::Equalities).write(0, active);
        let places = state.held_places.iter();
        let places = places.flat_map(|place| place.with_unit_attitude().to_array());
        self.quantity_mut(Quantity::HeldPlaces).write(0, places);
        Ok(())
    }

    /// Writes what a step changes: time, positions, velocities, activations, rotors,
    /// batteries, the start of the solver, the record of the constraints, the readings
    /// and the memory of sensors, and the numbers of aircraft.
    /// Faster than [`store`](Self::store) if the state came from this copy.
    ///
    /// # Errors
    ///
    /// When the state has other sizes. Nothing is changed then.
    pub fn store_motion(&mut self, state: &State<T>) -> Result<(), StateError> {
        self.check(state)?;
        self.write_motion(state);
        Ok(())
    }

    fn check(&self, state: &State<T>) -> Result<(), StateError> {
        let view = self.as_ref();
        check_sizes(&view.lanes.map(Lane::len), &state.sizes())
    }

    fn write_motion(&mut self, state: &State<T>) {
        self.quantity_mut(Quantity::Time).write(0, [state.time]);
        self.quantity_mut(Quantity::TimeCarry).write(0, [state.time_carry]);
        *self.steps = state.steps;
        self.positions_mut().write(0, state.positions.iter().copied());
        self.velocities_mut().write(0, state.velocities.iter().copied());
        self.activations_mut().write(0, state.activations.iter().copied());
        if !state.rotors.is_empty() {
            let rotors = state.rotors.iter().flat_map(|rotor| rotor.to_array());
            self.quantity_mut(Quantity::Rotors).write(0, rotors);
        }
        if !state.batteries.is_empty() {
            let batteries = state.batteries.iter().flat_map(|battery| battery.to_array());
            self.quantity_mut(Quantity::Batteries).write(0, batteries);
        }
        if !state.warm_start.is_empty() {
            let warm_start = state.warm_start.iter().copied();
            self.quantity_mut(Quantity::WarmStart).write(0, warm_start);
        }
        if let Some(record) = state.record {
            self.quantity_mut(Quantity::Record).write(0, record.to_array());
        }
        if !state.sensor_memory.is_empty() {
            let values = state.sensor_values.iter().copied();
            self.quantity_mut(Quantity::SensorValues).write(0, values);
            let memory = state.sensor_memory.iter().copied();
            self.quantity_mut(Quantity::SensorMemory).write(0, memory);
        }
        if !state.properties.is_empty() {
            let properties = state.properties.iter().copied();
            self.quantity_mut(Quantity::Properties).write(0, properties);
        }
        if !state.air.is_empty() {
            self.quantity_mut(Quantity::Air).write(0, state.air.iter().copied());
        }
    }

    fn write_body<const SIZE: usize>(
        &mut self,
        quantity: Quantity,
        body: usize,
        values: [T; SIZE],
    ) -> Result<(), StateError> {
        self.write_group(quantity, body, values)
            .map_err(|bodies| StateError::NoSuchBody { body, bodies })
    }

    /// Returns how many groups there are if there is no group `index`.
    fn write_group<const SIZE: usize>(
        &mut self,
        quantity: Quantity,
        index: usize,
        values: [T; SIZE],
    ) -> Result<(), usize> {
        let lane = self.quantity_mut(quantity);
        let groups = lane.as_ref().len() / SIZE;
        if index >= groups {
            return Err(groups);
        }
        lane.write(index * SIZE, values);
        Ok(())
    }
}

fn refill<U>(list: &mut Vec<U>, values: impl Iterator<Item = U>) {
    list.clear();
    list.extend(values);
}

fn force_from_array<T: Real>([a, b, c, d, e, f]: [T; FORCE_SIZE]) -> SpatialForce<T> {
    SpatialForce::new(Vec3::new(a, b, c), Vec3::new(d, e, f))
}

fn force_to_array<T: Real>(force: SpatialForce<T>) -> [T; FORCE_SIZE] {
    let (a, l) = (force.angular, force.linear);
    [a.x, a.y, a.z, l.x, l.y, l.z]
}
