//! Memory of the simulator that Python sees without a copy. All unsafe code of the package is
//! here.
//!
//! Python gets a [`Memory`], which offers the buffer protocol, and makes a `NumPy` array of it.
//! From there `PyTorch` and others get it through `DLPack`.
//!
//! # Why this is safe
//!
//! - **The memory stays.** The arrays of an `EnvBatch` keep their address and length as long as
//!   it lives, which it promises and [`SharedBatch::call`] checks each time. Each
//!   [`Memory`] owns a share of the batch, and `NumPy` keeps the [`Memory`]. So an array can
//!   outlive everything else.
//! - **Every content is valid.** Only `actions` and `commands` are offered for writing. But an
//!   array that is read-only for `NumPy` is not so for `PyTorch`, which does not look at that
//!   mark of `DLPack`. So all shared memory has types for which every pattern of bits is a
//!   value: numbers, and whole bytes for yes and no. Rust's own `bool`, which allows only two
//!   patterns, is never shared.
//! - **The simulator does not believe what it shows.** What it continues from, such as the
//!   seeds, is shared as a [`Copies`] that it writes after each call and never reads. The other
//!   arrays are results: whatever a call reads there, it has written before. So whoever writes
//!   to them between two calls changes what is seen, but not what happens.
//! - **Reading during a step** in another thread gives a mixture of old and new numbers, and
//!   writing to the actions during a step lets the environments see either. This is a data race,
//!   as between any two Python threads that use one `NumPy` array while `NumPy` works without the
//!   lock. Neither Rust nor C promises anything about it. What limits the harm is the two points
//!   above, and that each place is read or written whole. The documentation of the package tells
//!   people not to do it.
#![allow(unsafe_code, reason = "sharing memory with Python is not possible without")]

use std::any::Any;
use std::ffi::{c_int, c_void};
use std::ptr::with_exposed_provenance_mut;
use std::sync::Arc;

use pyo3::exceptions::PyBufferError;
use pyo3::ffi;
use pyo3::prelude::*;
use rustaerial::env::EnvBatch;
use rustaerial::math::Real;

use crate::errors::Exclusive;

/// A piece of memory, for `numpy.frombuffer`.
#[pyclass(frozen, module = "rustaerial._engine")]
pub struct Memory {
    /// An exposed address, since pointers cannot go to other threads.
    address: usize,
    bytes: isize,
    is_writable: bool,
    /// Owns the memory.
    _owner: Arc<dyn Any + Send + Sync>,
}

/// The types that `NumPy` has too.
pub trait Number: Copy + Send + Sync + 'static {
    /// The name in `NumPy`.
    const NAME: &'static str;
}

macro_rules! numbers {
    ($($number:ty: $name:literal,)*) => {
        $(impl Number for $number {
            const NAME: &'static str = $name;
        })*
    };
}

numbers! { f32: "float32", f64: "float64", u32: "uint32", u64: "uint64", Flag: "bool", }

/// Yes or no in a whole byte, as `NumPy` has it. Python may write any other number.
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct Flag(u8);

impl From<bool> for Flag {
    fn from(flag: bool) -> Self {
        Self(flag.into())
    }
}

/// The size in bytes. A slice is never larger than `isize`.
fn bytes<X>(numbers: &[X]) -> isize {
    size_of_val(numbers).cast_signed()
}

impl Memory {
    /// Numbers that nobody else has.
    pub fn of<X: Number>(numbers: Vec<X>) -> Self {
        let address = numbers.as_ptr().expose_provenance();
        let bytes = bytes(&numbers);
        // Moving a `Vec` leaves its content where it is.
        Self { address, bytes, is_writable: false, _owner: Arc::new(numbers) }
    }
}

#[pymethods]
impl Memory {
    /// # Safety
    ///
    /// Only Python calls this, with a `view` to fill.
    #[allow(clippy::needless_pass_by_value, reason = "the signature that PyO3 asks for")]
    unsafe fn __getbuffer__(
        slf: Bound<'_, Self>,
        view: *mut ffi::Py_buffer,
        flags: c_int,
    ) -> PyResult<()> {
        let memory = slf.get();
        let start = with_exposed_provenance_mut::<c_void>(memory.address);
        let is_read_only = c_int::from(!memory.is_writable);
        if view.is_null() {
            return Err(PyBufferError::new_err("there is no view to fill"));
        }
        // SAFETY: `view` comes from Python. The memory has this many bytes and lives as long
        // as `slf`, of which the view gets a reference here. If the caller wants to write and
        // must not, this sets an exception and gives -1.
        let result = unsafe {
            ffi::PyBuffer_FillInfo(view, slf.as_ptr(), start, memory.bytes, is_read_only, flags)
        };
        if result == 0 { Ok(()) } else { Err(PyErr::fetch(slf.py())) }
    }
}

/// An array of a batch: where it is, and what it means.
pub struct Array {
    pub name: &'static str,
    pub number: &'static str,
    /// The length of a row, or nothing if there is a single number.
    pub width: Option<usize>,
    pub is_per_agent: bool,
    address: usize,
    bytes: isize,
    is_writable: bool,
}

/// What there is a number, or a row of them, for.
#[derive(Clone, Copy)]
enum Shape {
    Env,
    Agent,
    Row(usize),
}

fn array<X: Number>(name: &'static str, numbers: &[X], shape: Shape) -> Array {
    let (is_per_agent, width) = match shape {
        Shape::Env => (false, None),
        Shape::Agent => (true, None),
        Shape::Row(width) => (true, Some(width)),
    };
    Array {
        name,
        number: X::NAME,
        width,
        is_per_agent,
        address: numbers.as_ptr().expose_provenance(),
        bytes: bytes(numbers),
        is_writable: false,
    }
}

/// Only for numbers with a point, see above.
fn writable<T: Real + Number>(name: &'static str, numbers: &mut [T], width: usize) -> Array {
    let address = numbers.as_mut_ptr().expose_provenance();
    Array { address, is_writable: true, ..array(name, numbers, Shape::Row(width)) }
}

/// Copies of the arrays that must not be shared themselves. They are small.
struct Copies<T> {
    term_ends: Vec<Flag>,
    ended: Vec<Flag>,
    timed_out: Vec<Flag>,
    started: Vec<Flag>,
    seeds: Vec<u64>,
    episodes: Vec<u64>,
    actions_made: Vec<u32>,
    returns: Vec<T>,
}

impl<T: Real> Copies<T> {
    fn new(batch: &EnvBatch<T>) -> Self {
        let flags = |flags: &[bool]| flags.iter().map(|flag| Flag::from(*flag)).collect();
        Self {
            term_ends: flags(batch.term_ends()),
            ended: flags(batch.ended()),
            timed_out: flags(batch.timed_out()),
            started: flags(batch.started()),
            seeds: batch.seeds().to_vec(),
            episodes: batch.episodes().to_vec(),
            actions_made: batch.actions_made().to_vec(),
            returns: batch.returns().to_vec(),
        }
    }

    /// Writes all again, each to its place.
    fn update(&mut self, batch: &EnvBatch<T>) {
        fn copy<X: Copy + Into<Y>, Y>(from: &[X], to: &mut [Y]) {
            for (to, from) in to.iter_mut().zip(from) {
                *to = (*from).into();
            }
        }
        copy(batch.term_ends(), &mut self.term_ends);
        copy(batch.ended(), &mut self.ended);
        copy(batch.timed_out(), &mut self.timed_out);
        copy(batch.started(), &mut self.started);
        copy(batch.seeds(), &mut self.seeds);
        copy(batch.episodes(), &mut self.episodes);
        copy(batch.actions_made(), &mut self.actions_made);
        copy(batch.returns(), &mut self.returns);
    }
}

fn arrays<T: Real + Number>(batch: &mut EnvBatch<T>, copies: &Copies<T>) -> [Array; 18] {
    let layout = batch.layout();
    let (actions, commands) = (layout.actions.len(), layout.commands.len());
    let seen = Shape::Row(layout.observations.len());
    let (rewards, ends) = (Shape::Row(layout.rewards.len()), Shape::Row(layout.ends.len()));
    [
        writable("actions", batch.actions_mut(), actions),
        writable("commands", batch.commands_mut(), commands),
        array("observations", batch.observations(), seen),
        array("final_observations", batch.final_observations(), seen),
        array("rewards", batch.rewards(), Shape::Agent),
        array("term_rewards", batch.term_rewards(), rewards),
        array("term_ends", &copies.term_ends, ends),
        array("ended", &copies.ended, Shape::Env),
        array("timed_out", &copies.timed_out, Shape::Env),
        array("reasons", batch.reasons(), Shape::Env),
        array("started", &copies.started, Shape::Env),
        array("seeds", &copies.seeds, Shape::Env),
        array("episodes", &copies.episodes, Shape::Env),
        array("actions_made", &copies.actions_made, Shape::Env),
        array("returns", &copies.returns, Shape::Agent),
        array("final_returns", batch.final_returns(), Shape::Agent),
        array("final_term_returns", batch.final_term_returns(), rewards),
        array("final_lengths", batch.final_lengths(), Shape::Env),
    ]
}

/// A batch whose arrays Python can see.
pub struct SharedBatch<T: Real> {
    batch: Exclusive<(EnvBatch<T>, Copies<T>)>,
    arrays: [Array; 18],
}

impl<T: Real + Number> SharedBatch<T> {
    pub fn new(mut batch: EnvBatch<T>) -> Self {
        let copies = Copies::new(&batch);
        let arrays = arrays(&mut batch, &copies);
        Self { batch: Exclusive::new((batch, copies)), arrays }
    }

    /// Does something with the batch.
    pub fn call<R>(&self, work: impl FnOnce(&mut EnvBatch<T>) -> R) -> PyResult<R> {
        /// Looks after the arrays, also if `work` panics.
        struct Guard<'a, T: Real + Number> {
            batch: &'a mut EnvBatch<T>,
            copies: &'a mut Copies<T>,
            arrays: &'a [Array; 18],
        }

        impl<T: Real + Number> Drop for Guard<'_, T> {
            fn drop(&mut self) {
                let place = |array: &Array| (array.address, array.bytes);
                self.copies.update(self.batch);
                let now = arrays(self.batch, self.copies);
                if !now.iter().map(place).eq(self.arrays.iter().map(place)) {
                    // Arrays of Python would point to memory that is no longer theirs.
                    eprintln!("rustaerial: a mistake inside: the arrays of a batch have moved");
                    std::process::abort();
                }
            }
        }

        let mut locked = self.batch.lock()?;
        let (batch, copies) = &mut *locked;
        let guard = Guard { batch, copies, arrays: &self.arrays };
        Ok(work(&mut *guard.batch))
    }

    /// Its arrays. Each keeps the batch.
    pub fn memories(self: &Arc<Self>) -> impl Iterator<Item = (&Array, Memory)> {
        self.arrays.iter().map(|array| {
            let owner = Arc::<Self>::clone(self);
            let Array { address, bytes, is_writable, .. } = *array;
            (array, Memory { address, bytes, is_writable, _owner: owner })
        })
    }
}
