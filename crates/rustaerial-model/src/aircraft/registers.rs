//! The numbers that an aircraft has while it is computed.

use std::collections::HashMap;

use super::program::{Operation, Program};
use super::view::{Register, Source, View};

/// What is in a register before the calculation begins.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Content {
    /// Always the same number.
    Constant(f64),
    /// The timestep of the model in seconds, times this.
    Timestep(f64),
    /// The same for what adds up over time without end, such as an integral. A steady state has to
    /// tell it apart.
    Growth(f64),
    /// A value under one of its names.
    View(View),
    /// The same, but always as it was one step before.
    Before(View),
    /// Nothing. A program writes its result there.
    Result,
}

/// The list of registers. The same constant or value never takes two.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Registers {
    contents: Vec<Content>,
    known: HashMap<Key, Register>,
}

/// Tells contents apart by the bits of their numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(super) enum Key {
    Constant(u64),
    Timestep(u64),
    Growth(u64),
    View { kind: u8, first: usize, second: u8, factor: u64, takes_size: bool },
    Before(Register),
}

impl Key {
    /// The key of a value, which is not a constant.
    pub fn of(view: View) -> Self {
        let (kind, first, second) = match view.source {
            Source::Constant(value) => return Self::Constant(view.of(value).to_bits()),
            Source::Register(register) => (4, register.index(), 0),
            Source::Signal(signal) => (0, signal as usize, 0),
            Source::Stored(place) => (1, place, 0),
            Source::Ground(contact, value) => (2, contact, value as u8),
            Source::Random { number, is_normal } => (3, number as usize, u8::from(is_normal)),
            Source::Engine(engine, value) => (10, engine, value as u8),
            Source::Air(value) => (11, value.number(), 0),
            Source::Magnetic(axis) => (9, usize::from(axis), 0),
        };
        let View { factor, takes_size, .. } = view;
        Self::View { kind, first, second, factor: factor.to_bits(), takes_size }
    }
}

impl Registers {
    /// What each register begins with.
    #[must_use]
    pub fn contents(&self) -> &[Content] {
        &self.contents
    }

    /// A register with this number.
    pub fn constant(&mut self, value: f64) -> Register {
        self.share(Key::Constant(value.to_bits()), Content::Constant(value))
    }

    /// A register with this many timesteps of the model, in seconds.
    pub fn timestep(&mut self, count: f64) -> Register {
        self.share(Key::Timestep(count.to_bits()), Content::Timestep(count))
    }

    /// The same for what adds up, see [`Content::Growth`].
    pub fn growth(&mut self, count: f64) -> Register {
        self.share(Key::Growth(count.to_bits()), Content::Growth(count))
    }

    /// A register with this value.
    pub fn view(&mut self, view: View) -> Register {
        match view.source {
            Source::Constant(value) => self.constant(view.of(value)),
            // A function gives its number in the unit of its name.
            Source::Register(register) => register,
            _ => self.share(Key::of(view), Content::View(view)),
        }
    }

    /// What another register had at the end of the step before. In the first step it has
    /// what the program computes then.
    pub fn before(&mut self, register: Register) -> Register {
        let view = View::plain(Source::Register(register));
        self.share(Key::Before(register), Content::Before(view))
    }

    /// The same for a value of the engine, whose first step is zero.
    pub fn view_before(&mut self, view: View) -> Register {
        let now = self.view(view);
        self.share(Key::Before(now), Content::Before(view))
    }

    /// A register for what a function gave in the step before that is not compiled yet.
    /// [`settle`](Self::settle) says later which one that is.
    pub fn promise(&mut self) -> Register {
        self.add(Content::Constant(0.0))
    }

    /// Says what a [promised](Self::promise) register has: this one, one step before.
    pub fn settle(&mut self, promised: Register, register: Register) {
        let view = View::plain(Source::Register(register));
        self.contents[promised.index()] = Content::Before(view);
    }

    /// The number in a register that never changes.
    #[must_use]
    pub fn fixed(&self, register: Register) -> Option<f64> {
        match self.contents.get(register.index()) {
            // A promised register is none of the known ones.
            Some(Content::Constant(value))
                if self.known.get(&Key::Constant(value.to_bits())) == Some(&register) =>
            {
                Some(*value)
            }
            _ => None,
        }
    }

    /// Puts numbers into new registers in a row, for an operation with many inputs, and
    /// returns the first one.
    pub fn row(&mut self, program: &mut Program, inputs: &[Register]) -> Register {
        let mut row = Vec::with_capacity(inputs.len());
        for input in inputs {
            let fixed = self.fixed(*input).map(Content::Constant);
            row.push((*input, self.add(fixed.unwrap_or(Content::Result)), fixed.is_some()));
        }
        for (input, output, is_fixed) in &row {
            if !is_fixed {
                program.push(Operation::Copy, [*input; 3], *output);
            }
        }
        row.first().map_or_else(Register::default, |(_, first, _)| *first)
    }

    /// A new register for a result.
    pub fn result(&mut self) -> Register {
        self.add(Content::Result)
    }

    fn share(&mut self, key: Key, content: Content) -> Register {
        if let Some(register) = self.known.get(&key) {
            return *register;
        }
        let register = self.add(content);
        self.known.insert(key, register);
        register
    }

    fn add(&mut self, content: Content) -> Register {
        // A file with so many functions needs more memory than a loader gives.
        let number = u32::try_from(self.contents.len()).unwrap_or(u32::MAX);
        self.contents.push(content);
        Register(number)
    }
}
