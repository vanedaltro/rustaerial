//! Operations of control systems that remember what was before.
//!
//! What they remember is in [slots](super::Slot), so most components need none of these: they
//! read a slot, compute, and write it again with the operations of functions.

use rustaerial_math::Real;

use crate::aircraft::Register;

/// An operation that reads and writes slots besides its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Timed {
    /// Puts the first input into a ring of this many numbers, and gives the next one in it, which
    /// is the oldest. The second input is the first of the slots in a row that it needs: the place
    /// in the ring, and then the ring itself. While the third input is not zero, nothing moves and
    /// the result is the first input.
    Delay(u32),
}

impl Timed {
    /// The registers in a row that it uses: the number of the input that names the first one,
    /// and how many.
    pub(in crate::aircraft) fn row(self) -> (usize, usize) {
        match self {
            Self::Delay(length) => (1, length as usize + 1),
        }
    }

    /// The result. `values` are those of `inputs`, and all registers can be changed.
    #[inline]
    pub(in crate::aircraft) fn run<T: Real>(
        self,
        values: [T; 3],
        inputs: [Register; 3],
        registers: &mut [T],
    ) -> T {
        match self {
            Self::Delay(_) if values[2] != T::ZERO => values[0],
            Self::Delay(length) => {
                let row = &mut registers[inputs[1].index()..][..=length as usize];
                let Some((place, ring)) = row.split_first_mut() else { return values[0] };
                // It is a whole number from 0 on. Anything else, which only a changed state can
                // have, begins anew.
                #[expect(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "above"
                )]
                let now = place.to_f64() as usize;
                let now = if now < ring.len() { now } else { 0 };
                let Some(newest) = ring.get_mut(now) else { return values[0] };
                *newest = values[0];
                let next = if now + 1 < ring.len() { now + 1 } else { 0 };
                #[expect(clippy::cast_precision_loss, reason = "a ring is never so long")]
                let as_number = T::from_f64(next as f64);
                *place = as_number;
                ring[next]
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ring_gives_back_what_went_in() {
        let mut registers = vec![0.0; 5];
        let mut push = |value: f64| {
            let inputs = [Register(4), Register(0), Register(0)];
            Timed::Delay(3).run([value, 0.0, 0.0], inputs, &mut registers)
        };
        let found: Vec<_> = [1.0, 2.0, 3.0, 4.0, 5.0].map(&mut push).to_vec();
        assert_eq!(found, [0.0, 0.0, 1.0, 2.0, 3.0]);
        let (before, inputs) = (registers.clone(), [Register(4), Register(0), Register(4)]);
        assert_eq!(Timed::Delay(3).run([6.0, 0.0, 1.0], inputs, &mut registers), 6.0);
        assert_eq!(registers, before);
    }
}
