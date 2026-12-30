use crate::Real;

/// Random numbers that are a function of a seed, a copy, a step and a stream.
///
/// Nothing has to be stored to continue them, and it does not matter which
/// thread asks first. The method is Philox4x32-10: J. K. Salmon, M. A. Moraes,
/// R. O. Dror, D. E. Shaw, "Parallel random numbers: as easy as 1, 2, 3",
/// *Proceedings of SC11*, 2011. It needs only 32-bit integers, which every GPU
/// has. It is not meant for cryptography.
///
/// Repeats itself after 2^26 numbers, about 67 million for each step.
#[derive(Clone, Debug)]
pub struct Random {
    key: [u32; 2],
    /// The number of the block and the stream, the copy, and the step.
    counter: [u32; 4],
    block: [u32; 4],
    /// How many numbers of the block were given out.
    used: usize,
}

impl Random {
    /// The numbers for one purpose, the `stream`, of one copy in one step.
    #[must_use]
    pub fn new(seed: u64, copy: u32, step: u64, stream: u8) -> Self {
        let ([seed_low, seed_high], [low, high]) = (halves(seed), halves(step));
        Self {
            key: [seed_low, seed_high],
            counter: [u32::from(stream) << 24, copy, low, high],
            block: [0; 4],
            used: 4,
        }
    }

    /// The next 32 random bits.
    #[inline]
    pub fn bits(&mut self) -> u32 {
        if self.used == self.block.len() {
            self.block = philox(self.counter, self.key);
            // The upper 8 bits are the stream and stay.
            let next = self.counter[0].wrapping_add(1);
            self.counter[0] = self.counter[0] & 0xff00_0000 | next & 0x00ff_ffff;
            self.used = 0;
        }
        let bits = self.block[self.used];
        self.used += 1;
        bits
    }

    /// The next number, at least 0 and less than 1, all equally likely. Both
    /// number types take the same bits, so they get the same sequence.
    #[inline]
    pub fn uniform<T: Real>(&mut self) -> T {
        // 53 bits, which is what 64-bit numbers have below 1.
        let (high, low) = (self.bits() >> 5, self.bits() >> 6);
        let value = (f64::from(high) * 67108864.0 + f64::from(low)) / 9007199254740992.0;
        // Cut to the digits of `T`, because rounding could give 1.
        let digits = 2.0 / T::EPSILON.to_f64();
        T::from_f64((value * digits).floor() / digits)
    }
}

/// The lower and the upper half.
#[allow(clippy::cast_possible_truncation, reason = "the halves are what is wanted")]
fn halves(value: u64) -> [u32; 2] {
    [value as u32, (value >> 32) as u32]
}

/// Ten rounds of the function in section 3.3 of the paper.
fn philox(counter: [u32; 4], key: [u32; 2]) -> [u32; 4] {
    let ([mut a, mut b, mut c, mut d], [mut k, mut l]) = (counter, key);
    for _ in 0..10 {
        let [low_a, high_a] = halves(u64::from(a) * 0xD251_1F53);
        let [low_c, high_c] = halves(u64::from(c) * 0xCD9E_8D57);
        (a, b, c, d) = (high_c ^ b ^ k, low_c, high_a ^ d ^ l, low_a);
        k = k.wrapping_add(0x9E37_79B9);
        l = l.wrapping_add(0xBB67_AE85);
    }
    [a, b, c, d]
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;

    /// From `tests/kat_vectors` of Random123, the authors' own library.
    #[test]
    fn philox_matches_the_published_vectors() {
        let all = u32::MAX;
        for (counter, key, expected) in [
            ([0; 4], [0; 2], [0x6627e8d5, 0xe169c58d, 0xbc57ac4c, 0x9b00dbd8]),
            ([all; 4], [all; 2], [0x408f276d, 0x41c83b0e, 0xa20bc7c6, 0x6d5451fd]),
            (
                [0x243f6a88, 0x85a308d3, 0x13198a2e, 0x03707344],
                [0xa4093822, 0x299f31d0],
                [0xd16cfe09, 0x94fdcceb, 0x5001e420, 0x24126ea1],
            ),
        ] {
            assert_eq!(philox(counter, key), expected);
        }
    }

    #[test]
    fn every_input_gives_other_numbers() {
        let mut seen = HashSet::new();
        let high = 1 << 32;
        for (seed, copy, step, stream) in [
            (0, 0, 0, 0),
            (1, 0, 0, 0),
            (high, 0, 0, 0),
            (0, 1, 0, 0),
            (0, 0, 1, 0),
            (0, 0, high, 0),
            (0, 0, 0, 1),
        ] {
            let mut random = Random::new(seed, copy, step, stream);
            // Beyond the first block of 4. All 64-bit pairs must differ.
            for _ in 0..8 {
                assert!(seen.insert((random.bits(), random.bits())));
            }
        }
        // The same input gives the same numbers.
        let mut again = Random::new(high, 0, 0, 0);
        assert!(!seen.insert((again.bits(), again.bits())));
    }

    #[test]
    fn the_number_of_the_block_does_not_change_the_stream() {
        let mut random = Random::new(0, 0, 0, 3);
        random.counter[0] |= 0x00ff_ffff;
        random.bits();
        assert_eq!(random.counter[0], 3 << 24);
    }

    fn uniform<T: Real>() {
        let mut random = Random::new(5, 0, 0, 0);
        let count = 100_000_u32;
        let (mut sum, mut squares) = (0.0, 0.0);
        for _ in 0..count {
            let value = random.uniform::<T>().to_f64();
            assert!((0.0..1.0).contains(&value));
            sum += value;
            squares += value * value;
        }
        // Mean 1/2 and mean square 1/3, with standard errors sqrt(1/12/n) = 9.1e-4
        // and sqrt(4/45/n) = 9.4e-4. Four of them.
        let count = f64::from(count);
        assert!((sum / count - 0.5).abs() < 3.7e-3, "{}", sum / count);
        assert!((squares / count - 1.0 / 3.0).abs() < 3.8e-3, "{}", squares / count);
    }

    #[test]
    fn uniform_numbers_are_even_and_below_one() {
        uniform::<f32>();
        uniform::<f64>();
        // The largest bits there are.
        let mut last = Random { key: [0; 2], counter: [0; 4], block: [u32::MAX; 4], used: 0 };
        assert_eq!(last.uniform::<f32>(), 1.0 - f32::EPSILON / 2.0);
        assert_eq!(last.uniform::<f64>(), 1.0 - f64::EPSILON / 2.0);
    }
}
