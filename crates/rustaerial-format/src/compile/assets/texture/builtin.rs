//! Pictures that a few words describe: `builtin` and `mark`. The formulas are those of
//! `Builtin2D` and `BuiltinCube` in `user_objects.cc` of MuJoCo 4.2.0, see THIRD-PARTY.md.

use std::f64::consts::FRAC_PI_2;

use super::Problem;
use super::png::{Picture, Room, bytes};

/// The values of `builtin`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Pattern {
    Gradient,
    Checker,
    Flat,
}

/// The values of `mark`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Mark {
    None,
    Edge,
    Cross,
    Random,
}

/// What a picture is made from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Recipe {
    pub colors: [[f64; 3]; 2],
    pub mark: Mark,
    pub mark_color: [f64; 3],
    /// How many pixels of 1 a random mark covers.
    pub share: f64,
    pub width: i32,
    pub height: i32,
}

/// The sides of a cube with special colours.
const DOWN: usize = 3;
const FRONT: usize = 4;

impl Recipe {
    /// A flat picture, or the six sides of a cube below each other.
    pub fn picture(
        &self,
        pattern: Pattern,
        is_flat: bool,
        room: Room<'_>,
    ) -> Result<Picture, Problem> {
        let positive = |name, size: i32| match usize::try_from(size) {
            Ok(size) if size > 0 => Ok(size),
            _ => Err((name, format!("needs a '{name}' above zero, because it is a builtin one"))),
        };
        let width = positive("width", self.width)?;
        // A cube has square sides, whatever the file says.
        let side_height = if is_flat { positive("height", self.height)? } else { width };
        let height = if is_flat { side_height } else { width.saturating_mul(6) };
        let [first, second] = self.colors;
        let picture = Picture::filled(width, height, first, room);
        let mut picture = picture.map_err(|problem| ("width", problem))?;
        let size = width * side_height * 3;
        for (number, side) in picture.pixels.chunks_exact_mut(size).enumerate() {
            let mut paint = |color: &dyn Fn(usize, usize) -> [u8; 3]| {
                for (at, pixel) in side.as_chunks_mut::<3>().0.iter_mut().enumerate() {
                    *pixel = color(at / width, at % width);
                }
            };
            let [one, other] = [first, second].map(bytes);
            match pattern {
                Pattern::Gradient if is_flat => {
                    paint(&|row, column| {
                        let (x, y) = middle(row, column, width, side_height);
                        mixed(second, first, 2.0 * (x * x + y * y).sqrt() - 1.0)
                    });
                }
                Pattern::Gradient => paint(&|row, column| {
                    let (x, y) = middle(row, column, width, width);
                    let far = (1.0 + x * x + y * y).sqrt();
                    let up = 1.0 - (1.0 / far).acos() / FRAC_PI_2;
                    mixed(
                        first,
                        second,
                        match number {
                            2 => up,
                            DOWN => -up,
                            _ => (y / far).asin() / FRAC_PI_2,
                        },
                    )
                }),
                Pattern::Checker => paint(&|row, column| {
                    let is_other = (row < side_height / 2) != (column < width / 2);
                    // Front and back begin with the other colour.
                    if is_other == (number >= FRONT) { one } else { other }
                }),
                Pattern::Flat => paint(&|_, _| if number == DOWN { other } else { one }),
            }
            self.mark(side, width, side_height);
        }
        if self.mark == Mark::Random && self.share > 0.0 {
            let color = bytes(self.mark_color);
            let mut random = Random::new(42);
            for pixel in picture.pixels.as_chunks_mut::<3>().0 {
                if random.next() < self.share {
                    *pixel = color;
                }
            }
        }
        Ok(picture)
    }

    /// Marks the edge or the middle of a side.
    fn mark(&self, side: &mut [u8], width: usize, height: usize) {
        let color = bytes(self.mark_color);
        for (at, pixel) in side.as_chunks_mut::<3>().0.iter_mut().enumerate() {
            let is_marked =
                [(at / width, height), (at % width, width)].iter().any(|&(at, size)| {
                    match self.mark {
                        Mark::Edge => at == 0 || at == size - 1,
                        // Two of them if the size is even.
                        Mark::Cross => at == (size - 1) / 2 || at == size / 2,
                        Mark::None | Mark::Random => false,
                    }
                });
            if is_marked {
                *pixel = color;
            }
        }
    }
}

/// Where a pixel is, from -1 to 1 to the right and up.
#[allow(clippy::cast_precision_loss, reason = "a picture has fewer than 2^53 rows")]
fn middle(row: usize, column: usize, width: usize, height: usize) -> (f64, f64) {
    // In a picture of one pixel, 0/0 must not become a colour.
    let across = |at: usize, size: usize| 2.0 * at as f64 / (size.max(2) - 1) as f64 - 1.0;
    (across(column, width), -across(row, height))
}

/// Between two colours: the first at 1 and the second at -1.
fn mixed(first: [f64; 3], second: [f64; 3], at: f64) -> [u8; 3] {
    let share = 0.5 + 0.5 * at / (1.0 + at * at).sqrt() / std::f64::consts::FRAC_1_SQRT_2;
    let share = share.clamp(0.0, 1.0);
    bytes([0, 1, 2].map(|part| share * first[part] + (1.0 - share) * second[part]))
}

/// The generator that MuJoCo scatters pixels with, so that stars are in the same places:
/// M. Matsumoto and T. Nishimura's Mersenne Twister with 64 bits, "Tables of 64-bit Mersenne
/// Twisters", ACM TOMACS 10(4), 2000, with the numbers of `std::mt19937_64` in C++.
struct Random {
    state: [u64; Self::SIZE],
    next: usize,
}

impl Random {
    const SIZE: usize = 312;

    fn new(seed: u64) -> Self {
        let mut state = [seed; Self::SIZE];
        for (number, index) in (1..).zip(1..Self::SIZE) {
            let last = state[index - 1];
            state[index] =
                (last ^ (last >> 62)).wrapping_mul(6_364_136_223_846_793_005).wrapping_add(number);
        }
        Self { state, next: Self::SIZE }
    }

    /// From 0 to 1.
    #[allow(clippy::cast_precision_loss, reason = "as in the library of C++")]
    fn next(&mut self) -> f64 {
        if self.next == Self::SIZE {
            for index in 0..Self::SIZE {
                let lower = self.state[(index + 1) % Self::SIZE] & 0x7FFF_FFFF;
                let mixed = (self.state[index] & !0x7FFF_FFFF) | lower;
                let odd = if mixed & 1 == 1 { 0xB502_6F5A_A966_19E9 } else { 0 };
                self.state[index] = self.state[(index + 156) % Self::SIZE] ^ (mixed >> 1) ^ odd;
            }
            self.next = 0;
        }
        let mut number = self.state[self.next];
        self.next += 1;
        number ^= (number >> 29) & 0x5555_5555_5555_5555;
        number ^= (number << 17) & 0x71D6_7FFF_EDA6_0000;
        number ^= (number << 37) & 0xFFF7_EEE0_0000_0000;
        number ^= number >> 43;
        // Divided by 2^64.
        number as f64 / 18_446_744_073_709_551_616.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn random_numbers_are_those_of_cpp() {
        // The standard of C++ says what the 10,000th number is with the usual seed 5489.
        let mut random = Random::new(5489);
        for _ in 0..9999 {
            random.next();
        }
        let expected = 9_981_545_732_273_789_042_u64;
        #[allow(clippy::cast_precision_loss, reason = "both are rounded")]
        let expected = expected as f64 / 2.0_f64.powi(64);
        assert_eq!(random.next(), expected);
    }
}
