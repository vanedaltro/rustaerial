use rustaerial_math::Real;

/// The numbers of one [`ConstraintRecord`].
pub(crate) const RECORD_SIZE: usize = 3;

/// What a copy remembers of its contacts and of the solver since its start or its last
/// reset. The contacts themselves follow from the state, so nobody has to store them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ConstraintRecord {
    /// The pair in [`Model::shape_pairs`](crate::Model::shape_pairs) that was the first
    /// to touch at the start of a step, closer than its margin. The pair names both
    /// shapes. `None` if nothing touched.
    pub first_touch: Option<usize>,
    /// The most contacts that were left out at one moment, because there were more than
    /// [`Model::contact_capacity`](crate::Model::contact_capacity). Zero is good.
    pub left_out: usize,
    /// In how many steps the solver ended before its result was as exact as
    /// [`ConstraintOptions::tolerance`](crate::ConstraintOptions::tolerance) asks. Zero
    /// is good. In 32 bit it counts to 16,777,216.
    pub unsolved: usize,
}

impl ConstraintRecord {
    /// Adds what a later step has.
    pub fn include(&mut self, step: Self) {
        self.first_touch = self.first_touch.or(step.first_touch);
        self.left_out = self.left_out.max(step.left_out);
        self.unsolved = self.unsolved.saturating_add(step.unsolved);
    }

    /// Every pair fits into 32 bit, because the builder allows no more than 2^23.
    #[allow(clippy::cast_precision_loss, reason = "all are far below 2^53")]
    pub(crate) fn to_array<T: Real>(self) -> [T; RECORD_SIZE] {
        let pair = self.first_touch.map_or(0, |pair| pair + 1);
        [pair, self.left_out, self.unsolved].map(|number| T::from_f64(number as f64))
    }

    /// What a user may have written instead of a number counts as zero.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it saturates")]
    pub(crate) fn from_array<T: Real>(numbers: [T; RECORD_SIZE]) -> Self {
        let [pair, left_out, unsolved] = numbers.map(|number| number.to_f64() as usize);
        Self { first_touch: pair.checked_sub(1), left_out, unsolved }
    }
}
