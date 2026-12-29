//! The aerial block in its plain form.

use super::{Known, Status};

/// Not part of MuJoCo. [`aerial`](crate::aerial) checks what is inside it.
pub(super) static AERIAL: Known =
    Known { is_foreign: true, ..Known::new("aerial", Status::Used, &[]) };
