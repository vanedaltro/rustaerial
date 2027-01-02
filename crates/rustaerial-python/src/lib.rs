//! The compiled part of the Python package `rustaerial`.
//!
//! It is thin: the Python files beside it have the classes that people use, their
//! documentation and the interfaces of Gymnasium and `PettingZoo`. What is large, such as
//! observations, is shared as memory. What is small and has a structure, such as a task or the
//! summary of a run, passes as JSON.
//!
//! | Module | Content |
//! |---|---|
//! | `batch` | Learning environments, and terms written in Python |
//! | `broadcast` | Lets other programs watch environments |
//! | `simulation` | A model without a task |
//! | `analysis` | Its steady flights, linear models and sweeps |
//! | `memory` | Arrays shared with Python, the only unsafe code |
//! | `errors` | Which mistake becomes which exception |

mod analysis;
mod batch;
mod broadcast;
mod errors;
mod memory;
mod simulation;

/// What the Python files of the package use. Not for others.
#[pyo3::pymodule]
mod _engine {
    #[pymodule_export]
    use crate::batch::{Batch, Saved, read_task};
    #[pymodule_export]
    use crate::broadcast::Broadcast;
    #[pymodule_export]
    use crate::memory::Memory;
    #[pymodule_export]
    use crate::simulation::Simulation;

    /// The version of the package.
    #[pymodule_export]
    #[allow(non_upper_case_globals, reason = "its name in Python")]
    const __version__: &str = env!("CARGO_PKG_VERSION");
}
