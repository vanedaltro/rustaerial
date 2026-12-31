//! Measures whether WebGPU compute is fast and accurate enough for rustaerial.
//!
//! This is a trial that ends in a decision (`docs/gpu-trial.md`), not a GPU backend.
//!
//! | Module | Content |
//! |---|---|
//! | [`gpu`] | Choosing an adapter, a device with explicit limits, waiting |
//! | [`layout`] | Where each number of each copy is in the packed buffers |
//! | [`batch`] | Copies on the GPU: upload, many steps, download, with times |
//! | [`quadrotor`] | Turns a compiled model of one free body with rotors into a kernel |
//! | [`tree`], [`tree_check`] | The same for a free body with a tree of hinges, and its measurements |
//! | [`models`] | The models of the trial, and starts for them |
//! | [`compare`] | Differences between GPU and CPU |
//! | [`probe`] | A minimal kernel: limits, waiting, arithmetic |
//! | [`speed`] | Measurements of time |
//! | [`exchange`] | Learning environments on the GPU, and what passing data to PyTorch costs |
//! | [`machine`] | What the numbers were measured on |

pub mod batch;
pub mod compare;
pub mod exchange;
pub mod gpu;
pub mod layout;
pub mod machine;
pub mod models;
pub mod probe;
pub mod quadrotor;
pub mod speed;
pub mod tree;
pub mod tree_check;

/// Anything that stops the program. The text says what.
pub type Fault = Box<dyn std::error::Error + Send + Sync>;
