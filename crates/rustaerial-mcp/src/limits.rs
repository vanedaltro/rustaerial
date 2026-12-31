//! How much a client may use.

use std::time::Duration;

/// The most bytes of text in one answer. About 10,000 tokens, which leaves an assistant room
/// to think. A picture comes in addition.
pub const ANSWER_BYTES: usize = 32 * 1024;

/// Limits on what a client, or a model file, can make the server do.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct Limits {
    /// The most bytes of one file that is read.
    pub file_bytes: u64,
    /// The most bytes of all files that one call reads, such as a model with its meshes.
    pub call_bytes: u64,
    /// The most bytes of memory that one call takes for a model, as estimated before it is
    /// taken.
    pub memory_bytes: u64,
    /// The most bytes of one message from the client.
    pub message_bytes: usize,
    /// How long one call may work. A run then returns what it has.
    pub call_time: Duration,
    /// How many calls work at the same time.
    pub calls_at_once: usize,
    /// How many more calls may wait for their turn.
    pub calls_waiting: usize,
    /// How many loaded models are kept. After that, the one that was not used for longest goes.
    pub models: usize,
    /// The most bytes of memory of all kept models together, by the same estimate as
    /// `memory_bytes`. The last one is always kept.
    pub kept_bytes: u64,
    /// How many results of runs are kept, in the same way.
    pub results: usize,
    /// The most bytes of memory for the curves of one result.
    pub result_bytes: usize,
    /// The most pixels of one picture.
    pub picture_pixels: u32,
    /// How many connections are open at the same time, with HTTP.
    pub connections: usize,
    /// How many clients are remembered at the same time, with HTTP. One that says nothing for
    /// five minutes is forgotten.
    pub clients: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            file_bytes: 64 << 20,
            call_bytes: 256 << 20,
            memory_bytes: 512 << 20,
            message_bytes: 1 << 20,
            call_time: Duration::from_secs(60),
            calls_at_once: 2,
            calls_waiting: 16,
            models: 8,
            kept_bytes: 1 << 30,
            results: 16,
            result_bytes: 16 << 20,
            picture_pixels: 1920 * 1080,
            connections: 32,
            clients: 16,
        }
    }
}
