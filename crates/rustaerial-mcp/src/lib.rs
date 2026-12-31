//! Offers rustaerial to assistants, through the
//! [Model Context Protocol](https://modelcontextprotocol.io).
//!
//! [`serve_stdio`] is what `rustaerial mcp` does: it answers one client over standard input
//! and output until that closes them. A program can also give a [`Server`] to any transport of
//! `rmcp`. [`http`] does the same for clients on this computer that connect by themselves.
//!
//! The tools are thin: each reads its arguments, calls one operation of `rustaerial-session`
//! as the command line does, and says what happened. What they have in common is here:
//!
//! - [`folders`]: the only way to files. Neither a client nor a model file gets out of the
//!   folders that were named at the start.
//! - [`limits`]: how much a client can use.
//! - [`work`]: threads for work that takes long, which can be cancelled and always ends.
//! - [`state`]: loaded models, by names that the client gives with later calls.
//! - [`resources`]: the schema of the format, and guides.
//! - [`answer`]: short answers in which text from files is marked as data, and errors that
//!   say what to do.

pub mod answer;
pub mod folders;
pub mod http;
pub mod limits;
pub mod resources;
mod server;
pub mod state;
mod stdio;
mod tools;
pub mod work;

pub use http::{HttpOptions, HttpServer};
pub use server::Server;
pub use stdio::{McpError, Options, serve_stdio};
