use std::error::Error;
use std::fmt::{self, Display, Formatter};
use std::path::PathBuf;

/// Why a picture could not be made.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RenderError {
    /// The machine has no graphics card or driver that can draw. The text says what was
    /// looked for, and what helps.
    NoDevice(String),
    /// The graphics card is gone, for example because its driver was restarted. Open
    /// another [`Gpu`](crate::Gpu) and make a new [`Renderer`](crate::Renderer).
    DeviceLost(String),
    /// The driver refused something, for example because there is no memory left.
    Driver(String),
    /// A picture cannot have this size.
    Size {
        /// The width in pixels.
        width: u32,
        /// The height in pixels.
        height: u32,
        /// The largest width and height that this device draws.
        most: u32,
    },
    /// What was asked for makes no sense, for example a camera without a field of view.
    Request(String),
    /// The state cannot be shown: it is of another model, or the simulation failed and
    /// its numbers are infinite or undefined.
    State(String),
    /// The picture cannot be written.
    File {
        /// Its file.
        path: PathBuf,
        /// What is wrong.
        problem: String,
    },
}

impl Display for RenderError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::DeviceLost(why) => write!(f, "the graphics card was lost: {why}"),
            Self::Driver(why) => write!(f, "the graphics driver reports: {why}"),
            Self::Size { width, height, most } => write!(
                f,
                "a picture of {width} by {height} pixels is not possible: each side needs \
                 between 1 and {most}"
            ),
            Self::NoDevice(why) | Self::Request(why) | Self::State(why) => f.write_str(why),
            Self::File { path, problem } => write!(f, "{}: {problem}", path.display()),
        }
    }
}

impl Error for RenderError {}
