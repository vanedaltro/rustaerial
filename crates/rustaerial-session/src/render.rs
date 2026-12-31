//! Pictures of a copy, without a window.

use std::path::PathBuf;

use rustaerial::State;
use rustaerial_render::{
    Camera, Driver, Gpu, Image, Overlay, PixelOrder, RenderError, Renderer, World,
};
use serde::{Deserialize, Serialize};

use crate::{Session, SessionError};

/// What to draw, and where to put it.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RenderRequest {
    /// The file, which ends with `.png`.
    pub path: PathBuf,
    /// The width in pixels.
    pub width: u32,
    /// The height in pixels.
    pub height: u32,
    /// A camera of the model: its name, or its number as `@0`. Without one, the picture
    /// shows everything that moves.
    #[serde(default)]
    pub camera: Option<String>,
    /// The copy that is drawn.
    #[serde(default)]
    pub copy: usize,
    /// Whether the processor draws, also if there is a graphics card. The pictures of
    /// both are nearly the same.
    #[serde(default)]
    pub software: bool,
    /// Whether an existing file is replaced.
    #[serde(default)]
    pub overwrite: bool,
}

impl RenderRequest {
    /// A picture of copy 0 with 1280 by 720 pixels.
    pub fn file(path: impl Into<PathBuf>) -> Self {
        Self {
            path: path.into(),
            width: 1280,
            height: 720,
            camera: None,
            copy: 0,
            software: false,
            overwrite: false,
        }
    }
}

/// What was drawn.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct RenderSummary {
    /// The file.
    pub path: PathBuf,
    /// The width in pixels.
    pub width: u32,
    /// The height in pixels.
    pub height: u32,
    /// What drew it, such as `Apple M2 (metal)`.
    pub device: String,
    /// What the model has and the picture does not show.
    pub warnings: Vec<String>,
}

impl Session {
    /// Draws a copy as it is now into a PNG file. It needs a graphics card or a driver
    /// that draws in software, but no display.
    ///
    /// Each call opens the card again, which takes a fraction of a second. Programs that
    /// draw many pictures use `rustaerial-render` with [`scene`](Self::scene),
    /// [`model`](Self::model) and [`states`](Self::states).
    ///
    /// # Errors
    ///
    /// [`SessionError::Graphics`] if this machine cannot draw, [`SessionError::File`] if
    /// the file cannot be written or is one of the model, such as a texture, and [`SessionError::Request`] for a camera, copy or
    /// size that does not exist.
    pub fn render(&self, request: &RenderRequest) -> Result<RenderSummary, SessionError> {
        let is_png = |path: &std::path::Path| {
            path.extension().is_some_and(|ending| ending.eq_ignore_ascii_case("png"))
        };
        if !is_png(&request.path) {
            return Err(SessionError::File {
                path: request.path.clone(),
                problem: "a picture needs a file that ends with .png".into(),
            });
        }
        if let Some(problem) = self.belongs_to_model(&request.path) {
            return Err(SessionError::File { path: request.path.clone(), problem });
        }
        self.check_copy(request.copy)?;
        let mut world = World::new(self.model().clone(), self.scene())?;
        let mut state = State::new(self.model());
        let loaded = self.states().load(request.copy, &mut state);
        loaded.map_err(|error| SessionError::Engine(error.to_string()))?;
        world.update(&state)?;
        let camera = match &request.camera {
            Some(name) => find_camera(&world, name)?,
            None => world.overview(),
        };

        let driver = if request.software { Driver::Software } else { Driver::Best };
        let mut renderer = Renderer::new(Gpu::open(driver)?)?;
        let mut image = Image::default();
        let size = [request.width, request.height];
        renderer.draw(&world, &camera, &Overlay::new(), size, PixelOrder::Rgba, &mut image)?;
        image.write_png(&request.path, request.overwrite)?;
        let info = renderer.gpu().info();
        Ok(RenderSummary {
            path: request.path.clone(),
            width: request.width,
            height: request.height,
            device: format!("{} ({})", info.name, info.interface),
            warnings: world.left_out().to_vec(),
        })
    }
}

fn find_camera(world: &World, name: &str) -> Result<Camera, SessionError> {
    let number = name.strip_prefix('@').and_then(|number| number.parse::<usize>().ok());
    let named = world.camera_names().position(|camera| !name.is_empty() && camera == name);
    named.or(number).and_then(|number| world.camera(number)).ok_or_else(|| {
        let names: Vec<_> = world
            .camera_names()
            .enumerate()
            .map(|(number, name)| if name.is_empty() { format!("@{number}") } else { name.into() })
            .collect();
        let known = match names.len() {
            0 => "the model has none".to_owned(),
            _ => format!("the model has {}", names.join(", ")),
        };
        SessionError::Request(format!("there is no camera '{name}': {known}"))
    })
}

impl From<RenderError> for SessionError {
    fn from(error: RenderError) -> Self {
        match error {
            RenderError::File { path, problem } => Self::File { path, problem },
            RenderError::Size { .. } | RenderError::Request(_) => Self::Request(error.to_string()),
            RenderError::State(why) => Self::Engine(why),
            RenderError::NoDevice(_) | RenderError::DeviceLost(_) | RenderError::Driver(_) => {
                Self::Graphics(error.to_string())
            }
        }
    }
}
