//! Pictures of a copy, without a window.

use std::io::Write;
use std::path::PathBuf;

use rustaerial::State;
use rustaerial::format::Disk;
use rustaerial_render::{
    Camera, Driver, Gpu, Image, Overlay, PixelOrder, RenderError, Renderer, World,
};
use serde::{Deserialize, Serialize};

use crate::record::belongs_to_model;
use crate::{Access, Session, SessionError, Storage};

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
        self.render_under(request, &Overlay::new())
    }

    /// The same, with arrows and other marks on top, such as those of `rustaerial-live`.
    ///
    /// # Errors
    ///
    /// As for [`render`](Self::render).
    pub fn render_under(
        &self,
        request: &RenderRequest,
        overlay: &Overlay,
    ) -> Result<RenderSummary, SessionError> {
        self.check_picture(request, &Disk)?;
        let (image, summary) = self.draw_under(request, overlay)?;
        image.write_png(&request.path, request.overwrite)?;
        Ok(summary)
    }

    /// The same, with the file somewhere else. It also returns the picture.
    ///
    /// # Errors
    ///
    /// As for [`render`](Self::render).
    pub fn render_with(
        &self,
        request: &RenderRequest,
        storage: &dyn Storage,
    ) -> Result<(Image, RenderSummary), SessionError> {
        self.check_picture(request, storage)?;
        let (image, summary) = self.draw(request)?;
        let failed = |error: &std::io::Error| SessionError::File {
            path: request.path.clone(),
            problem: match error.kind() {
                std::io::ErrorKind::AlreadyExists => {
                    "this file exists already, and may not be replaced".into()
                }
                _ => error.to_string(),
            },
        };
        let mut content = Vec::new();
        image.encode(&mut content).map_err(|error| failed(&error))?;
        let access = if request.overwrite { Access::Write } else { Access::New };
        let mut file = storage.open(&request.path, access).map_err(|error| failed(&error))?;
        let written = file.set_len(0).and_then(|()| file.write_all(&content));
        written.map_err(|error| {
            // Half a picture never stays behind.
            let _ = storage.remove(&request.path);
            failed(&error)
        })?;
        Ok((image, summary))
    }

    /// Whether the picture may have this name.
    fn check_picture(
        &self,
        request: &RenderRequest,
        storage: &dyn Storage,
    ) -> Result<(), SessionError> {
        let is_png = |path: &std::path::Path| {
            path.extension().is_some_and(|ending| ending.eq_ignore_ascii_case("png"))
        };
        if !is_png(&request.path) {
            return Err(SessionError::File {
                path: request.path.clone(),
                problem: "a picture needs a file that ends with .png".into(),
            });
        }
        if let Some(problem) = belongs_to_model(&self.files_read, &request.path, storage) {
            return Err(SessionError::File { path: request.path.clone(), problem });
        }
        Ok(())
    }

    /// Draws a copy as it is now, and writes nothing. The path of the request has no effect.
    ///
    /// # Errors
    ///
    /// As for [`render`](Self::render), without those about files.
    pub fn draw(&self, request: &RenderRequest) -> Result<(Image, RenderSummary), SessionError> {
        self.draw_under(request, &Overlay::new())
    }

    fn draw_under(
        &self,
        request: &RenderRequest,
        overlay: &Overlay,
    ) -> Result<(Image, RenderSummary), SessionError> {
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
        renderer.draw(&world, &camera, overlay, size, PixelOrder::Rgba, &mut image)?;
        let info = renderer.gpu().info();
        let summary = RenderSummary {
            path: request.path.clone(),
            width: request.width,
            height: request.height,
            device: format!("{} ({})", info.name, info.interface),
            warnings: world.left_out().to_vec(),
        };
        Ok((image, summary))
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
