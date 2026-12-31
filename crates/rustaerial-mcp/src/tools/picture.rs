//! `render_image`.

use rustaerial_session::RenderRequest;
use schemars::JsonSchema;
use serde::Deserialize;

use crate::answer::{Answer, Refusal};
use crate::work::Call;

pub const RENDER: &str = "\
Draw a loaded model as it is now and show the picture. To see it later, use run first. With \
`file` it also writes the picture. It needs a graphics card or a driver that draws in software; \
without one, everything else still works.";

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RenderArguments {
    /// The name that `load_model` gave, such as model-1.
    model: String,
    /// A camera of the model: its name, or its number as @0. Without it, the picture shows
    /// everything that moves.
    #[serde(default)]
    camera: Option<String>,
    /// The copy that is drawn, counted from 0.
    #[serde(default)]
    copy: usize,
    /// The width in pixels.
    #[serde(default = "width")]
    width: u32,
    /// The height in pixels.
    #[serde(default = "height")]
    height: u32,
    /// Whether the processor draws, also if there is a graphics card.
    #[serde(default)]
    software: bool,
    /// A new file for the picture, which ends with .png. Without it, no file is written.
    #[serde(default)]
    file: Option<String>,
    /// Whether the file is replaced if it exists.
    #[serde(default)]
    overwrite: bool,
}

// Smaller than on the command line, because each pixel costs an assistant some of its memory.
fn width() -> u32 {
    960
}

fn height() -> u32 {
    540
}

pub fn render(call: &Call, arguments: RenderArguments) -> Result<Answer, Refusal> {
    let RenderArguments { width, height, camera, copy, software, overwrite, .. } = arguments;
    let most = call.state.limits.picture_pixels;
    if u64::from(width) * u64::from(height) > u64::from(most) {
        return Err(Refusal::new(format!(
            "A picture can have at most {most} pixels, such as 1920 by 1080. Choose a smaller \
             `width` or `height`."
        )));
    }
    let model = call.state.models.get(&arguments.model)?;
    let session = model.session()?;
    let is_saved = arguments.file.is_some();
    let request = RenderRequest {
        width,
        height,
        camera,
        copy,
        software,
        overwrite,
        ..RenderRequest::file(arguments.file.unwrap_or_default())
    };
    let (image, summary) = if is_saved {
        session.render_with(&request, &call.files())?
    } else {
        session.draw(&request)?
    };
    let mut png = Vec::new();
    image.encode(&mut png).map_err(|_| Refusal::new("The picture could not be made."))?;
    let answer = Answer::new("This is the model now.")
        .with("time_s", &session.time())
        .with("width_pixels", &summary.width)
        .with("height_pixels", &summary.height)
        .with("drawn_by", &summary.device)
        .with("warnings", &summary.warnings)
        .with_png(png);
    Ok(if is_saved { answer.with("file", &summary.path) } else { answer })
}
