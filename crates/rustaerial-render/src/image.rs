//! Pictures in memory and in files.

use std::fs::{self, File, OpenOptions};
use std::io::{self, BufWriter, ErrorKind, Write};
use std::path::Path;

use crate::RenderError;

/// In which order a pixel has its bytes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PixelOrder {
    /// Red, green, blue, opacity, as files and learning libraries want it.
    #[default]
    Rgba,
    /// Blue, green, red, opacity, as GPUI wants it.
    Bgra,
}

/// A colour picture: rows from top to bottom, pixels from left to right, four bytes each
/// without gaps. The bytes are sRGB values, as in files and on screens. Opacity is always
/// 255.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Image {
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) order: PixelOrder,
    pub(crate) pixels: Vec<u8>,
}

impl Image {
    /// The width in pixels.
    #[must_use]
    pub fn width(&self) -> u32 {
        self.width
    }

    /// The height in pixels.
    #[must_use]
    pub fn height(&self) -> u32 {
        self.height
    }

    /// The order of the bytes of a pixel.
    #[must_use]
    pub fn order(&self) -> PixelOrder {
        self.order
    }

    /// All bytes.
    #[must_use]
    pub fn pixels(&self) -> &[u8] {
        &self.pixels
    }

    /// Gives the bytes away without copying them.
    #[must_use]
    pub fn into_pixels(self) -> Vec<u8> {
        self.pixels
    }

    /// Red, green, blue and opacity of a pixel. The first one is at the top left. `None`
    /// outside of the picture.
    #[must_use]
    pub fn pixel(&self, column: u32, row: u32) -> Option<[u8; 4]> {
        if column >= self.width || row >= self.height {
            return None;
        }
        let at = (row as usize * self.width as usize + column as usize) * 4;
        let &[a, green, b, opacity] = self.pixels.get(at..at + 4)? else { return None };
        Some(match self.order {
            PixelOrder::Rgba => [a, green, b, opacity],
            PixelOrder::Bgra => [b, green, a, opacity],
        })
    }

    /// Writes the picture as a PNG file. Half a file never stays behind.
    ///
    /// # Errors
    ///
    /// [`RenderError::File`] if the file exists and may not be replaced, or cannot be
    /// written.
    pub fn write_png(&self, path: &Path, overwrite: bool) -> Result<(), RenderError> {
        let failed = |error: &io::Error| RenderError::File {
            path: path.to_owned(),
            problem: match error.kind() {
                ErrorKind::AlreadyExists => {
                    "this file exists already, and may not be replaced".into()
                }
                _ => error.to_string(),
            },
        };
        // In memory first, so that only the disk can be in the way of a file that is
        // there already.
        let mut content = Vec::new();
        self.encode(&mut content).map_err(|error| failed(&error))?;
        let mut options = OpenOptions::new();
        options.write(true);
        let file = if overwrite {
            options.create(true).truncate(true).open(path)
        } else {
            options.create_new(true).open(path)
        };
        let mut file: File = file.map_err(|error| failed(&error))?;
        file.write_all(&content).map_err(|error| {
            // It may be a device or a pipe, which has nothing to remove.
            let _ = fs::remove_file(path);
            failed(&error)
        })
    }

    /// Writes the picture in the PNG format.
    ///
    /// # Errors
    ///
    /// Those of `out`, or if the picture has no pixels.
    pub fn encode(&self, out: impl Write) -> io::Result<()> {
        let mut encoder = png::Encoder::new(BufWriter::new(out), self.width, self.height);
        // Opacity says nothing, and most programs show a file without it faster.
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        encoder.set_source_srgb(png::SrgbRenderingIntent::Perceptual);
        let mut writer = encoder.write_header()?;
        let mut colors = Vec::with_capacity(self.pixels.len() / 4 * 3);
        for &[a, green, b, _] in self.pixels.as_chunks().0 {
            colors.extend(match self.order {
                PixelOrder::Rgba => [a, green, b],
                PixelOrder::Bgra => [b, green, a],
            });
        }
        writer.write_image_data(&colors)?;
        writer.finish()?;
        Ok(())
    }
}

/// How far everything in a picture is away, in metres along the axis of the camera, which
/// is less than along the line of sight. Rows from top to bottom. Infinite where nothing
/// is.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DepthImage {
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) distances: Vec<f32>,
}

impl DepthImage {
    /// The width in pixels.
    #[must_use]
    pub fn width(&self) -> u32 {
        self.width
    }

    /// The height in pixels.
    #[must_use]
    pub fn height(&self) -> u32 {
        self.height
    }

    /// All distances.
    #[must_use]
    pub fn distances(&self) -> &[f32] {
        &self.distances
    }

    /// The distance at a pixel. The first one is at the top left. `None` outside of the
    /// picture.
    #[must_use]
    pub fn distance(&self, column: u32, row: u32) -> Option<f32> {
        if column >= self.width || row >= self.height {
            return None;
        }
        self.distances.get(row as usize * self.width as usize + column as usize).copied()
    }
}

/// Which body and shape is at each pixel. Rows from top to bottom. -1 where nothing is,
/// or a tendon.
///
/// As in a [`DepthImage`], shapes that let light through do not count.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SegmentImage {
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) bodies: Vec<i32>,
    pub(crate) shapes: Vec<i32>,
}

impl SegmentImage {
    /// The width in pixels.
    #[must_use]
    pub fn width(&self) -> u32 {
        self.width
    }

    /// The height in pixels.
    #[must_use]
    pub fn height(&self) -> u32 {
        self.height
    }

    /// The numbers of the bodies in the model. 0 is the world.
    #[must_use]
    pub fn bodies(&self) -> &[i32] {
        &self.bodies
    }

    /// The numbers of the shapes in [`Scene::shapes`](rustaerial_model::scene::Scene::shapes).
    #[must_use]
    pub fn shapes(&self) -> &[i32] {
        &self.shapes
    }

    /// The body and the shape at a pixel. The first one is at the top left. `None` outside of
    /// the picture, and where nothing is.
    #[must_use]
    pub fn at(&self, column: u32, row: u32) -> Option<(usize, usize)> {
        if column >= self.width || row >= self.height {
            return None;
        }
        let at = row as usize * self.width as usize + column as usize;
        let number = |list: &[i32]| usize::try_from(*list.get(at)?).ok();
        number(&self.bodies).zip(number(&self.shapes))
    }
}

/// What several cameras see in several copies of a world, see
/// [`Renderer::draw_copies`](crate::Renderer::draw_copies).
///
/// Each list is flat, with the indices `[copy, camera, row, column]`, the last one of which
/// changes fastest. Rows go from top to bottom. A list that was not asked for is empty.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CameraImages {
    /// The number of copies.
    pub copies: usize,
    /// The number of cameras in each.
    pub cameras: usize,
    /// The columns of each picture.
    pub width: usize,
    /// The rows of each picture.
    pub height: usize,
    /// Red, green and blue of each pixel, as sRGB values.
    pub colors: Vec<u8>,
    /// Metres along the axis of the camera, as in a [`DepthImage`].
    pub depths: Vec<f32>,
    /// The number of the body, as in a [`SegmentImage`].
    pub bodies: Vec<i32>,
    /// The number of the shape.
    pub shapes: Vec<i32>,
}
