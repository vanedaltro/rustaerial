//! Pictures in memory, and in PNG files.

use std::io::Cursor;

use ::png::{BitDepth, ColorType, Decoder, Limits, Transformations};

use crate::files::Files;
use crate::memory::reserve;

/// Rows of pixels from the top, each from the left.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Picture {
    pub width: usize,
    pub height: usize,
    pub channels: usize,
    pub pixels: Vec<u8>,
}

/// Where pictures may take memory.
#[derive(Clone, Copy)]
pub(super) struct Room<'f> {
    /// The most bytes of the next picture.
    pub bytes: usize,
    pub files: &'f dyn Files,
}

impl Room<'_> {
    /// Asks for a picture before there is memory for it. The error completes the sentence
    /// "the texture ...".
    fn take(self, width: usize, height: usize, channels: usize) -> Result<(), String> {
        let size = width.saturating_mul(height).saturating_mul(channels);
        if size > self.bytes {
            return Err(too_large(width, height));
        }
        // Reading a file or making a cube of it needs a second one for a moment.
        reserve(self.files, size, 2).map_err(|problem| format!("cannot be made: {problem}"))
    }
}

/// A colour from 0 to 1 as bytes. MuJoCo cuts off what is behind the point.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "that is the rule")]
pub(super) fn bytes(color: [f64; 3]) -> [u8; 3] {
    color.map(|part| (255.0 * part) as u8)
}

impl Picture {
    /// One colour everywhere. The error completes the sentence "the texture ...".
    pub fn filled(
        width: usize,
        height: usize,
        color: [f64; 3],
        room: Room<'_>,
    ) -> Result<Self, String> {
        let size = width.saturating_mul(height);
        room.take(width, height, 3)?;
        Ok(Self { width, height, channels: 3, pixels: bytes(color).repeat(size) })
    }

    /// Exchanges left and right, and top and bottom.
    pub fn flip(&mut self, is_mirrored: bool, is_upside_down: bool) {
        let row = self.width * self.channels;
        if is_mirrored {
            for row in self.pixels.chunks_exact_mut(row) {
                row.reverse();
                // The bytes of each pixel are now the wrong way round.
                row.chunks_exact_mut(self.channels).for_each(<[u8]>::reverse);
            }
        }
        if is_upside_down {
            let half = self.height / 2 * row;
            let (top, bottom) = self.pixels.split_at_mut(half);
            for (one, other) in top.chunks_exact_mut(row).zip(bottom.rchunks_exact_mut(row)) {
                one.swap_with_slice(other);
            }
        }
    }
}

fn too_large(width: usize, height: usize) -> String {
    let most = super::MOST_BYTES;
    format!("has {width} by {height} pixels, so all textures together need more than {most} bytes")
}

/// Reads a file with 1, 3 or 4 channels, whatever it has itself, and says whether it is marked
/// as sRGB. The error completes the sentence "the file ...".
pub(super) fn read_png(
    content: &[u8],
    channels: usize,
    room: Room<'_>,
) -> Result<(Picture, bool), String> {
    let broken = |error: ::png::DecodingError| format!("is no PNG file that can be read: {error}");
    // For what is beside the picture, such as a profile of colours, which can be packed
    // very tightly, and for one row. The picture itself is counted below.
    let limits = Limits { bytes: room.bytes.min(1 << 26) };
    let mut decoder = Decoder::new_with_limits(Cursor::new(content), limits);
    // Colours from a list become colours, and all numbers get 8 bits.
    decoder.set_transformations(Transformations::EXPAND | Transformations::STRIP_16);
    let mut reader = decoder.read_info().map_err(broken)?;
    let info = reader.info();
    let (width, height, is_srgb) = (info.width as usize, info.height as usize, info.srgb.is_some());
    // Known before there is memory for it.
    room.take(width, height, channels)?;
    let (kind, depth) = reader.output_color_type();
    let own = match (kind, depth) {
        (ColorType::Grayscale, BitDepth::Eight) => 1,
        (ColorType::GrayscaleAlpha, BitDepth::Eight) => 2,
        (ColorType::Rgb, BitDepth::Eight) => 3,
        (ColorType::Rgba, BitDepth::Eight) => 4,
        _ => return Err("has a kind of colours that is not supported".into()),
    };
    let size = reader.output_buffer_size().ok_or_else(|| too_large(width, height))?;
    let mut read = vec![0; size];
    reader.next_frame(&mut read).map_err(broken)?;
    let pixels = if own == channels {
        read
    } else {
        let mut pixels = Vec::with_capacity(width * height * channels);
        for pixel in read.chunks_exact(own) {
            let (color, opacity) = match *pixel {
                [grey] => ([grey; 3], 255),
                [grey, opacity] => ([grey; 3], opacity),
                [red, green, blue] => ([red, green, blue], 255),
                [red, green, blue, opacity, ..] => ([red, green, blue], opacity),
                [] => continue,
            };
            // For one channel, MuJoCo takes the red one.
            pixels.extend(color.into_iter().chain([opacity]).take(channels));
        }
        pixels
    };
    Ok((Picture { width, height, channels, pixels }, is_srgb))
}
