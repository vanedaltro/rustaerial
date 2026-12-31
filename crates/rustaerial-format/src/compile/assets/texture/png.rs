//! Pictures in memory, and in PNG files.

use std::io::Cursor;

use ::png::{BitDepth, ColorType, Decoder, Limits, Transformations};

/// Rows of pixels from the top, each from the left.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Picture {
    pub width: usize,
    pub height: usize,
    pub channels: usize,
    pub pixels: Vec<u8>,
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
        room: usize,
    ) -> Result<Self, String> {
        let size = width.saturating_mul(height);
        if size.saturating_mul(3) > room {
            return Err(too_large(width, height));
        }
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
    room: usize,
) -> Result<(Picture, bool), String> {
    let broken = |error: ::png::DecodingError| format!("is no PNG file that can be read: {error}");
    // Nothing is larger than the picture itself with 16 bits for each of four channels.
    let limits = Limits { bytes: room.saturating_mul(4) };
    let mut decoder = Decoder::new_with_limits(Cursor::new(content), limits);
    // Colours from a list become colours, and all numbers get 8 bits.
    decoder.set_transformations(Transformations::EXPAND | Transformations::STRIP_16);
    let mut reader = decoder.read_info().map_err(broken)?;
    let info = reader.info();
    let (width, height, is_srgb) = (info.width as usize, info.height as usize, info.srgb.is_some());
    // Known before there is memory for it.
    if width.saturating_mul(height).saturating_mul(channels) > room {
        return Err(too_large(width, height));
    }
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
