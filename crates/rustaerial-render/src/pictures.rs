//! The pictures on surfaces, on the card.

use rustaerial_model::scene::{Texture as Picture, TextureKind};
use wgpu::{
    AddressMode, BindGroup, BindGroupDescriptor, BindGroupEntry, BindGroupLayout,
    BindGroupLayoutDescriptor, BindGroupLayoutEntry, BindingResource, BindingType, Extent3d,
    FilterMode, MipmapFilterMode, Origin3d, Sampler, SamplerBindingType, SamplerDescriptor,
    ShaderStages, TexelCopyBufferLayout, TexelCopyTextureInfo, TextureAspect, TextureDescriptor,
    TextureDimension, TextureFormat, TextureSampleType, TextureUsages, TextureView,
    TextureViewDescriptor, TextureViewDimension,
};

use crate::Gpu;
use crate::instance::linear;

/// A picture that a world shows.
#[derive(Clone, Debug)]
pub(crate) struct Shown {
    pub picture: Picture,
    /// Whether light goes through where the picture says so.
    pub has_opacity: bool,
}

impl Shown {
    /// Whether light goes through at any place.
    pub fn is_clear(&self) -> bool {
        self.has_opacity
            && self.picture.channels == 4
            && self.picture.pixels.iter().skip(3).step_by(4).any(|&opacity| opacity < 255)
    }

    /// Whether it has all pixels that its size says.
    pub fn is_whole(&self) -> bool {
        let Picture { width, height, channels, pixels, kind, .. } = &self.picture;
        let size = width.checked_mul(*height).and_then(|size| size.checked_mul(*channels));
        let is_shaped = *kind == TextureKind::Flat || height == width || *height == 6 * width;
        is_shaped
            && matches!(channels, 1 | 3 | 4)
            && !pixels.is_empty()
            && size == Some(pixels.len())
    }

    /// The sides of a cube, or the one side of a flat picture, with four bytes each pixel.
    fn sides(&self) -> Vec<Level> {
        let Picture { width, height, channels, pixels, kind, .. } = &self.picture;
        let (count, side_height) =
            if *kind == TextureKind::Flat { (1, *height) } else { (6, *width) };
        let size = width * side_height * channels;
        let side = |number: usize| {
            // With only one side, all are the same.
            let from = if *height == side_height { 0 } else { number * size };
            let mut bytes = Vec::with_capacity(width * side_height * 4);
            for pixel in pixels[from..from + size].chunks_exact(*channels) {
                bytes.extend(match *pixel {
                    [red, green, blue] => [red, green, blue, 255],
                    [red, green, blue, opacity] => {
                        [red, green, blue, if self.has_opacity { opacity } else { 255 }]
                    }
                    [grey, ..] => [grey, grey, grey, 255],
                    [] => [255; 4],
                });
            }
            Level { width: *width, height: side_height, bytes }
        };
        (0..count).map(side).collect()
    }
}

/// A picture in one size: rows of pixels with four sRGB bytes.
struct Level {
    width: usize,
    height: usize,
    bytes: Vec<u8>,
}

/// Turns bytes into amounts of light and back.
struct Tables {
    light: [f32; 256],
    /// For the amounts 0 to 1 in even steps, which are fine enough for the darkest bytes.
    byte: Vec<u8>,
}

impl Tables {
    fn new() -> Self {
        let light = std::array::from_fn(|byte| {
            linear(f32::from(u8::try_from(byte).unwrap_or(u8::MAX)) / 255.0)
        });
        let mut byte = Vec::with_capacity(1 << 14);
        let mut next = 0_u8;
        for step in 0..1_u16 << 14 {
            let amount = f32::from(step) / f32::from((1_u16 << 14) - 1);
            // The nearest byte: the next one, from the middle between both on.
            while next < 255 {
                let middle = f32::midpoint(light[usize::from(next)], light[usize::from(next) + 1]);
                if amount < middle {
                    break;
                }
                next += 1;
            }
            byte.push(next);
        }
        Self { light, byte }
    }

    fn byte(&self, amount: f32) -> u8 {
        let last = self.byte.len() - 1;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "0 to 1")]
        #[allow(clippy::cast_precision_loss, reason = "it is small")]
        let at = (amount * last as f32 + 0.5) as usize;
        self.byte[at.min(last)]
    }
}

impl Level {
    /// The picture in half its size. Each pixel is the middle of four, as amounts of light.
    fn half(&self, tables: &Tables) -> Self {
        let (width, height) = ((self.width / 2).max(1), (self.height / 2).max(1));
        let mut bytes = Vec::with_capacity(width * height * 4);
        for row in 0..height {
            for column in 0..width {
                let mut sums = [0.0_f32; 4];
                for (down, right) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                    let row = (2 * row + down).min(self.height - 1);
                    let column = (2 * column + right).min(self.width - 1);
                    let at = (row * self.width + column) * 4;
                    for (part, sum) in sums.iter_mut().enumerate() {
                        let byte = self.bytes[at + part];
                        *sum += if part == 3 {
                            f32::from(byte)
                        } else {
                            tables.light[usize::from(byte)]
                        };
                    }
                }
                let [red, green, blue, opacity] = sums.map(|sum| sum / 4.0);
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "a byte"
                )]
                let opacity = (opacity + 0.5) as u8;
                bytes.extend([tables.byte(red), tables.byte(green), tables.byte(blue), opacity]);
            }
        }
        Self { width, height, bytes }
    }

    fn is_last(&self) -> bool {
        (self.width, self.height) == (1, 1)
    }
}

/// Puts pictures onto a card.
pub(crate) struct Loader {
    pub layout: BindGroupLayout,
    sampler: Sampler,
    tables: Tables,
}

impl Loader {
    /// `sharpness` is the most places along a steep view that are mixed for a pixel.
    pub fn new(gpu: &Gpu, sharpness: u16) -> Self {
        let entry = |binding, ty| BindGroupLayoutEntry {
            binding,
            visibility: ShaderStages::FRAGMENT,
            ty,
            count: None,
        };
        let picture = |view_dimension| BindingType::Texture {
            sample_type: TextureSampleType::Float { filterable: true },
            view_dimension,
            multisampled: false,
        };
        let layout = gpu.device.create_bind_group_layout(&BindGroupLayoutDescriptor {
            label: Some("picture on a surface"),
            entries: &[
                entry(0, picture(TextureViewDimension::D2)),
                entry(1, picture(TextureViewDimension::Cube)),
                entry(2, BindingType::Sampler(SamplerBindingType::Filtering)),
            ],
        });
        let sampler = gpu.device.create_sampler(&SamplerDescriptor {
            label: Some("picture on a surface"),
            address_mode_u: AddressMode::Repeat,
            address_mode_v: AddressMode::Repeat,
            mag_filter: FilterMode::Linear,
            min_filter: FilterMode::Linear,
            mipmap_filter: MipmapFilterMode::Linear,
            anisotropy_clamp: sharpness,
            ..SamplerDescriptor::default()
        });
        Self { layout, sampler, tables: Tables::new() }
    }

    /// One group for no picture, and one for each of these.
    pub fn load(&self, gpu: &Gpu, pictures: &[Shown]) -> Vec<BindGroup> {
        let white = |count: usize| {
            (0..count).map(|_| Level { width: 1, height: 1, bytes: vec![255; 4] }).collect()
        };
        let (flat, cube) = (self.view(gpu, white(1)), self.view(gpu, white(6)));
        let mut groups = vec![self.group(gpu, &flat, &cube)];
        for shown in pictures {
            let view = self.view(gpu, shown.sides());
            groups.push(if shown.picture.kind == TextureKind::Flat {
                self.group(gpu, &view, &cube)
            } else {
                self.group(gpu, &flat, &view)
            });
        }
        groups
    }

    fn group(&self, gpu: &Gpu, flat: &TextureView, cube: &TextureView) -> BindGroup {
        gpu.device.create_bind_group(&BindGroupDescriptor {
            label: Some("picture on a surface"),
            layout: &self.layout,
            entries: &[
                BindGroupEntry { binding: 0, resource: BindingResource::TextureView(flat) },
                BindGroupEntry { binding: 1, resource: BindingResource::TextureView(cube) },
                BindGroupEntry { binding: 2, resource: BindingResource::Sampler(&self.sampler) },
            ],
        })
    }

    /// Loads one side, or the six of a cube, in all sizes down to one pixel.
    fn view(&self, gpu: &Gpu, mut sides: Vec<Level>) -> TextureView {
        // What is too large for this card gets as large as it can have it.
        let most = gpu.largest_side() as usize;
        while sides.iter().any(|side| side.width.max(side.height) > most) {
            sides = sides.iter().map(|side| side.half(&self.tables)).collect();
        }
        let extent = |level: &Level, layers| Extent3d {
            // Not above `most`, which has 32 bits.
            width: u32::try_from(level.width).unwrap_or(u32::MAX),
            height: u32::try_from(level.height).unwrap_or(u32::MAX),
            depth_or_array_layers: layers,
        };
        let is_cube = sides.len() == 6;
        let size = extent(&sides[0], if is_cube { 6 } else { 1 });
        let texture = gpu.device.create_texture(&TextureDescriptor {
            label: Some("picture on a surface"),
            size,
            mip_level_count: size.width.max(size.height).ilog2() + 1,
            sample_count: 1,
            dimension: TextureDimension::D2,
            format: TextureFormat::Rgba8UnormSrgb,
            usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        for (layer, side) in (0..).zip(sides) {
            let mut level = side;
            for number in 0.. {
                let size = extent(&level, 1);
                gpu.queue.write_texture(
                    TexelCopyTextureInfo {
                        texture: &texture,
                        mip_level: number,
                        origin: Origin3d { x: 0, y: 0, z: layer },
                        aspect: TextureAspect::All,
                    },
                    &level.bytes,
                    TexelCopyBufferLayout {
                        offset: 0,
                        bytes_per_row: Some(size.width * 4),
                        rows_per_image: None,
                    },
                    size,
                );
                if level.is_last() {
                    break;
                }
                level = level.half(&self.tables);
            }
        }
        texture.create_view(&TextureViewDescriptor {
            dimension: Some(if is_cube {
                TextureViewDimension::Cube
            } else {
                TextureViewDimension::D2
            }),
            ..TextureViewDescriptor::default()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_the_size_has_the_middle_of_the_light() {
        let tables = Tables::new();
        // Every byte is itself again.
        for byte in 0..=255_u8 {
            assert_eq!(tables.byte(tables.light[usize::from(byte)]), byte);
        }
        let bytes = [[0; 4], [255; 4], [255; 4], [0; 4], [9, 9, 9, 9], [9, 9, 9, 9]].concat();
        let level = Level { width: 2, height: 3, bytes };
        // Half of the light is 188, not 128.
        assert_eq!(level.half(&tables).bytes, [188, 188, 188, 128]);
        let narrow = Level { width: 1, height: 2, bytes: [[7; 4], [7; 4]].concat() };
        assert_eq!(narrow.half(&tables).bytes, [7; 4]);
    }
}
