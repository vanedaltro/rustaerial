//! Memory for pictures on the card, and the way back from there.

use std::sync::mpsc;

use wgpu::{
    Buffer, BufferDescriptor, BufferUsages, CommandEncoder, Extent3d, MapMode, Origin3d, PollType,
    TexelCopyBufferInfo, TexelCopyBufferLayout, TexelCopyTextureInfo, Texture, TextureAspect,
    TextureDescriptor, TextureDimension, TextureFormat, TextureUsages, TextureView,
    TextureViewDescriptor,
};

use crate::{Gpu, RenderError};

pub(crate) const COLOR: TextureFormat = TextureFormat::Rgba8UnormSrgb;
pub(crate) const DEPTH: TextureFormat = TextureFormat::Depth32Float;
/// The numbers of a body and a shape.
pub(crate) const NUMBERS: TextureFormat = TextureFormat::Rg32Sint;
/// How many places of each pixel are looked at, so that edges are smooth. Every card can
/// do four.
pub(crate) const SAMPLES: u32 = 4;

/// What a target is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Purpose {
    /// Colours with smooth edges.
    Color,
    /// Distances, seen at the middle of each pixel.
    Depth,
    /// The numbers of bodies and shapes, and distances.
    Numbers,
}

/// Memory for pictures of one size.
pub(crate) struct Target {
    pub width: u32,
    pub height: u32,
    purpose: Purpose,
    /// Four colours for each pixel.
    pub smooth: Option<TextureView>,
    pub depth: TextureView,
    /// Colours or numbers.
    pub result: Option<TextureView>,
    /// First colours or numbers, if there are any, and then distances, if they are read.
    outputs: Vec<Output>,
}

/// What is read.
struct Output {
    texture: Texture,
    buffer: Buffer,
    /// The bytes of a pixel.
    pixel: u32,
}

/// The bytes of an output, with a gap after each row.
pub(crate) struct Bytes<'b> {
    /// Its number.
    pub output: usize,
    all: &'b [u8],
    stride: usize,
    pixel: usize,
}

impl Bytes<'_> {
    /// The rows of the part with this upper left corner and size.
    pub fn rows(&self, corner: [u32; 2], [width, height]: [u32; 2]) -> impl Iterator<Item = &[u8]> {
        let [left, top] = corner.map(|side| side as usize);
        let from = left * self.pixel;
        let to = from + width as usize * self.pixel;
        let rows = self.all.chunks(self.stride).skip(top).take(height as usize);
        rows.filter_map(move |row| row.get(from..to))
    }
}

impl Target {
    pub fn new(gpu: &Gpu, [width, height]: [u32; 2], purpose: Purpose) -> Self {
        let texture = |label, format, samples, usage| {
            gpu.device.create_texture(&TextureDescriptor {
                label: Some(label),
                size: Extent3d { width, height, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: samples,
                dimension: TextureDimension::D2,
                format,
                usage,
                view_formats: &[],
                texture_binding_view_dimension: None,
            })
        };
        let view = |texture: &Texture| texture.create_view(&TextureViewDescriptor::default());
        let output = |texture: Texture, pixel: u32| {
            let buffer = gpu.device.create_buffer(&BufferDescriptor {
                label: Some("read"),
                size: u64::from(stride(width, pixel)) * u64::from(height),
                usage: BufferUsages::COPY_DST | BufferUsages::MAP_READ,
                mapped_at_creation: false,
            });
            Output { texture, buffer, pixel }
        };
        let drawn = TextureUsages::RENDER_ATTACHMENT;
        let read = drawn | TextureUsages::COPY_SRC;
        if purpose == Purpose::Color {
            let depth = view(&texture("depth", DEPTH, SAMPLES, drawn));
            let smooth = view(&texture("smooth picture", COLOR, SAMPLES, drawn));
            let picture = texture("picture", COLOR, 1, read);
            let result = Some(view(&picture));
            let outputs = vec![output(picture, 4)];
            return Self { width, height, purpose, smooth: Some(smooth), depth, result, outputs };
        }
        let mut outputs = Vec::new();
        let mut result = None;
        if purpose == Purpose::Numbers {
            let numbers = texture("numbers", NUMBERS, 1, read);
            result = Some(view(&numbers));
            outputs.push(output(numbers, 8));
        }
        let distances = texture("depth", DEPTH, 1, read);
        let depth = view(&distances);
        outputs.push(output(distances, 4));
        Self { width, height, purpose, smooth: None, depth, result, outputs }
    }

    /// Makes a target, if this one is of another size or kind.
    pub fn ensure(slot: &mut Option<Self>, gpu: &Gpu, size: [u32; 2], purpose: Purpose) {
        let fits =
            |target: &Self| [target.width, target.height] == size && target.purpose == purpose;
        if !slot.as_ref().is_some_and(fits) {
            // The old one goes first, because a card can be nearly full.
            *slot = None;
            *slot = Some(Self::new(gpu, size, purpose));
        }
    }

    /// Lets the card work, waits for it, and calls `take` with each output.
    pub fn finish(
        &self,
        gpu: &Gpu,
        mut encoder: CommandEncoder,
        take: &mut dyn FnMut(&Bytes<'_>),
    ) -> Result<(), RenderError> {
        let size = Extent3d { width: self.width, height: self.height, depth_or_array_layers: 1 };
        for output in &self.outputs {
            encoder.copy_texture_to_buffer(
                TexelCopyTextureInfo {
                    texture: &output.texture,
                    mip_level: 0,
                    origin: Origin3d::ZERO,
                    aspect: TextureAspect::All,
                },
                TexelCopyBufferInfo {
                    buffer: &output.buffer,
                    layout: TexelCopyBufferLayout {
                        offset: 0,
                        bytes_per_row: Some(stride(self.width, output.pixel)),
                        rows_per_image: None,
                    },
                },
                size,
            );
        }
        let submission = gpu.queue.submit([encoder.finish()]);
        let (sender, receiver) = mpsc::channel();
        for output in &self.outputs {
            let sender = sender.clone();
            output.buffer.map_async(MapMode::Read, .., move |result| {
                // Nobody listens only after an error, which is reported already.
                let _ = sender.send(result);
            });
        }
        let waited =
            gpu.device.poll(PollType::Wait { submission_index: submission, timeout: None });
        // What the driver reported says more than that the memory cannot be read.
        gpu.check()?;
        let driver = |why: String| RenderError::Driver(why);
        waited.map_err(|error| driver(error.to_string()))?;
        for _ in &self.outputs {
            match receiver.try_recv() {
                Ok(Ok(())) => {}
                Ok(Err(error)) => return Err(driver(error.to_string())),
                Err(_) => return Err(driver("the picture did not arrive".into())),
            }
        }
        for (number, output) in self.outputs.iter().enumerate() {
            let bytes = output.buffer.get_mapped_range(..);
            let bytes = bytes.map_err(|error| driver(error.to_string()))?;
            take(&Bytes {
                output: number,
                all: &bytes,
                stride: stride(self.width, output.pixel) as usize,
                pixel: output.pixel as usize,
            });
            drop(bytes);
            output.buffer.unmap();
        }
        Ok(())
    }
}

/// The bytes from one row to the next, which cards want as a multiple of 256.
fn stride(width: u32, pixel: u32) -> u32 {
    (width * pixel).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT)
}
