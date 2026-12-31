//! Draws worlds into pictures in the memory of the card, and reads them back.

use std::ops::Range;

use wgpu::{
    BindGroup, BindGroupDescriptor, BindGroupEntry, BindGroupLayout, BindingResource, Buffer,
    BufferBinding, BufferDescriptor, BufferSize, BufferUsages, Color, CommandEncoder,
    CommandEncoderDescriptor, IndexFormat, LoadOp, Operations, RenderPass,
    RenderPassColorAttachment, RenderPassDepthStencilAttachment, RenderPassDescriptor, StoreOp,
    TextureView,
};

use crate::instance::{INSTANCE_SIZE, linear};
use crate::pictures::Loader;
use crate::pipelines::{Pipelines, ShadowMap, frame_layout, shadow_layout};
use crate::plan::{FRAME_BYTES, Plan, Planned, Request, Tile};
use crate::shadow::SHADOW_SIZE;
use crate::target::{Bytes, Purpose, Target};
use crate::world::BatchKind;
use crate::{
    Camera, CameraImages, DepthImage, Gpu, Image, Overlay, PixelOrder, RenderError, Rgba,
    SegmentImage, World,
};

/// The colour behind everything.
const BACKGROUND: Rgba = [0.80, 0.87, 0.94, 1.0];

/// The most pixels along a side of the picture that many cameras share, unless one of them
/// needs more.
const SHARED_SIZE: u32 = 2048;
/// The most views in it.
const SHARED_VIEWS: u32 = 256;
/// The pixels of a shadow for one camera of many. Each has a shadow map of its own, which never
/// depends on the others, so a camera always sees the same.
const SMALL_SHADOW: u32 = 512;
/// How many of these are beside each other.
const SMALL_SHADOWS: u32 = 8;

/// What to draw for many copies, see [`Renderer::draw_copies`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CameraRequest {
    /// The numbers of the cameras in the model.
    pub cameras: Vec<usize>,
    /// The columns of each picture.
    pub width: u32,
    /// The rows of each picture.
    pub height: u32,
    /// Whether to fill in colours.
    pub color: bool,
    /// Whether to fill in distances.
    pub depth: bool,
    /// Whether to fill in the numbers of bodies and shapes.
    pub segmentation: bool,
}

/// Draws worlds with one graphics card.
///
/// It keeps the memory for pictures of the last size and the triangles of the last world,
/// so use one for each size and world that take turns often.
pub struct Renderer {
    gpu: Gpu,
    pipelines: Pipelines,
    loader: Loader,
    frame_layout: BindGroupLayout,
    shadow_layout: BindGroupLayout,
    frames: Buffer,
    frame_group: BindGroup,
    instances: Buffer,
    shadow: ShadowMap,
    /// For many copies, once they were asked for.
    small_shadows: Option<ShadowMap>,
    content: Option<Content>,
    target: Option<Target>,
    measured: Option<Target>,
    shared: Option<Target>,
    shared_measured: Option<Target>,
    // Kept for its memory.
    plan: Plan,
}

/// The triangles and pictures of a world on the card.
struct Content {
    world: u64,
    vertices: Buffer,
    indices: Buffer,
    parts: Vec<Range<u32>>,
    /// First that of no picture.
    pictures: Vec<BindGroup>,
    sky: Option<usize>,
}

impl Renderer {
    /// Prepares drawing with this card, which takes some milliseconds.
    ///
    /// # Errors
    ///
    /// If the driver refuses it.
    pub fn new(gpu: Gpu) -> Result<Self, RenderError> {
        // So that a floor is sharp far away too. Cards that cannot do it take one place.
        Self::with_sharpness(gpu, 8)
    }

    /// For tests that compare pictures of several cards: each has its own way to mix more than
    /// one place, so only with 1 do they draw small and steep textures alike.
    #[doc(hidden)]
    pub fn with_sharpness(gpu: Gpu, sharpness: u16) -> Result<Self, RenderError> {
        let _turn = gpu.turn();
        let loader = Loader::new(&gpu, sharpness);
        let (frame_layout, shadow_layout) = (frame_layout(&gpu), shadow_layout(&gpu));
        let pipelines = Pipelines::new(&gpu, &frame_layout, &shadow_layout, &loader.layout);
        let (frames, frame_group) = frame_buffer(&gpu, &frame_layout, 4096);
        let instances = buffer(&gpu, "instances", 64 * INSTANCE_SIZE * 4, BufferUsages::VERTEX);
        let shadow = ShadowMap::new(&gpu, &shadow_layout, SHADOW_SIZE);
        gpu.check()?;
        Ok(Self {
            gpu,
            pipelines,
            loader,
            frame_layout,
            shadow_layout,
            frames,
            frame_group,
            instances,
            shadow,
            small_shadows: None,
            content: None,
            target: None,
            measured: None,
            shared: None,
            shared_measured: None,
            plan: Plan::default(),
        })
    }

    /// The card.
    #[must_use]
    pub fn gpu(&self) -> &Gpu {
        &self.gpu
    }

    /// Draws what a camera sees, and waits for the picture.
    ///
    /// `image` gets the size and order that are asked for, and keeps its memory if it is
    /// large enough. After an error it means nothing.
    ///
    /// # Errors
    ///
    /// If the size or camera makes no sense, or the card fails. After
    /// [`RenderError::DeviceLost`], this renderer cannot draw any more.
    pub fn draw(
        &mut self,
        world: &World,
        camera: &Camera,
        overlay: &Overlay,
        size: [u32; 2],
        order: PixelOrder,
        image: &mut Image,
    ) -> Result<(), RenderError> {
        let _turn = self.gpu.turn();
        self.prepare(world, camera, overlay, size, order)?;
        Target::ensure(&mut self.target, &self.gpu, size, Purpose::Color);
        let Some(target) = &self.target else { return Ok(()) };
        let mut encoder = self.begin();
        self.draw_shadows(&mut encoder, &self.shadow);
        self.draw_colors(&mut encoder, target, size, order, &self.shadow);
        image.pixels.clear();
        // All at once: growing leaves more than a gigabyte each second to free.
        image.pixels.reserve_exact(size[0] as usize * size[1] as usize * 4);
        let pixels = &mut image.pixels;
        target.finish(&self.gpu, encoder, &mut |bytes| {
            bytes.rows([0; 2], size).for_each(|row| pixels.extend_from_slice(row));
        })?;
        [image.width, image.height] = size;
        image.order = order;
        Ok(())
    }

    /// Measures how far everything is away that hides what is behind it. Shapes that let
    /// light through do not count.
    ///
    /// # Errors
    ///
    /// As for [`draw`](Self::draw).
    pub fn draw_depth(
        &mut self,
        world: &World,
        camera: &Camera,
        size: [u32; 2],
        image: &mut DepthImage,
    ) -> Result<(), RenderError> {
        let distances = &mut image.distances;
        distances.clear();
        distances.reserve_exact(size[0] as usize * size[1] as usize);
        self.measure(world, camera, size, Purpose::Depth, &mut |view, bytes| {
            add_distances(view, bytes, size, distances);
        })?;
        [image.width, image.height] = size;
        Ok(())
    }

    /// Finds which body and shape is at each pixel. Shapes that let light through do not
    /// count.
    ///
    /// # Errors
    ///
    /// As for [`draw`](Self::draw).
    pub fn draw_segments(
        &mut self,
        world: &World,
        camera: &Camera,
        size: [u32; 2],
        image: &mut SegmentImage,
    ) -> Result<(), RenderError> {
        let (bodies, shapes) = (&mut image.bodies, &mut image.shapes);
        for list in [&mut *bodies, &mut *shapes] {
            list.clear();
            list.reserve_exact(size[0] as usize * size[1] as usize);
        }
        self.measure(world, camera, size, Purpose::Numbers, &mut |view, bytes| {
            if bytes.output == 0 {
                add_numbers(view, bytes, size, bodies, shapes);
            }
        })?;
        [image.width, image.height] = size;
        Ok(())
    }

    /// Draws what cameras of the model see in many copies of a world: colours, distances, and
    /// the numbers of bodies and shapes, each if it is asked for. Pictures are small as a rule,
    /// so the card draws many at once.
    ///
    /// `place` moves the world to where a copy is, usually with [`World::update`]:
    ///
    /// ```no_run
    /// # use rustaerial_model::{BatchState, State};
    /// # use rustaerial_render::{CameraImages, CameraRequest, RenderError, Renderer, World};
    /// # fn draw(renderer: &mut Renderer, world: &mut World, states: &BatchState<f64>)
    /// # -> Result<(), RenderError> {
    /// let mut state = State::new(world.model());
    /// let request = CameraRequest {
    ///     cameras: vec![0], width: 64, height: 64, color: false, depth: true, segmentation: false,
    /// };
    /// let mut images = CameraImages::default();
    /// renderer.draw_copies(world, states.copies(), |copy, world| {
    ///     let loaded = states.load(copy, &mut state);
    ///     loaded.map_err(|error| RenderError::State(error.to_string()))?;
    ///     world.update(&state)
    /// }, &request, &mut images)
    /// # }
    /// ```
    ///
    /// Colours are those of [`draw`](Self::draw), except that shadows have fewer pixels.
    ///
    /// # Errors
    ///
    /// Those of `place` and of [`draw`](Self::draw), and [`RenderError::Request`] for a camera
    /// that does not exist or pictures for which there is no memory. After an error, `images`
    /// mean nothing.
    pub fn draw_copies(
        &mut self,
        world: &mut World,
        copies: usize,
        mut place: impl FnMut(usize, &mut World) -> Result<(), RenderError>,
        request: &CameraRequest,
        images: &mut CameraImages,
    ) -> Result<(), RenderError> {
        let size = [request.width, request.height];
        self.check(size)?;
        let known = world.camera_names().len();
        if let Some(camera) = request.cameras.iter().find(|&&camera| camera >= known) {
            let problem = format!("there is no camera {camera}: the model has {known}");
            return Err(RenderError::Request(problem));
        }
        let views = make_room(images, copies, request)?;
        // Only what fits into the instances of one buffer goes to the card at once.
        let bytes = (world.part_count() * INSTANCE_SIZE * 4).max(1) as u64;
        let most = (self.gpu.device.limits().max_buffer_size / bytes).max(1);
        let most = u32::try_from(most).unwrap_or(u32::MAX).min(SHARED_VIEWS);
        let map = (SMALL_SHADOW * SMALL_SHADOWS).min(self.gpu.largest_side());
        let beside = (map / SMALL_SHADOW).max(1);
        // Without colours there are no shadows to make room for.
        let most = if request.color { most.min(beside * beside) } else { most };
        let shared = SHARED_SIZE.min(self.gpu.largest_side());
        let views = u32::try_from(views).unwrap_or(u32::MAX).max(1);
        let columns = (shared / request.width).clamp(1, most.min(views));
        let rows = (shared / request.height).clamp(1, (most / columns).max(1));
        let round = Round { request, columns, rows: rows.min(views.div_ceil(columns)) };

        if request.color && self.small_shadows.is_none() {
            let _turn = self.gpu.turn();
            self.small_shadows = Some(ShadowMap::new(&self.gpu, &self.shadow_layout, map));
        }
        let overlay = Overlay::new();
        self.plan.clear();
        for copy in 0..copies {
            place(copy, world)?;
            for camera in request.cameras.iter().filter_map(|&camera| world.camera(camera)) {
                camera.check()?;
                if self.plan.views.len() >= (round.columns * round.rows) as usize {
                    self.draw_round(world, &round, images)?;
                    self.plan.clear();
                }
                // Not above `SHARED_VIEWS`.
                let number = u32::try_from(self.plan.views.len()).unwrap_or(0);
                let corner = |number: u32, beside: u32, [width, height]: [u32; 2]| {
                    [number % beside * width, number / beside * height]
                };
                let tile = Tile {
                    corner: corner(number, beside, [SMALL_SHADOW; 2]),
                    pixels: SMALL_SHADOW,
                    map,
                };
                self.plan.add(
                    world,
                    &Request {
                        camera: &camera,
                        overlay: &overlay,
                        size,
                        corner: corner(number, round.columns, size),
                        order: PixelOrder::Rgba,
                        tile,
                    },
                );
            }
        }
        if !self.plan.views.is_empty() {
            self.draw_round(world, &round, images)?;
        }
        Ok(())
    }

    /// Draws the views that are planned, and adds them to the lists.
    fn draw_round(
        &mut self,
        world: &World,
        round: &Round<'_>,
        images: &mut CameraImages,
    ) -> Result<(), RenderError> {
        let _turn = self.gpu.turn();
        self.send(world)?;
        let request = round.request;
        let size = [request.width, request.height];
        let whole = [round.columns * request.width, round.rows * request.height];
        let views = &self.plan.views;
        if request.color
            && let Some(shadows) = &self.small_shadows
        {
            Target::ensure(&mut self.shared, &self.gpu, whole, Purpose::Color);
            let mut encoder = self.begin();
            self.draw_shadows(&mut encoder, shadows);
            let Some(target) = &self.shared else { return Ok(()) };
            self.draw_colors(&mut encoder, target, size, PixelOrder::Rgba, shadows);
            target.finish(&self.gpu, encoder, &mut |bytes| {
                for row in views.iter().flat_map(|view| bytes.rows(view.corner, size)) {
                    let colors = row.as_chunks::<4>().0.iter();
                    images
                        .colors
                        .extend(colors.flat_map(|&[red, green, blue, _]| [red, green, blue]));
                }
            })?;
        }
        if request.depth || request.segmentation {
            let purpose = if request.segmentation { Purpose::Numbers } else { Purpose::Depth };
            Target::ensure(&mut self.shared_measured, &self.gpu, whole, purpose);
            let Some(target) = &self.shared_measured else { return Ok(()) };
            let mut encoder = self.begin();
            self.draw_places(&mut encoder, target, size, purpose);
            let CameraImages { depths, bodies, shapes, .. } = images;
            target.finish(&self.gpu, encoder, &mut |bytes| {
                for view in views {
                    if request.segmentation && bytes.output == 0 {
                        add_numbers(view, bytes, size, bodies, shapes);
                    } else if request.depth {
                        add_distances(view, bytes, size, depths);
                    }
                }
            })?;
        }
        Ok(())
    }

    /// Draws one view without colours.
    fn measure(
        &mut self,
        world: &World,
        camera: &Camera,
        size: [u32; 2],
        purpose: Purpose,
        take: &mut dyn FnMut(&Planned, &Bytes<'_>),
    ) -> Result<(), RenderError> {
        let _turn = self.gpu.turn();
        self.prepare(world, camera, &Overlay::new(), size, PixelOrder::Rgba)?;
        Target::ensure(&mut self.measured, &self.gpu, size, purpose);
        let Some(target) = &self.measured else { return Ok(()) };
        let mut encoder = self.begin();
        self.draw_places(&mut encoder, target, size, purpose);
        let views = &self.plan.views;
        target.finish(&self.gpu, encoder, &mut |bytes| {
            for view in views {
                take(view, bytes);
            }
        })
    }

    fn check(&self, [width, height]: [u32; 2]) -> Result<(), RenderError> {
        self.gpu.check()?;
        let most = self.gpu.largest_side();
        if width == 0 || height == 0 || width > most || height > most {
            return Err(RenderError::Size { width, height, most });
        }
        Ok(())
    }

    /// Checks everything for one view and sends it to the card.
    fn prepare(
        &mut self,
        world: &World,
        camera: &Camera,
        overlay: &Overlay,
        size: [u32; 2],
        order: PixelOrder,
    ) -> Result<(), RenderError> {
        self.check(size)?;
        camera.check()?;
        self.plan.clear();
        let tile = Tile { corner: [0; 2], pixels: SHADOW_SIZE, map: SHADOW_SIZE };
        let corner = [0; 2];
        self.plan.add(world, &Request { camera, overlay, size, corner, order, tile });
        self.send(world)
    }

    /// Sends what is planned to the card.
    fn send(&mut self, world: &World) -> Result<(), RenderError> {
        if self.content.as_ref().is_none_or(|content| content.world != world.id) {
            self.content = None;
            self.content = Some(Content::new(&self.gpu, &self.loader, world)?);
            self.gpu.check()?;
        }
        let instances: &[u8] = bytemuck::cast_slice(&self.plan.instances);
        fits(&self.gpu, instances.len())?;
        if self.instances.size() < instances.len() as u64 {
            // More than needed, so that a trail that grows does not ask each time.
            let most = usize::try_from(self.gpu.device.limits().max_buffer_size);
            let size = instances.len().next_power_of_two().min(most.unwrap_or(usize::MAX));
            self.instances = buffer(&self.gpu, "instances", size, BufferUsages::VERTEX);
        }
        let frames: &[u8] = bytemuck::cast_slice(&self.plan.frames);
        if self.frames.size() < frames.len() as u64 {
            (self.frames, self.frame_group) =
                frame_buffer(&self.gpu, &self.frame_layout, frames.len());
        }
        self.gpu.queue.write_buffer(&self.instances, 0, instances);
        self.gpu.queue.write_buffer(&self.frames, 0, frames);
        Ok(())
    }

    fn begin(&self) -> CommandEncoder {
        let description = CommandEncoderDescriptor { label: Some("picture") };
        self.gpu.device.create_command_encoder(&description)
    }

    fn draw_shadows(&self, encoder: &mut CommandEncoder, map: &ShadowMap) {
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            label: Some("shadow"),
            depth_stencil_attachment: Some(depth_attachment(&map.view, 1.0)),
            ..RenderPassDescriptor::default()
        });
        pass.set_pipeline(&self.pipelines.shadow);
        for (tile, view) in &self.plan.shadows {
            let Some(view) = self.plan.views.get(*view) else { continue };
            show_only(&mut pass, tile.corner, [tile.pixels; 2]);
            self.draw_batches(&mut pass, view, &[BatchKind::Solid], false);
        }
    }

    fn draw_colors(
        &self,
        encoder: &mut CommandEncoder,
        target: &Target,
        size: [u32; 2],
        order: PixelOrder,
        shadow: &ShadowMap,
    ) {
        let [red, green, blue] = [0, 1, 2].map(|part| f64::from(linear(BACKGROUND[part])));
        let clear = match order {
            PixelOrder::Rgba => Color { r: red, g: green, b: blue, a: 1.0 },
            PixelOrder::Bgra => Color { r: blue, g: green, b: red, a: 1.0 },
        };
        let color = target.smooth.as_ref().map(|smooth| RenderPassColorAttachment {
            view: smooth,
            depth_slice: None,
            resolve_target: target.result.as_ref(),
            ops: Operations { load: LoadOp::Clear(clear), store: StoreOp::Discard },
        });
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            label: Some("picture"),
            color_attachments: &[color],
            depth_stencil_attachment: Some(depth_attachment(&target.depth, 0.0)),
            ..RenderPassDescriptor::default()
        });
        pass.set_bind_group(1, &shadow.group, &[]);
        let sky = self.content.as_ref().and_then(|content| content.pictures.get(content.sky? + 1));
        for view in &self.plan.views {
            show_only(&mut pass, view.corner, size);
            // What is solid comes first, also that on top, because it hides the rest.
            pass.set_pipeline(&self.pipelines.solid);
            let solid = [BatchKind::Solid, BatchKind::Shadowless, BatchKind::Overlay];
            self.draw_batches(&mut pass, view, &solid, true);
            if let Some(sky) = sky {
                pass.set_pipeline(&self.pipelines.sky);
                pass.set_bind_group(0, &self.frame_group, &[view.frame]);
                pass.set_bind_group(2, sky, &[]);
                pass.draw(0..3, 0..1);
            }
            pass.set_pipeline(&self.pipelines.clear);
            self.draw_batches(&mut pass, view, &[BatchKind::Clear], true);
        }
    }

    /// Draws distances, and numbers if they are asked for.
    fn draw_places(
        &self,
        encoder: &mut CommandEncoder,
        target: &Target,
        size: [u32; 2],
        purpose: Purpose,
    ) {
        let nothing = Color { r: -1.0, g: -1.0, b: 0.0, a: 0.0 };
        let numbers = target.result.as_ref().map(|view| RenderPassColorAttachment {
            view,
            depth_slice: None,
            resolve_target: None,
            ops: Operations { load: LoadOp::Clear(nothing), store: StoreOp::Store },
        });
        let has_numbers = purpose == Purpose::Numbers;
        let numbers = [numbers];
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            label: Some("places"),
            color_attachments: if has_numbers { &numbers } else { &[] },
            depth_stencil_attachment: Some(depth_attachment(&target.depth, 0.0)),
            ..RenderPassDescriptor::default()
        });
        let Pipelines { numbers, depth, .. } = &self.pipelines;
        pass.set_pipeline(if has_numbers { numbers } else { depth });
        for view in &self.plan.views {
            show_only(&mut pass, view.corner, size);
            let solid = [BatchKind::Solid, BatchKind::Shadowless];
            self.draw_batches(&mut pass, view, &solid, false);
        }
    }

    fn draw_batches(
        &self,
        pass: &mut RenderPass<'_>,
        view: &Planned,
        kinds: &[BatchKind],
        has_pictures: bool,
    ) {
        let Some(content) = &self.content else { return };
        pass.set_bind_group(0, &self.frame_group, &[view.frame]);
        pass.set_vertex_buffer(0, content.vertices.slice(..));
        pass.set_vertex_buffer(1, self.instances.slice(..));
        pass.set_index_buffer(content.indices.slice(..), IndexFormat::Uint32);
        let mut last = None;
        let batches = &self.plan.batches.all()[view.batches.clone()];
        for batch in batches.iter().filter(|batch| kinds.contains(&batch.kind)) {
            let Some(part) = content.parts.get(batch.geometry) else { continue };
            if has_pictures && last.replace(batch.picture) != Some(batch.picture) {
                let Some(picture) = content.pictures.get(batch.picture) else { continue };
                pass.set_bind_group(2, picture, &[]);
            }
            pass.draw_indexed(part.clone(), 0, batch.first..batch.first + batch.count);
        }
    }
}

/// The pictures that go to the card together.
struct Round<'r> {
    request: &'r CameraRequest,
    columns: u32,
    rows: u32,
}

/// Prepares the lists for all pictures, and returns how many pictures there are.
fn make_room(
    images: &mut CameraImages,
    copies: usize,
    request: &CameraRequest,
) -> Result<usize, RenderError> {
    let cameras = request.cameras.len();
    let (width, height) = (request.width as usize, request.height as usize);
    let views = copies.checked_mul(cameras);
    let pixels = views.and_then(|views| views.checked_mul(width)?.checked_mul(height));
    let CameraImages { colors, depths, bodies, shapes, .. } = images;
    let is_possible = views.zip(pixels).zip(pixels.and_then(|pixels| pixels.checked_mul(3)));
    let too_many = || {
        let what = format!("{copies} copies with {cameras} cameras of {width} by {height} pixels");
        RenderError::Request(format!("there is no memory for {what}"))
    };
    let ((views, pixels), bytes) = is_possible.ok_or_else(too_many)?;
    let wanted = |is_wanted: bool, size: usize| if is_wanted { size } else { 0 };
    colors.clear();
    depths.clear();
    bodies.clear();
    shapes.clear();
    colors
        .try_reserve_exact(wanted(request.color, bytes))
        .and_then(|()| depths.try_reserve_exact(wanted(request.depth, pixels)))
        .and_then(|()| bodies.try_reserve_exact(wanted(request.segmentation, pixels)))
        .and_then(|()| shapes.try_reserve_exact(wanted(request.segmentation, pixels)))
        .map_err(|_| too_many())?;
    (images.copies, images.cameras) = (copies, cameras);
    (images.width, images.height) = (width, height);
    Ok(views)
}

fn add_distances(view: &Planned, bytes: &Bytes<'_>, size: [u32; 2], distances: &mut Vec<f32>) {
    for row in bytes.rows(view.corner, size) {
        // Where nothing is, the depth is 0 and this is infinite.
        let depths = row.as_chunks().0.iter().map(|bytes| f32::from_le_bytes(*bytes));
        distances.extend(depths.map(|depth| view.near / depth));
    }
}

fn add_numbers(
    view: &Planned,
    bytes: &Bytes<'_>,
    size: [u32; 2],
    bodies: &mut Vec<i32>,
    shapes: &mut Vec<i32>,
) {
    for row in bytes.rows(view.corner, size) {
        for &[a, b, c, d, e, f, g, h] in row.as_chunks().0 {
            bodies.push(i32::from_le_bytes([a, b, c, d]));
            shapes.push(i32::from_le_bytes([e, f, g, h]));
        }
    }
}

/// Lets only a part of the target change.
fn show_only(pass: &mut RenderPass<'_>, [left, top]: [u32; 2], [width, height]: [u32; 2]) {
    #[allow(clippy::cast_precision_loss, reason = "sizes of pictures are exact")]
    let [x, y, across, down] = [left, top, width, height].map(|pixels| pixels as f32);
    pass.set_viewport(x, y, across, down, 0.0, 1.0);
    pass.set_scissor_rect(left, top, width, height);
}

/// Whether the card can have so much memory in one piece.
fn fits(gpu: &Gpu, bytes: usize) -> Result<(), RenderError> {
    let most = gpu.device.limits().max_buffer_size;
    if bytes as u64 <= most {
        return Ok(());
    }
    Err(RenderError::Driver(format!(
        "the scene needs {bytes} bytes in one piece, and this card has room for {most}"
    )))
}

fn buffer(gpu: &Gpu, label: &str, size: usize, usage: BufferUsages) -> Buffer {
    gpu.device.create_buffer(&BufferDescriptor {
        label: Some(label),
        size: size as u64,
        usage: usage | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

/// Memory for the frames of some views.
fn frame_buffer(gpu: &Gpu, layout: &BindGroupLayout, bytes: usize) -> (Buffer, BindGroup) {
    let frames = buffer(gpu, "frames", bytes, BufferUsages::UNIFORM);
    let group = gpu.device.create_bind_group(&BindGroupDescriptor {
        label: Some("frames"),
        layout,
        entries: &[BindGroupEntry {
            binding: 0,
            resource: BindingResource::Buffer(BufferBinding {
                buffer: &frames,
                offset: 0,
                size: BufferSize::new(FRAME_BYTES),
            }),
        }],
    });
    (frames, group)
}

impl Content {
    fn new(gpu: &Gpu, loader: &Loader, world: &World) -> Result<Self, RenderError> {
        let geometry = &world.geometry;
        let vertices: &[u8] = bytemuck::cast_slice(&geometry.vertices);
        let indices: &[u8] = bytemuck::cast_slice(&geometry.indices);
        fits(gpu, vertices.len().max(indices.len()))?;
        let vertex_buffer = buffer(gpu, "vertices", vertices.len(), BufferUsages::VERTEX);
        let index_buffer = buffer(gpu, "indices", indices.len(), BufferUsages::INDEX);
        gpu.queue.write_buffer(&vertex_buffer, 0, vertices);
        gpu.queue.write_buffer(&index_buffer, 0, indices);
        Ok(Self {
            world: world.id,
            vertices: vertex_buffer,
            indices: index_buffer,
            parts: geometry.parts.clone(),
            pictures: loader.load(gpu, &world.pictures),
            sky: world.sky,
        })
    }
}

fn depth_attachment(view: &TextureView, clear: f32) -> RenderPassDepthStencilAttachment<'_> {
    RenderPassDepthStencilAttachment {
        view,
        depth_ops: Some(Operations { load: LoadOp::Clear(clear), store: StoreOp::Store }),
        stencil_ops: None,
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use rustaerial_model::ModelBuilder;
    use rustaerial_model::scene::Scene;

    use super::*;
    use crate::Driver;

    #[test]
    fn a_lost_card_is_an_error_and_another_one_still_draws() {
        if !crate::can_test() {
            return;
        }
        let world =
            World::new(Arc::new(ModelBuilder::new().build().unwrap()), &Scene::default()).unwrap();
        let camera = world.overview();
        let mut image = Image::default();
        let mut draw = |renderer: &mut Renderer| {
            let overlay = Overlay::new();
            renderer.draw(&world, &camera, &overlay, [64, 64], PixelOrder::Rgba, &mut image)
        };
        let mut renderer = Renderer::new(Gpu::open(Driver::Best).unwrap()).unwrap();
        draw(&mut renderer).unwrap();
        // The same as when a driver is restarted.
        renderer.gpu.device.destroy();
        for _ in 0..3 {
            let error = draw(&mut renderer).unwrap_err();
            assert!(matches!(error, RenderError::DeviceLost(_)), "{error:?}");
        }
        let mut renderer = Renderer::new(Gpu::open(Driver::Best).unwrap()).unwrap();
        draw(&mut renderer).unwrap();
        // Nothing is there, so everything has the colour behind it.
        assert_eq!(image.pixel(30, 30), Some([204, 222, 240, 255]));
    }

    #[test]
    fn what_the_driver_refuses_is_an_error_once() {
        if !crate::can_test() {
            return;
        }
        let mut renderer = Renderer::new(Gpu::open(Driver::Best).unwrap()).unwrap();
        // No card has a buffer of this size.
        renderer.instances =
            buffer(&renderer.gpu, "too large", usize::MAX / 2, BufferUsages::VERTEX);
        let error = renderer.gpu.check().unwrap_err();
        assert!(matches!(error, RenderError::Driver(_)), "{error:?}");
        assert_eq!(renderer.gpu.check(), Ok(()));
    }
}
