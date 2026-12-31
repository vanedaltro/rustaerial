//! How the card draws: which part of the shader, and what hides what.

use wgpu::{
    BindGroup, BindGroupDescriptor, BindGroupEntry, BindGroupLayout, BindGroupLayoutDescriptor,
    BindGroupLayoutEntry, BindingResource, BindingType, BlendState, BufferBindingType, BufferSize,
    ColorTargetState, ColorWrites, CompareFunction, DepthBiasState, DepthStencilState, Extent3d,
    Face, FragmentState, MultisampleState, PipelineCompilationOptions, PipelineLayout,
    PipelineLayoutDescriptor, PrimitiveState, RenderPipeline, RenderPipelineDescriptor,
    SamplerBindingType, SamplerDescriptor, ShaderStages, StencilState, TextureDescriptor,
    TextureDimension, TextureSampleType, TextureUsages, TextureView, TextureViewDescriptor,
    TextureViewDimension, VertexAttribute, VertexBufferLayout, VertexState, VertexStepMode,
    include_wgsl, vertex_attr_array,
};

use crate::Gpu;
use crate::geometry::VERTEX_SIZE;
use crate::instance::INSTANCE_SIZE;
use crate::plan::FRAME_BYTES;
use crate::target::{COLOR, DEPTH, NUMBERS, SAMPLES};

const VERTEX: [VertexAttribute; 4] =
    vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32, 3 => Float32x2];
const INSTANCE: [VertexAttribute; 8] = vertex_attr_array![
    4 => Float32x4, 5 => Float32x4, 6 => Float32x4, 7 => Float32x4, 8 => Float32x4,
    9 => Float32x4, 10 => Float32x4, 11 => Float32x4
];

pub(crate) struct Pipelines {
    pub shadow: RenderPipeline,
    pub solid: RenderPipeline,
    pub clear: RenderPipeline,
    pub sky: RenderPipeline,
    pub depth: RenderPipeline,
    pub numbers: RenderPipeline,
}

/// What differs between them.
struct Way<'w> {
    label: &'w str,
    layout: &'w PipelineLayout,
    vertex: &'w str,
    /// The sky has none.
    has_corners: bool,
    fragment: Option<(&'w str, ColorTargetState)>,
    depth: DepthStencilState,
    samples: u32,
}

/// What hides what. `Greater` means that what is near hides the rest.
fn depth(
    depth_compare: CompareFunction,
    is_written: bool,
    bias: DepthBiasState,
) -> DepthStencilState {
    DepthStencilState {
        format: DEPTH,
        depth_write_enabled: Some(is_written),
        depth_compare: Some(depth_compare),
        stencil: StencilState::default(),
        bias,
    }
}

/// The layout of the frame, of which each view has its own part.
pub(crate) fn frame_layout(gpu: &Gpu) -> BindGroupLayout {
    gpu.device.create_bind_group_layout(&BindGroupLayoutDescriptor {
        label: Some("frame"),
        entries: &[BindGroupLayoutEntry {
            binding: 0,
            visibility: ShaderStages::VERTEX_FRAGMENT,
            ty: BindingType::Buffer {
                ty: BufferBindingType::Uniform,
                has_dynamic_offset: true,
                min_binding_size: BufferSize::new(FRAME_BYTES),
            },
            count: None,
        }],
    })
}

pub(crate) fn shadow_layout(gpu: &Gpu) -> BindGroupLayout {
    let entry = |binding, ty| BindGroupLayoutEntry {
        binding,
        visibility: ShaderStages::FRAGMENT,
        ty,
        count: None,
    };
    let map = BindingType::Texture {
        sample_type: TextureSampleType::Depth,
        view_dimension: TextureViewDimension::D2,
        multisampled: false,
    };
    gpu.device.create_bind_group_layout(&BindGroupLayoutDescriptor {
        label: Some("shadow"),
        entries: &[entry(0, map), entry(1, BindingType::Sampler(SamplerBindingType::Comparison))],
    })
}

/// How far the light reaches, seen from there.
pub(crate) struct ShadowMap {
    pub view: TextureView,
    pub group: BindGroup,
}

impl ShadowMap {
    /// `side` is the number of pixels along each side.
    pub fn new(gpu: &Gpu, layout: &BindGroupLayout, side: u32) -> Self {
        let texture = gpu.device.create_texture(&TextureDescriptor {
            label: Some("shadow"),
            size: Extent3d { width: side, height: side, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D2,
            format: DEPTH,
            usage: TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let view = texture.create_view(&TextureViewDescriptor::default());
        let sampler = gpu.device.create_sampler(&SamplerDescriptor {
            label: Some("shadow"),
            compare: Some(CompareFunction::LessEqual),
            ..SamplerDescriptor::default()
        });
        let group = gpu.device.create_bind_group(&BindGroupDescriptor {
            label: Some("shadow"),
            layout,
            entries: &[
                BindGroupEntry { binding: 0, resource: BindingResource::TextureView(&view) },
                BindGroupEntry { binding: 1, resource: BindingResource::Sampler(&sampler) },
            ],
        });
        Self { view, group }
    }
}

impl Pipelines {
    pub fn new(
        gpu: &Gpu,
        frame: &BindGroupLayout,
        shadow: &BindGroupLayout,
        picture: &BindGroupLayout,
    ) -> Self {
        let layout = |label, groups: &[Option<&BindGroupLayout>]| {
            gpu.device.create_pipeline_layout(&PipelineLayoutDescriptor {
                label: Some(label),
                bind_group_layouts: groups,
                immediate_size: 0,
            })
        };
        let plain = layout("places", &[Some(frame)]);
        let shaded = layout("light", &[Some(frame), Some(shadow), Some(picture)]);
        // Near is 1 for the camera, and 0 for the light.
        let none = DepthBiasState::default();
        // The slope decides how much depth changes within a pixel of the shadow.
        let slope = DepthBiasState { constant: 2, slope_scale: 1.5, clamp: 0.0 };
        let solid = depth(CompareFunction::Greater, true, none);
        let color = |entry, blend| {
            Some((entry, ColorTargetState { format: COLOR, blend, write_mask: ColorWrites::ALL }))
        };
        let shader = gpu.device.create_shader_module(include_wgsl!("shader.wgsl"));
        let make = |way: Way<'_>| {
            let Way { label, layout, vertex, has_corners, fragment, depth, samples } = way;
            let buffers = [
                Some(VertexBufferLayout {
                    array_stride: (VERTEX_SIZE * 4) as u64,
                    step_mode: VertexStepMode::Vertex,
                    attributes: &VERTEX,
                }),
                Some(VertexBufferLayout {
                    array_stride: (INSTANCE_SIZE * 4) as u64,
                    step_mode: VertexStepMode::Instance,
                    attributes: &INSTANCE,
                }),
            ];
            let (entry, target) = fragment.unzip();
            let targets = [target];
            gpu.device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(layout),
                vertex: VertexState {
                    module: &shader,
                    entry_point: Some(vertex),
                    compilation_options: PipelineCompilationOptions::default(),
                    buffers: if has_corners { &buffers } else { &[] },
                },
                primitive: PrimitiveState {
                    cull_mode: has_corners.then_some(Face::Back),
                    ..PrimitiveState::default()
                },
                depth_stencil: Some(depth),
                multisample: MultisampleState { count: samples, ..MultisampleState::default() },
                // Depth alone needs no colours.
                fragment: entry.map(|entry| FragmentState {
                    module: &shader,
                    entry_point: Some(entry),
                    compilation_options: PipelineCompilationOptions::default(),
                    targets: &targets,
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let measured = |label, fragment| Way {
            label,
            layout: &plain,
            vertex: "solid",
            has_corners: true,
            fragment,
            depth: solid.clone(),
            samples: 1,
        };
        let seen = |label, fragment, depth| Way {
            label,
            layout: &shaded,
            vertex: "solid",
            has_corners: true,
            fragment,
            depth,
            samples: SAMPLES,
        };
        // The sky is where nothing was drawn, and infinitely far away.
        let behind = depth(CompareFunction::GreaterEqual, false, none);
        let through = depth(CompareFunction::Greater, false, none);
        Self {
            shadow: make(Way {
                vertex: "shadow_caster",
                depth: depth(CompareFunction::Less, true, slope),
                ..measured("shadow", None)
            }),
            solid: make(seen("solid", color("shaded", None), solid.clone())),
            clear: make(seen("clear", color("shaded", Some(BlendState::ALPHA_BLENDING)), through)),
            sky: make(Way {
                vertex: "everywhere",
                has_corners: false,
                ..seen("sky", color("sky", None), behind)
            }),
            depth: make(measured("depth", None)),
            numbers: make(measured("numbers", Some(("numbers", ColorTargetState::from(NUMBERS))))),
        }
    }
}
