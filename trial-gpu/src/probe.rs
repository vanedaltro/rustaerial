//! A minimal kernel that shows whether buffers, limits, submission, waiting and timing work, and
//! what the arithmetic of the GPU is like where WGSL leaves it open.

use std::time::Instant;

use serde_json::{Value, json};
use wgpu::util::DeviceExt;
use wgpu::{
    BufferDescriptor, BufferUsages, ComputePipeline, ErrorFilter, ShaderModuleDescriptor,
    ShaderSource,
};

use crate::Fault;
use crate::gpu::Gpu;
use crate::speed::Times;

fn pipeline(gpu: &Gpu, source: &str, constants: &[(&str, f64)]) -> Result<ComputePipeline, String> {
    let scope = gpu.device.push_error_scope(ErrorFilter::Validation);
    let module = gpu.device.create_shader_module(ShaderModuleDescriptor {
        label: Some("probe"),
        source: ShaderSource::Wgsl(source.into()),
    });
    let pipeline = gpu.device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("probe"),
        layout: None,
        module: &module,
        entry_point: Some("main"),
        compilation_options: wgpu::PipelineCompilationOptions { constants, ..Default::default() },
        cache: None,
    });
    pollster::block_on(scope.pop()).map_or(Ok(pipeline), |error| Err(error.to_string()))
}

/// Whether a shader that uses so many storage buffers is accepted.
fn accepts_storage_buffers(gpu: &Gpu, count: u32) -> bool {
    let mut source = String::new();
    let mut sum = String::new();
    for at in 0..count {
        source +=
            &format!("@group(0) @binding({at}) var<storage, read_write> b{at}: array<f32>;\n");
        sum += &format!("b{at}[0] += 1.0;");
    }
    source += &format!("@compute @workgroup_size(1) fn main() {{ {sum} }}");
    pipeline(gpu, &source, &[]).is_ok()
}

/// Whether a shader can have a buffer of this size bound at once.
fn accepts_binding(gpu: &Gpu, pipeline: &ComputePipeline, size: u64) -> bool {
    let buffer = |size, usage| {
        gpu.device.create_buffer(&BufferDescriptor {
            label: None,
            size,
            usage,
            mapped_at_creation: false,
        })
    };
    let scope = gpu.device.push_error_scope(ErrorFilter::Validation);
    let large = buffer(size, BufferUsages::STORAGE);
    let small = buffer(256, BufferUsages::STORAGE);
    bind(gpu, pipeline, [&large, &small]);
    pollster::block_on(scope.pop()).is_none()
}

fn bind(gpu: &Gpu, pipeline: &ComputePipeline, buffers: [&wgpu::Buffer; 2]) -> wgpu::BindGroup {
    let entries = [0, 1].map(|at| wgpu::BindGroupEntry {
        binding: at,
        resource: buffers[at as usize].as_entire_binding(),
    });
    gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: None,
        layout: &pipeline.get_bind_group_layout(0),
        entries: &entries,
    })
}

pub fn run(gpu: &Gpu) -> Result<Value, Fault> {
    let limits = gpu.device.limits();
    let groups = [("GROUP", f64::from(limits.max_compute_invocations_per_workgroup))];
    let largest = pipeline(gpu, include_str!("../shaders/probe.wgsl"), &groups);
    let too_large = [("GROUP", groups[0].1 + 1.0)];
    let larger = pipeline(gpu, include_str!("../shaders/probe.wgsl"), &too_large);
    let kernel = largest?;
    let (binding, buffers) =
        (limits.max_storage_buffer_binding_size, limits.max_storage_buffers_per_shader_stage);

    // From 0.001 to pi, where WGSL promises something about sine and cosine.
    let count = 4096_u32;
    let values: Vec<f32> =
        (1..=count).map(|at| at as f32 / count as f32 * std::f32::consts::PI).collect();
    let input = gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: None,
        contents: bytemuck::cast_slice(&values),
        usage: BufferUsages::STORAGE,
    });
    let buffer = |usage| {
        gpu.device.create_buffer(&BufferDescriptor {
            label: None,
            size: u64::from(count) * 44,
            usage,
            mapped_at_creation: false,
        })
    };
    let results = buffer(BufferUsages::STORAGE | BufferUsages::COPY_SRC);
    let out = buffer(BufferUsages::MAP_READ | BufferUsages::COPY_DST);
    let group = bind(gpu, &kernel, [&input, &results]);
    let mut encoder = gpu.device.create_command_encoder(&Default::default());
    {
        let mut pass = encoder.begin_compute_pass(&Default::default());
        pass.set_pipeline(&kernel);
        pass.set_bind_group(0, &group, &[]);
        pass.dispatch_workgroups(count.div_ceil(groups[0].1 as u32), 1, 1);
    }
    encoder.copy_buffer_to_buffer(&results, 0, &out, 0, out.size());
    gpu.queue.submit([encoder.finish()]);
    let mut found = Vec::new();
    gpu.read(&out, |bytes| found.extend_from_slice(bytemuck::cast_slice::<u8, f32>(bytes)))?;

    // The largest error of each function: absolute for sine and cosine, relative for the rest.
    let mut worst = [0.0_f64; 8];
    let mut noticed = 0;
    for (x, found) in values.iter().zip(found.as_chunks::<11>().0) {
        let x = f64::from(*x);
        let expected = [x.sin(), x.cos(), x.sqrt(), 1.0 / x, (-x).exp(), x, x, x];
        let found_at = |at: usize| f64::from(found[at]);
        let sum = |at: usize| found_at(at) - 4096.0 - found_at(at + 1);
        let [a, b, c, d, e] = [0, 1, 2, 3, 4].map(found_at);
        let found_values = [a, b, c, d, e, sum(5), found_at(9) - 4096.0, sum(7)];
        for (at, (expected, found)) in expected.into_iter().zip(found_values).enumerate() {
            let error = (found - expected).abs();
            let error = if at < 2 { error } else { error / expected };
            worst[at] = worst[at].max(error);
        }
        noticed += u32::from(found[10] == 1.0);
    }

    // How long the shortest useful exchange takes: a tiny submission and the wait for it.
    let mut empty = Times::default();
    for _ in 0..200 {
        let clock = Instant::now();
        let mut encoder = gpu.device.create_command_encoder(&Default::default());
        encoder.copy_buffer_to_buffer(&results, 0, &out, 0, 4);
        gpu.queue.submit([encoder.finish()]);
        gpu.wait()?;
        empty.add(clock.elapsed().as_secs_f64() * 1e6);
    }
    Ok(json!({
        "limits": {
            "storage buffers at the limit work": accepts_storage_buffers(gpu, buffers),
            "one more is refused": !accepts_storage_buffers(gpu, buffers + 1),
            "a binding at the limit works": accepts_binding(gpu, &kernel, binding),
            "four bytes more are refused": !accepts_binding(gpu, &kernel, binding + 4),
            "a work group at the limit works": true,
            "one invocation more is refused": larger.is_err(),
        },
        "largest_error": {
            "sin, absolute": worst[0],
            "cos, absolute": worst[1],
            "sqrt, relative": worst[2],
            "1/x, relative": worst[3],
            "exp(-x), relative": worst[4],
            "sum of 1000 with Kahan's carry, relative": worst[5],
            "the same with a grid of 2^-10, relative": worst[7],
            "plain sum of 1000, relative": worst[6],
        },
        "nan_noticed_by_its_bits": noticed == count,
        "submit_and_wait_us": empty.json(),
    }))
}
