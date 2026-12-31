//! Copies of a model on the GPU: upload, many steps, download, each with its time.

use std::time::{Duration, Instant};

use rustaerial::math::Real;
use rustaerial::model::{BatchState, Model, Quantity};
use wgpu::{
    BindGroup, BindGroupLayout, BindingType, Buffer, BufferBindingType, BufferDescriptor,
    BufferUsages, ComputePipeline, ShaderStages,
};

use crate::Fault;
use crate::gpu::Gpu;
use crate::layout::{FAILURES, Layout, Region};

/// Settings of a kernel that do not change its results.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tuning {
    /// Invocations of a work group. The default limit is 256.
    pub group: u32,
    /// Copies in a block, `None` for all. See [`Layout::width`].
    pub width: Option<usize>,
    /// Whether the numbers of the model are constants in the shader instead of a uniform
    /// buffer. Every change of the model then needs a compilation.
    pub baked: bool,
    pub guards: Guards,
    /// Whether the voltage of a battery is searched much closer than the CPU does in 32 bit.
    /// Shows where differences between 32 and 64 bit come from.
    pub close_voltage: bool,
}

/// What wgpu adds to a shader to keep mistakes in it harmless.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Guards {
    /// Every loop counts its rounds and ends after 2^64 of them, because the compiler of the
    /// driver may otherwise draw wrong conclusions from a loop without an end.
    pub loops: bool,
    /// Every index is compared with the size of its array.
    pub indices: bool,
}

impl Guards {
    pub const ALL: Self = Self { loops: true, indices: true };
    /// The usual ones of the trial. The guard of loops doubles the time of a step, and no loop
    /// here can go on for ever.
    pub const INDICES: Self = Self { loops: false, indices: true };
}

impl Default for Tuning {
    fn default() -> Self {
        Self { group: 64, width: None, baked: false, guards: Guards::INDICES, close_voltage: false }
    }
}

/// A compute shader for one model, ready to be compiled.
#[derive(Clone, Debug)]
pub struct Kernel {
    pub layout: Layout,
    pub group: u32,
    pub guards: Guards,
    /// The whole shader: constants, `copies.wgsl`, and what the kernel adds.
    pub source: String,
    /// The bytes of the uniform buffer `model`.
    pub model: Vec<u32>,
}

impl Kernel {
    /// `constants` are those of this kernel, and `parts` its shader files.
    pub fn new(
        model: &Model<f32>,
        tuning: Tuning,
        constants: &str,
        parts: &[&str],
        uniform: Vec<u32>,
    ) -> Self {
        let layout = Layout::new(model, tuning.width);
        let group = format!("const GROUP = {}u;\n", tuning.group);
        let mut source = group + &layout.header() + constants;
        for part in [include_str!("../shaders/copies.wgsl"), include_str!("../shaders/math.wgsl")]
            .iter()
            .chain(parts)
        {
            source.push_str(part);
        }
        Self { layout, group: tuning.group, guards: tuning.guards, source, model: uniform }
    }
}

/// A compiled kernel.
pub struct Compiled {
    pub kernel: Kernel,
    pub pipeline: ComputePipeline,
    bindings: BindGroupLayout,
    /// How long it took from the text to a pipeline that can run.
    pub time: Duration,
}

impl Compiled {
    pub fn new(gpu: &Gpu, kernel: Kernel) -> Result<Self, Fault> {
        Self::with_nonce(gpu, kernel, None)
    }

    /// Drivers keep compiled shaders on disk. With a nonce that was never used the name of the
    /// entry point is new, so that they have to compile it.
    pub fn with_nonce(gpu: &Gpu, kernel: Kernel, nonce: Option<u64>) -> Result<Self, Fault> {
        let clock = Instant::now();
        let device = &gpu.device;
        let entry = nonce.map_or("main".to_owned(), |nonce| format!("main_{nonce:x}"));
        let source = kernel.source.replacen("fn main(", &format!("fn {entry}("), 1);
        let scope = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let descriptor = wgpu::ShaderModuleDescriptor {
            label: Some("kernel"),
            source: wgpu::ShaderSource::Wgsl(source.into()),
        };
        let checks = wgpu::ShaderRuntimeChecks {
            bounds_checks: kernel.guards.indices,
            force_loop_bounding: kernel.guards.loops,
            ..wgpu::ShaderRuntimeChecks::checked()
        };
        let module = if kernel.guards == Guards::ALL {
            device.create_shader_module(descriptor)
        } else {
            // SAFETY: every loop of the kernels counts up to a number that is fixed before it
            // begins, or halves a range. Indices are only unguarded in one measurement; they stay
            // within the arrays, whose sizes are in the same shader.
            unsafe { device.create_shader_module_trusted(descriptor, checks) }
        };
        let uniform = BufferBindingType::Uniform;
        let storage = |read_only| BufferBindingType::Storage { read_only };
        let kinds = [uniform, uniform, storage(false), storage(true), storage(false)];
        let entries: Vec<_> = (0..)
            .zip(kinds)
            .map(|(binding, ty)| wgpu::BindGroupLayoutEntry {
                binding,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None },
                count: None,
            })
            .collect();
        let bindings = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("copies"),
            entries: &entries,
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("copies"),
            bind_group_layouts: &[Some(&bindings)],
            immediate_size: 0,
        });
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("kernel"),
            layout: Some(&layout),
            module: &module,
            entry_point: Some(&entry),
            compilation_options: Default::default(),
            cache: None,
        });
        if let Some(error) = pollster::block_on(scope.pop()) {
            // The error of the device does not say where in the shader the mistake is.
            let info = pollster::block_on(module.get_compilation_info());
            let messages = info.messages.iter().map(|message| {
                let line = message.location.map_or(0, |at| at.line_number as usize);
                let text = kernel.source.lines().nth(line.saturating_sub(1)).unwrap_or_default();
                format!("\n{}\n  at: {}", message.message, text.trim())
            });
            return Err(format!("{error}{}", messages.collect::<String>()).into());
        }
        Ok(Self { kernel, pipeline, bindings, time: clock.elapsed() })
    }
}

/// How the steps of a call are cut into pieces. The results are the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rhythm {
    /// Steps that an invocation makes before it writes its copy back.
    pub steps_per_dispatch: u32,
    /// Dispatches that are handed over together.
    pub dispatches_per_submission: u32,
}

impl Default for Rhythm {
    fn default() -> Self {
        Self { steps_per_dispatch: 50, dispatches_per_submission: 4 }
    }
}

/// How long a call took.
#[derive(Clone, Copy, Debug, Default)]
pub struct StepTime {
    /// From the call until the GPU was done.
    pub wall: Duration,
    /// By the clock of the GPU, from the start of the first pass to the end of the last one of
    /// each submission. `None` if it has no such clock.
    pub gpu: Option<Duration>,
}

/// Submissions whose time the GPU measures in one call. Later ones are not measured.
const TIMED: u32 = 64;

/// Copies on the GPU.
pub struct GpuBatch<'a> {
    pub gpu: &'a Gpu,
    pub compiled: &'a Compiled,
    copies: usize,
    lanes: usize,
    /// What a step changes and what it reads. Another kernel can bind both.
    pub state: Buffer,
    pub inputs: Buffer,
    /// For each copy the steps made since the upload, and the failure.
    pub counters: Buffer,
    run: Buffer,
    state_out: Buffer,
    counters_out: Buffer,
    group: BindGroup,
    clock: Option<Clock>,
}

struct Clock {
    queries: wgpu::QuerySet,
    resolved: Buffer,
    out: Buffer,
}

fn bytes(numbers: usize) -> u64 {
    // A buffer cannot be empty.
    4 * numbers.max(1) as u64
}

impl<'a> GpuBatch<'a> {
    /// Room for so many copies. Nothing is in it before [`upload`](Self::upload).
    pub fn new(gpu: &'a Gpu, compiled: &'a Compiled, copies: usize) -> Result<Self, Fault> {
        let layout = &compiled.kernel.layout;
        let width = layout.batch_width(copies).max(1);
        let lanes = copies.div_ceil(width) * width;
        let limits = gpu.device.limits();
        let state_size = bytes(Layout::numbers(&layout.state) * lanes);
        let inputs_size = bytes(Layout::numbers(&layout.inputs) * lanes);
        let most = limits.max_storage_buffer_binding_size.min(limits.max_buffer_size);
        if state_size.max(inputs_size) > most {
            return Err(format!("{copies} copies need a buffer of more than {most} bytes").into());
        }
        let groups = u32::try_from(copies)?.div_ceil(compiled.kernel.group);
        if groups > limits.max_compute_workgroups_per_dimension {
            return Err(format!("{copies} copies need too many work groups: {groups}").into());
        }
        let buffer = |label, size, usage| {
            gpu.device.create_buffer(&BufferDescriptor {
                label: Some(label),
                size,
                usage,
                mapped_at_creation: false,
            })
        };
        let on_gpu = BufferUsages::STORAGE | BufferUsages::COPY_SRC | BufferUsages::COPY_DST;
        let uniform = BufferUsages::UNIFORM | BufferUsages::COPY_DST;
        let to_read = BufferUsages::MAP_READ | BufferUsages::COPY_DST;
        let model = buffer("model", bytes(compiled.kernel.model.len()), uniform);
        gpu.queue.write_buffer(&model, 0, bytemuck::cast_slice(&compiled.kernel.model));
        let run = buffer("run", 16, uniform);
        let state = buffer("state", state_size, on_gpu);
        let inputs = buffer("inputs", inputs_size, on_gpu);
        let counters = buffer("counters", 8 * lanes.max(1) as u64, on_gpu);
        let bound = [&model, &run, &state, &inputs, &counters];
        let entries: Vec<_> = (0..)
            .zip(bound)
            .map(|(binding, buffer)| wgpu::BindGroupEntry {
                binding,
                resource: buffer.as_entire_binding(),
            })
            .collect();
        let group = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("copies"),
            layout: &compiled.bindings,
            entries: &entries,
        });
        let clock = gpu.has_timestamps.then(|| Clock {
            queries: gpu.device.create_query_set(&wgpu::QuerySetDescriptor {
                label: Some("clock"),
                ty: wgpu::QueryType::Timestamp,
                count: 2 * TIMED,
            }),
            resolved: buffer(
                "clock",
                u64::from(2 * TIMED) * 8,
                BufferUsages::QUERY_RESOLVE | BufferUsages::COPY_SRC,
            ),
            out: buffer("clock out", u64::from(2 * TIMED) * 8, to_read),
        });
        Ok(Self {
            gpu,
            compiled,
            copies,
            lanes,
            state_out: buffer("state out", state_size, to_read),
            counters_out: buffer("counters out", counters.size(), to_read),
            state,
            inputs,
            counters,
            run,
            group,
            clock,
        })
    }

    pub fn copies(&self) -> usize {
        self.copies
    }

    /// The copies with the spare lanes that fill the last block.
    pub fn lanes(&self) -> usize {
        self.lanes
    }

    /// Where a region begins and how long it is, in bytes.
    pub fn range(&self, region: Region) -> std::ops::Range<u64> {
        let start = 4 * (region.offset * self.lanes) as u64;
        start..start + 4 * (region.size * self.lanes) as u64
    }

    /// Hands over all quantities of all copies, which must have the width of the layout. Lets
    /// every copy run, also those that had failed. Returns the time until the GPU has them.
    pub fn upload(&self, states: &BatchState<f32>) -> Result<Duration, Fault> {
        let width = self.compiled.kernel.layout.batch_width(self.copies);
        if states.copies() != self.copies || states.width() != width {
            return Err("the states have another number of copies or another width".into());
        }
        let clock = Instant::now();
        let layout = &self.compiled.kernel.layout;
        for (buffer, regions) in [(&self.state, &layout.state), (&self.inputs, &layout.inputs)] {
            for region in regions.iter().filter(|region| region.size > 0) {
                self.write(buffer, *region, states.array(region.quantity));
            }
        }
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        encoder.clear_buffer(&self.counters, 0, None);
        self.gpu.queue.submit([encoder.finish()]);
        self.gpu.wait()?;
        Ok(clock.elapsed())
    }

    fn write(&self, buffer: &Buffer, region: Region, values: &[f32]) {
        self.gpu.queue.write_buffer(buffer, self.range(region).start, bytemuck::cast_slice(values));
    }

    /// Hands over one quantity, for example new controls. The GPU gets it with the next
    /// submission, so this does not wait.
    pub fn write_quantity(&self, quantity: Quantity, values: &[f32]) -> Result<(), Fault> {
        let layout = &self.compiled.kernel.layout;
        let (region, in_state) = layout.region(quantity).ok_or("the GPU does not have it")?;
        if values.len() != region.size * self.lanes {
            return Err("wrong number of values".into());
        }
        self.write(if in_state { &self.state } else { &self.inputs }, region, values);
        Ok(())
    }

    /// Adds steps to an encoder, in one pass. For programs that put more into a submission.
    /// `steps` of each dispatch must have been set with [`set_steps`](Self::set_steps).
    pub fn encode(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        dispatches: u32,
        times: Option<wgpu::ComputePassTimestampWrites<'_>>,
    ) {
        let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("steps"),
            timestamp_writes: times,
        });
        pass.set_pipeline(&self.compiled.pipeline);
        pass.set_bind_group(0, &self.group, &[]);
        let groups = (self.copies as u32).div_ceil(self.compiled.kernel.group);
        for _ in 0..dispatches {
            pass.dispatch_workgroups(groups, 1, 1);
        }
    }

    /// Sets the steps of each dispatch, from the next submission on.
    pub fn set_steps(&self, steps: u32) {
        // `GpuBatch::new` made sure that both fit.
        let run = [self.copies as u32, self.lanes as u32, steps, 0];
        self.gpu.queue.write_buffer(&self.run, 0, bytemuck::cast_slice(&run));
    }

    /// Makes `steps` steps with every copy that has not failed, and waits for the end.
    pub fn step(&self, steps: u32, rhythm: Rhythm) -> Result<StepTime, Fault> {
        let start = Instant::now();
        let device = &self.gpu.device;
        let per_dispatch = rhythm.steps_per_dispatch.max(1);
        let mut dispatches = steps / per_dispatch;
        let mut pieces = Vec::new();
        while dispatches > 0 {
            let now = dispatches.min(rhythm.dispatches_per_submission.max(1));
            pieces.push((per_dispatch, now));
            dispatches -= now;
        }
        if !steps.is_multiple_of(per_dispatch) {
            pieces.push((steps % per_dispatch, 1));
        }
        let mut timed = 0;
        for (steps, dispatches) in pieces {
            self.set_steps(steps);
            let mut encoder = device.create_command_encoder(&Default::default());
            let clock = self.clock.as_ref().filter(|_| timed < TIMED);
            self.encode(
                &mut encoder,
                dispatches,
                clock.map(|clock| wgpu::ComputePassTimestampWrites {
                    query_set: &clock.queries,
                    beginning_of_pass_write_index: Some(2 * timed),
                    end_of_pass_write_index: Some(2 * timed + 1),
                }),
            );
            timed += u32::from(clock.is_some());
            self.gpu.queue.submit([encoder.finish()]);
        }
        self.gpu.wait()?;
        let wall = start.elapsed();
        let gpu = match &self.clock {
            Some(clock) if timed > 0 => Some(self.read_clock(clock, timed)?),
            _ => None,
        };
        Ok(StepTime { wall, gpu })
    }

    fn read_clock(&self, clock: &Clock, timed: u32) -> Result<Duration, Fault> {
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        encoder.resolve_query_set(&clock.queries, 0..2 * timed, &clock.resolved, 0);
        encoder.copy_buffer_to_buffer(&clock.resolved, 0, &clock.out, 0, clock.out.size());
        self.gpu.queue.submit([encoder.finish()]);
        let mut ticks = 0;
        self.gpu.read(&clock.out, |bytes| {
            let times: &[u64] = bytemuck::cast_slice(bytes);
            let (pairs, _) = times[..2 * timed as usize].as_chunks::<2>();
            ticks = pairs.iter().map(|[start, end]| end.saturating_sub(*start)).sum();
        })?;
        let period = f64::from(self.gpu.queue.get_timestamp_period());
        Ok(Duration::from_secs_f64(ticks as f64 * period * 1e-9))
    }

    /// Reads what steps change back into `states`, and advances their time and number of steps.
    /// Returns the time and the failures: copy, and the quantity that would not be finite.
    pub fn download(
        &self,
        states: &mut BatchState<f32>,
        timestep: f64,
    ) -> Result<(Duration, Vec<(usize, Quantity)>), Fault> {
        let clock = Instant::now();
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        encoder.copy_buffer_to_buffer(&self.state, 0, &self.state_out, 0, self.state.size());
        encoder.copy_buffer_to_buffer(
            &self.counters,
            0,
            &self.counters_out,
            0,
            self.counters.size(),
        );
        self.gpu.queue.submit([encoder.finish()]);
        let layout = &self.compiled.kernel.layout;
        self.gpu.read(&self.state_out, |bytes| {
            let values: &[f32] = bytemuck::cast_slice(bytes);
            for region in &layout.state {
                let start = region.offset * self.lanes;
                let from = &values[start..start + region.size * self.lanes];
                states.array_mut(region.quantity).copy_from_slice(from);
            }
        })?;
        let mut failures = Vec::new();
        self.gpu.read(&self.counters_out, |bytes| {
            let counters: &[[u32; 2]] = bytemuck::cast_slice(bytes);
            for (copy, [made, failure]) in counters[..self.copies].iter().enumerate() {
                if let Some(at) = failure.checked_sub(1) {
                    failures.push((copy, FAILURES[at as usize].0));
                }
                // One block of all copies, or blocks: time has one number for each copy, so it
                // is in the place of the copy in both.
                let time = f64::from(states.array(Quantity::Time)[copy]);
                let time = time + f64::from(*made) * timestep;
                states.array_mut(Quantity::Time)[copy] = f32::from_f64(time);
                states.steps_mut()[copy] += u64::from(*made);
            }
        })?;
        Ok((clock.elapsed(), failures))
    }
}
