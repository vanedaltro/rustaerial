//! Learning environments on the GPU, for measuring what the exchange with PyTorch costs.
//!
//! Two ways through the same shaders:
//!
//! - [`Environments::exchange`]: PyTorch gives the actions of all copies, some engine steps run,
//!   and observations and rewards go back through the memory of the processor.
//! - [`Environments::rollout`]: a small network in a shader gives the actions, and everything that
//!   learning needs is copied once after many actions.
//!
//! `exchange.py` calls the functions at the end of this file and compares both with PyTorch and
//! with the environments on the processor.

use std::ffi::{CStr, CString, c_char};
use std::fmt::Write;
use std::sync::Arc;
use std::time::Instant;

use rustaerial::Simulation;
use rustaerial::model::{Integrator, Model};
use wgpu::{BindGroup, Buffer, BufferUsages, ComputePipeline};

use crate::Fault;
use crate::batch::{Compiled, GpuBatch, Tuning};
use crate::gpu::{Choice, Gpu};
use crate::layout::Layout;
use crate::{models, quadrotor};

/// Numbers of an observation, and of an action.
pub const SEEN: usize = 18;
pub const DONE: usize = 4;
/// The distance of the settings of two actions in their buffer: the default limit
/// `min_uniform_buffer_offset_alignment`.
const STRIDE: usize = 256;
const GROUP: u32 = 64;
/// The action that carries the drone, from `examples/hover.toml`.
const START_ACTION: f32 = -0.264;
/// Actions in 5 s, 100 in each.
const TIME_LIMIT: u32 = 500;

/// How large everything is.
#[derive(Clone, Copy, Debug)]
pub struct Sizes {
    pub copies: usize,
    /// Actions between two exchanges.
    pub decisions: usize,
    pub steps_per_action: u32,
    /// Numbers in each of the two hidden layers of the network, a multiple of 4.
    pub hidden: usize,
}

impl Sizes {
    /// The lengths of the parts of `record`, in numbers: observations with the last one, rewards,
    /// reasons, final observations, actions, logarithms of their density.
    #[must_use]
    pub fn record(&self) -> [usize; 6] {
        let all = self.copies * self.decisions;
        [(all + self.copies) * SEEN, all, all, self.copies * SEEN, all * DONE, all]
    }

    /// The length of the weights, see `weights` in the shader.
    #[must_use]
    pub fn weights(&self) -> usize {
        let (seen, hidden) = (SEEN.next_multiple_of(4), self.hidden);
        2 * seen + hidden * (seen + 1) + hidden * (hidden + 1) + DONE * hidden + DONE + 4
    }

    fn check(&self) -> Result<(), Fault> {
        if self.copies == 0 || self.decisions == 0 || self.steps_per_action == 0 {
            return Err("there must be copies, actions and steps".into());
        }
        if self.decisions > TIME_LIMIT as usize {
            return Err("a rollout has room for only one end by time".into());
        }
        if self.hidden == 0 || !self.hidden.is_multiple_of(4) {
            return Err("the size of the hidden layers must be a multiple of 4".into());
        }
        Ok(())
    }
}

/// Seconds. The last three are by the clock of the GPU, or zero if it has none.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Parts {
    /// Handing over what the GPU needs, and the commands.
    pub give: f64,
    /// Waiting until the GPU has done everything and its results are readable.
    pub wait: f64,
    /// Copying the results from there into the arrays of the caller.
    pub take: f64,
    /// From actions to controls, with the network if it is in the shader.
    pub act: f64,
    pub steps: f64,
    pub observe: f64,
}

/// Many copies of the task `hover`, without contact.
pub struct Environments<'a> {
    batch: GpuBatch<'a>,
    sizes: Sizes,
    group: BindGroup,
    begin: ComputePipeline,
    fly_given: ComputePipeline,
    fly_network: ComputePipeline,
    observe: ComputePipeline,
    record: Buffer,
    record_out: Buffer,
    weights: Buffer,
    clock: Option<Clock>,
}

struct Clock {
    queries: wgpu::QuerySet,
    resolved: Buffer,
    out: Buffer,
}

/// The model of the task: Euler, no contact, no sensors.
pub fn model() -> Result<Arc<Model<f32>>, Fault> {
    Ok(Arc::new(models::quadrotor(Integrator::Euler)?.build()?))
}

/// The shader around the steps, for this model.
pub fn source(model: &Model<f32>, hidden: usize) -> Result<String, Fault> {
    let layout = Layout::new(model, None);
    let range = model.actuators().first().and_then(|actuator| actuator.control_range);
    let range = range.ok_or("the actuators have no limits")?;
    let constants = [
        ("GROUP", GROUP as usize),
        ("SEEN", SEEN),
        ("SEEN_ROWS", SEEN.div_ceil(4)),
        ("DONE", DONE),
        ("HIDDEN", hidden),
        ("STATE_SIZE", Layout::numbers(&layout.state)),
    ];
    let mut text = layout.header();
    for (name, value) in constants {
        // Writing to a String cannot fail.
        let _ = writeln!(text, "const {name} = {value}u;");
    }
    let _ = writeln!(text, "const LEAST = {:?};\nconst MOST = {:?};", range.lower, range.upper);
    text.push_str(include_str!("../shaders/math.wgsl"));
    text.push_str(include_str!("../shaders/exchange.wgsl"));
    Ok(text)
}

impl<'a> Environments<'a> {
    /// `compiled` must be the kernel of [`model`] with all copies in one block.
    pub fn new(
        gpu: &'a Gpu,
        compiled: &'a Compiled,
        model: &Arc<Model<f32>>,
        sizes: Sizes,
        seed: u64,
        limit: f32,
    ) -> Result<Self, Fault> {
        sizes.check()?;
        let device = &gpu.device;
        let batch = GpuBatch::new(gpu, compiled, sizes.copies)?;
        // Every episode begins alike, apart from the position, which the shader draws.
        let mut start = Simulation::new(Arc::clone(model), 1)?;
        let mut state = rustaerial::model::State::new(model);
        for (control, actuator) in state.controls.iter_mut().zip(model.actuators()) {
            let range = actuator.control_range.ok_or("an actuator has no limits")?;
            *control = range.lower + (range.upper - range.lower) * (START_ACTION + 1.0) * 0.5;
        }
        start.states_mut().store(0, &state)?;
        start.settle_rotors()?;
        start.states().load(0, &mut state)?;
        let mut all = rustaerial::model::BatchState::with_width(model, sizes.copies, sizes.copies)?;
        for copy in 0..sizes.copies {
            all.store(copy, &state)?;
        }
        batch.upload(&all)?;
        let layout = &compiled.kernel.layout;
        // In a batch of one, the array of a quantity is the numbers of the copy.
        let one = crate::compare::rearranged(model, start.states(), 1)?;
        let begin_state: Vec<f32> =
            layout.state.iter().flat_map(|r| one.array(r.quantity).iter().copied()).collect();

        let record_size = 4 * sizes.record().iter().sum::<usize>() as u64;
        let limits = device.limits();
        if record_size > limits.max_storage_buffer_binding_size.min(limits.max_buffer_size) {
            return Err(format!("a rollout of {record_size} bytes is too large").into());
        }
        let buffer = |label, size, usage| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size,
                usage,
                mapped_at_creation: false,
            })
        };
        let storage = BufferUsages::STORAGE | BufferUsages::COPY_SRC | BufferUsages::COPY_DST;
        let to_read = BufferUsages::MAP_READ | BufferUsages::COPY_DST;
        let tasks = buffer(
            "tasks",
            (STRIDE * sizes.decisions) as u64,
            BufferUsages::UNIFORM | BufferUsages::COPY_DST,
        );
        for now in 0..sizes.decisions {
            let words = [
                sizes.copies as u32,
                sizes.decisions as u32,
                now as u32,
                TIME_LIMIT,
                seed as u32,
                (seed >> 32) as u32,
                limit.to_bits(),
                0,
            ];
            gpu.queue.write_buffer(&tasks, (now * STRIDE) as u64, bytemuck::cast_slice(&words));
        }
        let episodes = buffer("episodes", 8 * sizes.copies as u64, storage);
        let record = buffer("record", record_size, storage);
        let weights = buffer("weights", 4 * sizes.weights() as u64, storage);
        let start = buffer("start", 4 * begin_state.len() as u64, storage);
        gpu.queue.write_buffer(&start, 0, bytemuck::cast_slice(&begin_state));

        let bound =
            [&batch.state, &batch.inputs, &batch.counters, &episodes, &record, &weights, &start];
        let kind = |binding, ty, has_dynamic_offset, size| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer { ty, has_dynamic_offset, min_binding_size: size },
            count: None,
        };
        let task_size = wgpu::BufferSize::new(32);
        let mut kinds = vec![kind(0, wgpu::BufferBindingType::Uniform, true, task_size)];
        let mut entries = vec![wgpu::BindGroupEntry {
            binding: 0,
            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                buffer: &tasks,
                offset: 0,
                size: task_size,
            }),
        }];
        for (binding, buffer) in (1..).zip(bound) {
            let ty = wgpu::BufferBindingType::Storage { read_only: binding > 5 };
            kinds.push(kind(binding, ty, false, None));
            entries.push(wgpu::BindGroupEntry { binding, resource: buffer.as_entire_binding() });
        }
        let scope = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let bindings = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("exchange"),
            entries: &kinds,
        });
        let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("exchange"),
            layout: &bindings,
            entries: &entries,
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("exchange"),
            bind_group_layouts: &[Some(&bindings)],
            immediate_size: 0,
        });
        let descriptor = wgpu::ShaderModuleDescriptor {
            label: Some("exchange"),
            source: wgpu::ShaderSource::Wgsl(source(model, sizes.hidden)?.into()),
        };
        let checks = wgpu::ShaderRuntimeChecks {
            force_loop_bounding: false,
            ..wgpu::ShaderRuntimeChecks::checked()
        };
        // SAFETY: every loop counts up to a constant. Only its guard is left out, as in `batch`.
        let module = unsafe { device.create_shader_module_trusted(descriptor, checks) };
        let pipeline = |entry| {
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(entry),
                layout: Some(&layout),
                module: &module,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            })
        };
        // Three passes for each action, with two times each.
        let queries = 6 * sizes.decisions as u32;
        let has_clock = gpu.has_timestamps && queries <= wgpu::QUERY_SET_MAX_QUERIES;
        let clock = has_clock.then(|| Clock {
            queries: device.create_query_set(&wgpu::QuerySetDescriptor {
                label: Some("clock"),
                ty: wgpu::QueryType::Timestamp,
                count: queries,
            }),
            resolved: buffer(
                "clock",
                u64::from(queries) * 8,
                BufferUsages::QUERY_RESOLVE | BufferUsages::COPY_SRC,
            ),
            out: buffer("clock out", u64::from(queries) * 8, to_read),
        });
        let made = Self {
            begin: pipeline("begin"),
            fly_given: pipeline("fly_given"),
            fly_network: pipeline("fly_network"),
            observe: pipeline("observe"),
            record_out: buffer("record out", record_size, to_read),
            batch,
            sizes,
            group,
            record,
            weights,
            clock,
        };
        if let Some(error) = pollster::block_on(scope.pop()) {
            return Err(error.into());
        }
        Ok(made)
    }

    fn pass(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        pipeline: &ComputePipeline,
        now: usize,
        times: Option<wgpu::ComputePassTimestampWrites<'_>>,
    ) {
        let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("exchange"),
            timestamp_writes: times,
        });
        pass.set_pipeline(pipeline);
        pass.set_bind_group(0, &self.group, &[(now * STRIDE) as u32]);
        pass.dispatch_workgroups((self.sizes.copies as u32).div_ceil(GROUP), 1, 1);
    }

    /// Begins the first episode of every copy, and returns what they see.
    pub fn begin(&self) -> Result<Vec<f32>, Fault> {
        let mut encoder = self.batch.gpu.device.create_command_encoder(&Default::default());
        self.pass(&mut encoder, &self.begin, 0, None);
        let size = 4 * (self.sizes.copies * SEEN) as u64;
        let last = size * self.sizes.decisions as u64;
        encoder.copy_buffer_to_buffer(&self.record, last, &self.record_out, last, size);
        self.batch.gpu.queue.submit([encoder.finish()]);
        let mut seen = Vec::new();
        self.batch.gpu.read(&self.record_out, |bytes| {
            let bytes = &bytes[last as usize..(last + size) as usize];
            seen.extend_from_slice(bytemuck::cast_slice(bytes));
        })?;
        Ok(seen)
    }

    /// One action that PyTorch has chosen. `out` gets observations, rewards and reasons of all
    /// copies. Rows of `final_seen` are written only where an episode ended by time.
    pub fn exchange(
        &self,
        actions: &[f32],
        [seen, rewards, reasons, final_seen]: [&mut [f32]; 4],
    ) -> Result<Parts, Fault> {
        if self.sizes.decisions != 1 || actions.len() != self.sizes.copies * DONE {
            return Err("an exchange has one action for each copy".into());
        }
        let clock = Instant::now();
        let place = 4 * self.sizes.record()[..4].iter().sum::<usize>() as u64;
        self.batch.gpu.queue.write_buffer(&self.record, place, bytemuck::cast_slice(actions));
        // Neither the old observations nor the actions have to come back.
        let first = 4 * (self.sizes.copies * SEEN) as u64;
        self.run(clock, &self.fly_given, first..place, |values| {
            let (from_seen, rest) = values.split_at(self.sizes.copies * SEEN);
            seen.copy_from_slice(from_seen);
            take(self.sizes, rest, [rewards, reasons, final_seen]);
        })
    }

    /// Many actions that the network in the shader chooses. `out` has the parts of
    /// [`Sizes::record`].
    pub fn rollout(&self, weights: &[f32], out: [&mut [f32]; 6]) -> Result<Parts, Fault> {
        if weights.len() != self.sizes.weights() {
            return Err(format!("the network needs {} numbers", self.sizes.weights()).into());
        }
        let clock = Instant::now();
        self.batch.gpu.queue.write_buffer(&self.weights, 0, bytemuck::cast_slice(weights));
        let [seen, rewards, reasons, final_seen, actions, chances] = out;
        self.run(clock, &self.fly_network, 0..self.record.size(), |values| {
            let [all_seen, .., all_actions, _] = self.sizes.record();
            let (from_seen, rest) = values.split_at(all_seen);
            seen.copy_from_slice(from_seen);
            let rest = take(self.sizes, rest, [rewards, reasons, final_seen]);
            let (from_actions, from_chances) = rest.split_at(all_actions);
            actions.copy_from_slice(from_actions);
            chances.copy_from_slice(from_chances);
        })
    }

    /// All passes of a rollout in one submission, and then this part of the record.
    fn run(
        &self,
        start: Instant,
        fly: &ComputePipeline,
        range: std::ops::Range<u64>,
        copy: impl FnOnce(&[f32]),
    ) -> Result<Parts, Fault> {
        let gpu = self.batch.gpu;
        self.batch.set_steps(self.sizes.steps_per_action);
        let mut encoder = gpu.device.create_command_encoder(&Default::default());
        let times = |pass: usize| {
            self.clock.as_ref().map(|clock| wgpu::ComputePassTimestampWrites {
                query_set: &clock.queries,
                beginning_of_pass_write_index: Some(2 * pass as u32),
                end_of_pass_write_index: Some(2 * pass as u32 + 1),
            })
        };
        for now in 0..self.sizes.decisions {
            self.pass(&mut encoder, fly, now, times(3 * now));
            self.batch.encode(&mut encoder, 1, times(3 * now + 1));
            self.pass(&mut encoder, &self.observe, now, times(3 * now + 2));
        }
        let (from, size) = (range.start, range.end - range.start);
        encoder.copy_buffer_to_buffer(&self.record, from, &self.record_out, 0, size);
        if let Some(clock) = &self.clock {
            let count = 6 * self.sizes.decisions as u32;
            encoder.resolve_query_set(&clock.queries, 0..count, &clock.resolved, 0);
            encoder.copy_buffer_to_buffer(&clock.resolved, 0, &clock.out, 0, clock.out.size());
        }
        gpu.queue.submit([encoder.finish()]);
        let give = start.elapsed().as_secs_f64();

        let begin = Instant::now();
        let (send, receive) = std::sync::mpsc::channel();
        self.record_out.map_async(wgpu::MapMode::Read, 0..size, move |result| {
            // Nobody listens any more only if the wait below failed.
            let _ = send.send(result);
        });
        gpu.wait()?;
        receive.recv()??;
        let wait = begin.elapsed().as_secs_f64();

        let begin = Instant::now();
        copy(bytemuck::cast_slice(&self.record_out.get_mapped_range(0..size)?));
        self.record_out.unmap();
        let mut parts =
            Parts { give, wait, take: begin.elapsed().as_secs_f64(), ..Parts::default() };
        if let Some(clock) = &self.clock {
            let mut sums = [0.0; 3];
            gpu.read(&clock.out, |bytes| {
                let ticks: &[u64] = bytemuck::cast_slice(bytes);
                for (pass, [begin, end]) in ticks.as_chunks::<2>().0.iter().enumerate() {
                    sums[pass % 3] += end.saturating_sub(*begin) as f64;
                }
            })?;
            let period = f64::from(gpu.queue.get_timestamp_period()) * 1e-9;
            [parts.act, parts.steps, parts.observe] = sums.map(|ticks| ticks * period);
        }
        Ok(parts)
    }
}

/// Copies rewards, reasons and those final observations that mean something. Returns the rest.
fn take<'v>(
    sizes: Sizes,
    values: &'v [f32],
    [rewards, reasons, final_seen]: [&mut [f32]; 3],
) -> &'v [f32] {
    let (from_rewards, rest) = values.split_at(rewards.len());
    let (from_reasons, rest) = rest.split_at(reasons.len());
    let (from_final, rest) = rest.split_at(sizes.copies * SEEN);
    rewards.copy_from_slice(from_rewards);
    reasons.copy_from_slice(from_reasons);
    for (at, reason) in from_reasons.iter().enumerate() {
        // `TIMED_OUT` of the shader.
        if *reason == 2.0 {
            let row = at % sizes.copies * SEEN;
            final_seen[row..row + SEEN].copy_from_slice(&from_final[row..row + SEEN]);
        }
    }
    rest
}

// The functions for Python's `ctypes`. Each prints an error and returns null or false.

fn or_print<T>(result: Result<T, Fault>) -> Option<T> {
    result.inspect_err(|error| eprintln!("trial-gpu: {error}")).ok()
}

/// Opens a GPU for the rest of the program. Empty texts choose the first.
///
/// # Safety
///
/// Both must be texts that end with a zero.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn trial_gpu(backend: *const c_char, name: *const c_char) -> *const Gpu {
    // SAFETY: the caller promises it.
    let text = |text| unsafe { CStr::from_ptr(text) }.to_string_lossy().into_owned();
    let given = |text: String| (!text.is_empty()).then_some(text);
    let choice = Choice { backend: given(text(backend)), name: given(text(name)) };
    or_print(Gpu::open(&choice, wgpu::Limits::defaults()))
        .map_or(std::ptr::null(), |gpu| Box::leak(Box::new(gpu)))
}

/// The GPU as JSON. The text stays for ever.
///
/// # Safety
///
/// `gpu` must be from [`trial_gpu`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn trial_describe(gpu: *const Gpu) -> *const c_char {
    // SAFETY: it was never freed.
    let text = unsafe { &*gpu }.describe().to_string();
    CString::new(text).map_or(std::ptr::null(), |text| text.into_raw())
}

/// Makes environments, or returns null.
///
/// # Safety
///
/// `gpu` must be from [`trial_gpu`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn trial_open(
    gpu: *const Gpu,
    copies: usize,
    decisions: usize,
    steps_per_action: u32,
    hidden: usize,
    seed: u64,
    limit: f32,
) -> *mut Environments<'static> {
    // SAFETY: it was never freed.
    let gpu: &'static Gpu = unsafe { &*gpu };
    let make = || {
        let model = model()?;
        let kernel = quadrotor::kernel(&model, Tuning::default())?;
        // Lives as long as the program, which makes few of them.
        let compiled = Box::leak(Box::new(Compiled::new(gpu, kernel)?));
        let sizes = Sizes { copies, decisions, steps_per_action, hidden };
        Environments::new(gpu, compiled, &model, sizes, seed, limit)
    };
    or_print(make()).map_or(std::ptr::null_mut(), |made| Box::into_raw(Box::new(made)))
}

/// # Safety
///
/// `environments` must be from [`trial_open`], and not be used any more.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn trial_close(environments: *mut Environments<'static>) {
    // SAFETY: the caller promises it.
    drop(unsafe { Box::from_raw(environments) });
}

/// A slice of the caller.
///
/// # Safety
///
/// There must be so many numbers, which nobody else uses during the call.
unsafe fn slice<'s>(start: *mut f32, length: usize) -> &'s mut [f32] {
    // SAFETY: the caller promises it.
    unsafe { std::slice::from_raw_parts_mut(start, length) }
}

/// Begins all episodes. `seen` gets the first observations, [copies, 18].
///
/// # Safety
///
/// `environments` must be from [`trial_open`], and the array large enough.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn trial_begin(
    environments: *mut Environments<'static>,
    seen: *mut f32,
) -> bool {
    // SAFETY: the caller promises both.
    let (all, seen) = unsafe {
        let all = &*environments;
        (all, slice(seen, all.sizes.copies * SEEN))
    };
    or_print(all.begin()).inspect(|first| seen.copy_from_slice(first)).is_some()
}

/// See [`Environments::exchange`]. `out` has the four arrays.
///
/// # Safety
///
/// `environments` must be from [`trial_open`], and all arrays large enough and different.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn trial_exchange(
    environments: *mut Environments<'static>,
    actions: *mut f32,
    out: *const [*mut f32; 4],
    parts: *mut Parts,
) -> bool {
    // SAFETY: the caller promises all of it.
    unsafe {
        let all = &*environments;
        let copies = all.sizes.copies;
        let sizes = [copies * SEEN, copies, copies, copies * SEEN];
        let [a, b, c, d] = *out;
        let out = [slice(a, sizes[0]), slice(b, sizes[1]), slice(c, sizes[2]), slice(d, sizes[3])];
        let done = or_print(all.exchange(slice(actions, copies * DONE), out));
        done.inspect(|times| *parts = *times).is_some()
    }
}

/// See [`Environments::rollout`]. `out` has the six arrays.
///
/// # Safety
///
/// `environments` must be from [`trial_open`], and all arrays large enough and different.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn trial_rollout(
    environments: *mut Environments<'static>,
    weights: *mut f32,
    out: *const [*mut f32; 6],
    parts: *mut Parts,
) -> bool {
    // SAFETY: the caller promises all of it.
    unsafe {
        let all = &*environments;
        let sizes = all.sizes.record();
        let out = *out;
        let out = std::array::from_fn(|part| slice(out[part], sizes[part]));
        let done = or_print(all.rollout(slice(weights, all.sizes.weights()), out));
        done.inspect(|times| *parts = *times).is_some()
    }
}
