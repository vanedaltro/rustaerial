//! Choosing an adapter, a device with explicit limits, and waiting for it.

use serde_json::{Value, json};
use wgpu::{Adapter, Backends, Buffer, Device, Features, Limits, PollType, Queue};

use crate::Fault;

/// Which adapter to use. The default is the first that the system lists as a real GPU.
#[derive(Clone, Debug, Default)]
pub struct Choice {
    /// `metal`, `vulkan` or `dx12`.
    pub backend: Option<String>,
    /// A part of the name, in any case.
    pub name: Option<String>,
}

impl Choice {
    /// From the variables `TRIAL_BACKEND` and `TRIAL_ADAPTER`, for tests, which have no options.
    pub fn of_environment() -> Self {
        let read = |name| std::env::var(name).ok().filter(|value| !value.is_empty());
        Self { backend: read("TRIAL_BACKEND"), name: read("TRIAL_ADAPTER") }
    }
}

/// A device that is ready for work.
pub struct Gpu {
    pub adapter: Adapter,
    pub device: Device,
    pub queue: Queue,
    /// Whether the GPU can say itself when a pass began and ended.
    pub has_timestamps: bool,
}

/// All adapters of the native backends. OpenGL is left out: its compute shaders have lower limits.
pub fn adapters(choice: &Choice) -> Result<Vec<Adapter>, Fault> {
    let backends = match choice.backend.as_deref() {
        None => Backends::METAL | Backends::VULKAN | Backends::DX12,
        Some("metal") => Backends::METAL,
        Some("vulkan") => Backends::VULKAN,
        Some("dx12") => Backends::DX12,
        Some(other) => return Err(format!("no backend '{other}': metal, vulkan or dx12").into()),
    };
    // No validation layers of the system: they cost time. wgpu checks its calls anyway.
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
        backends,
        flags: wgpu::InstanceFlags::empty(),
        ..wgpu::InstanceDescriptor::new_without_display_handle()
    });
    let mut found = pollster::block_on(instance.enumerate_adapters(backends));
    if let Some(name) = &choice.name {
        let name = name.to_lowercase();
        found.retain(|adapter| adapter.get_info().name.to_lowercase().contains(&name));
    }
    // A program that imitates a GPU on the processor comes last, a separate card first.
    found.sort_by_key(|adapter| match adapter.get_info().device_type {
        wgpu::DeviceType::DiscreteGpu => 0,
        wgpu::DeviceType::IntegratedGpu => 1,
        wgpu::DeviceType::Cpu => 3,
        _ => 2,
    });
    Ok(found)
}

impl Gpu {
    /// Opens a device with these limits, which should be [`Limits::defaults`] wherever that is
    /// enough: every implementation of WebGPU has them.
    pub fn open(choice: &Choice, limits: Limits) -> Result<Self, Fault> {
        let adapter = adapters(choice)?.into_iter().next().ok_or("no such GPU")?;
        let has_timestamps = adapter.features().contains(Features::TIMESTAMP_QUERY);
        let features = if has_timestamps { Features::TIMESTAMP_QUERY } else { Features::empty() };
        let request = adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some("trial"),
            required_features: features,
            required_limits: limits,
            ..Default::default()
        });
        let (device, queue) = pollster::block_on(request)?;
        Ok(Self { adapter, device, queue, has_timestamps })
    }

    /// Blocks until everything that was submitted is done.
    pub fn wait(&self) -> Result<(), Fault> {
        self.device.poll(PollType::wait_indefinitely())?;
        Ok(())
    }

    /// Reads a buffer that was made for it. Waits for all work before.
    pub fn read(&self, buffer: &Buffer, use_bytes: impl FnOnce(&[u8])) -> Result<(), Fault> {
        let (send, receive) = std::sync::mpsc::channel();
        buffer.map_async(wgpu::MapMode::Read, .., move |result| {
            // Nobody listens any more only if the wait below failed.
            let _ = send.send(result);
        });
        self.wait()?;
        receive.recv()??;
        use_bytes(&buffer.get_mapped_range(..)?);
        buffer.unmap();
        Ok(())
    }

    /// The name, driver and the limits that matter for a kernel.
    pub fn describe(&self) -> Value {
        describe(&self.adapter)
    }
}

/// The name, driver, and the limits that matter for a kernel beside the default ones.
pub fn describe(adapter: &Adapter) -> Value {
    let info = adapter.get_info();
    let (own, default) = (adapter.limits(), Limits::defaults());
    let limit = |of: fn(&Limits) -> u64| json!({ "adapter": of(&own), "default": of(&default) });
    json!({
        "name": info.name,
        "backend": info.backend.to_string(),
        "type": format!("{:?}", info.device_type),
        "driver": info.driver,
        "driver_info": info.driver_info,
        "vendor": info.vendor,
        "device": info.device,
        "timestamps": adapter.features().contains(Features::TIMESTAMP_QUERY),
        "subgroup_sizes": [info.subgroup_min_size, info.subgroup_max_size],
        "wgpu": "31.0.1",
        "limits": {
            "max_storage_buffers_per_shader_stage":
                limit(|l| l.max_storage_buffers_per_shader_stage.into()),
            "max_storage_buffer_binding_size": limit(|l| l.max_storage_buffer_binding_size),
            "max_uniform_buffer_binding_size": limit(|l| l.max_uniform_buffer_binding_size),
            "max_buffer_size": limit(|l| l.max_buffer_size),
            "max_compute_invocations_per_workgroup":
                limit(|l| l.max_compute_invocations_per_workgroup.into()),
            "max_compute_workgroup_size_x": limit(|l| l.max_compute_workgroup_size_x.into()),
            "max_compute_workgroup_storage_size":
                limit(|l| l.max_compute_workgroup_storage_size.into()),
            "max_compute_workgroups_per_dimension":
                limit(|l| l.max_compute_workgroups_per_dimension.into()),
        },
    })
}
