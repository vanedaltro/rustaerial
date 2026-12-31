//! The connection to a graphics card.

use std::sync::{Arc, Mutex, MutexGuard, OnceLock, PoisonError};

use wgpu::{
    Adapter, Backends, Device, DeviceDescriptor, DeviceType, Features, Instance,
    InstanceDescriptor, Limits, MemoryHints, PowerPreference, Queue, RequestAdapterOptions,
};

use crate::RenderError;

/// Which kind of driver to use.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Driver {
    /// The fastest graphics card, or a driver in software if there is no card.
    #[default]
    Best,
    /// Only a driver that draws with the processor: Mesa's llvmpipe on Linux and WARP on
    /// Windows. macOS has none.
    Software,
}

/// What draws.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceInfo {
    /// The name of the card, such as `Apple M2`.
    pub name: String,
    /// What it is spoken to with: `metal`, `vulkan` or `dx12`.
    pub interface: String,
    /// Whether the processor does the work.
    pub is_software: bool,
}

/// An open graphics card. It never needs a window or a display: pictures are drawn into
/// memory, and whoever has a window shows them there.
#[derive(Debug)]
pub struct Gpu {
    pub(crate) device: Device,
    pub(crate) queue: Queue,
    info: DeviceInfo,
    faults: Arc<Mutex<Faults>>,
}

/// What the driver reported. It does so from its own threads and at any time, so this
/// waits until somebody asks.
#[derive(Debug, Default)]
struct Faults {
    lost: Option<String>,
    first: Option<String>,
}

fn lock(faults: &Mutex<Faults>) -> MutexGuard<'_, Faults> {
    // Two texts are whole whatever a thread did that panicked.
    faults.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The way to all drivers. One is enough for the whole program.
fn instance() -> &'static Instance {
    static INSTANCE: OnceLock<Instance> = OnceLock::new();
    INSTANCE.get_or_init(|| {
        let mut description = InstanceDescriptor::new_without_display_handle();
        // OpenGL is left out: its drivers differ most, and where it is the only one, the
        // drivers in software are there too.
        description.backends = Backends::METAL | Backends::VULKAN | Backends::DX12;
        Instance::new(description)
    })
}

/// Whether WARP draws, the driver in software of Windows.
fn is_warp(info: &DeviceInfo) -> bool {
    info.is_software && info.interface == "dx12"
}

/// Waits until no other renderer draws with WARP, and keeps them waiting until the result is
/// dropped. Its compiler for shaders crashes the program if several threads need it at the same
/// time. It draws one picture with all processors, so little is lost.
fn turn(info: &DeviceInfo) -> Option<MutexGuard<'static, ()>> {
    static TURN: Mutex<()> = Mutex::new(());
    // It guards no data that a thread could leave half changed.
    is_warp(info).then(|| TURN.lock().unwrap_or_else(PoisonError::into_inner))
}

impl Gpu {
    /// Opens a graphics card.
    ///
    /// # Errors
    ///
    /// [`RenderError::NoDevice`] if there is none of this kind.
    pub fn open(driver: Driver) -> Result<Self, RenderError> {
        let adapter = pollster::block_on(instance().request_adapter(&RequestAdapterOptions {
            power_preference: PowerPreference::HighPerformance,
            force_fallback_adapter: driver == Driver::Software,
            ..RequestAdapterOptions::default()
        }));
        let adapter = adapter.map_err(|_| RenderError::NoDevice(advice(driver).into()))?;
        Self::with_adapter(&adapter)
    }

    fn with_adapter(adapter: &Adapter) -> Result<Self, RenderError> {
        let found = adapter.get_info();
        let info = DeviceInfo {
            is_software: found.device_type == DeviceType::Cpu,
            interface: found.backend.to_str().into(),
            name: found.name,
        };
        // Opening it compiles shaders of `wgpu`.
        let _turn = turn(&info);
        let able = adapter.limits();
        let required_limits = Limits {
            max_buffer_size: able.max_buffer_size,
            ..Limits::downlevel_defaults().using_resolution(able)
        };
        let request = adapter.request_device(&DeviceDescriptor {
            label: Some("rustaerial"),
            required_features: Features::empty(),
            required_limits,
            memory_hints: MemoryHints::Performance,
            ..DeviceDescriptor::default()
        });
        let (device, queue) = pollster::block_on(request).map_err(|error| {
            RenderError::NoDevice(format!("{} cannot be opened: {error}", info.name))
        })?;

        let faults = Arc::<Mutex<Faults>>::default();
        // Without these two, `wgpu` would panic.
        let errors = Arc::clone(&faults);
        device.on_uncaptured_error(Arc::new(move |error: wgpu::Error| {
            lock(&errors).first.get_or_insert_with(|| error.to_string());
        }));
        let losses = Arc::clone(&faults);
        device.set_device_lost_callback(move |reason, message| {
            let why = if message.is_empty() { format!("{reason:?}") } else { message };
            lock(&losses).lost.get_or_insert(why);
        });
        Ok(Self { device, queue, info, faults })
    }

    /// To be held while the card has something to do. Whoever holds it must not wait for
    /// another one, and must not call functions of the user.
    pub(crate) fn turn(&self) -> Option<MutexGuard<'static, ()>> {
        turn(&self.info)
    }

    /// What draws.
    #[must_use]
    pub fn info(&self) -> &DeviceInfo {
        &self.info
    }

    /// The largest width and height of a picture in pixels.
    #[must_use]
    pub fn largest_side(&self) -> u32 {
        self.device.limits().max_texture_dimension_2d
    }

    /// What went wrong since the last call. A lost card stays lost.
    pub(crate) fn check(&self) -> Result<(), RenderError> {
        let mut faults = lock(&self.faults);
        // What follows from a loss says less than the loss itself.
        let first = faults.first.take();
        match (&faults.lost, first) {
            (Some(why), _) => Err(RenderError::DeviceLost(why.clone())),
            (None, Some(why)) => Err(RenderError::Driver(why)),
            (None, None) => Ok(()),
        }
    }
}

fn advice(driver: Driver) -> &'static str {
    match driver {
        _ if cfg!(target_os = "macos") && driver == Driver::Software => {
            "macOS has no driver that draws in software; draw with the graphics card instead"
        }
        Driver::Software => {
            "there is no driver that draws in software; on Linux, install that of Mesa, for \
             example with `apt install mesa-vulkan-drivers`"
        }
        Driver::Best => {
            "there is no graphics card with a driver for Metal, Vulkan or DirectX 12; on Linux, \
             Mesa can draw without a card, for example after `apt install mesa-vulkan-drivers`"
        }
    }
}

/// Whether tests can draw on this machine. If not, they say so and test nothing. With
/// `REQUIRE_GPU` in the environment, as in CI, that is a failure.
///
/// # Panics
///
/// See above.
#[doc(hidden)]
#[must_use]
pub fn can_test() -> bool {
    match Gpu::open(Driver::Best) {
        Ok(_) => true,
        Err(error) if std::env::var_os("REQUIRE_GPU").is_some() => panic!("{error}"),
        Err(error) => {
            eprintln!("skipped: {error}");
            false
        }
    }
}
