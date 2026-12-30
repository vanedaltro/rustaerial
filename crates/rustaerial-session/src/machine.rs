//! What a benchmark has to say about the machine.

use std::fs;
use std::num::NonZero;
use std::process::Command;
use std::thread::available_parallelism;

use serde::Serialize;

/// A computer, as far as it matters for the speed. What the system does not tell is
/// `None`. Nothing here names its owner.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Machine {
    /// The name of the processor.
    pub processor: Option<String>,
    /// How many threads it runs at the same time.
    pub cores: usize,
    /// Its memory in bytes.
    pub memory: Option<u64>,
    /// The operating system, with its version if known.
    pub system: String,
    /// The kind of processor that this program is for, such as `aarch64`.
    pub architecture: String,
    /// How many programs wanted to run in the last minute, on average. Well below
    /// `cores` on an idle machine.
    pub load: Option<f64>,
}

impl Machine {
    /// This machine now.
    pub(crate) fn now() -> Self {
        let mut machine = Self {
            processor: None,
            cores: available_parallelism().map_or(1, NonZero::get),
            memory: None,
            system: std::env::consts::OS.into(),
            architecture: std::env::consts::ARCH.into(),
            load: None,
        };
        match std::env::consts::OS {
            "macos" => machine.ask_macos(),
            "linux" => machine.ask_linux(),
            // Windows says the rest only through its own functions.
            _ => machine.processor = std::env::var("PROCESSOR_IDENTIFIER").ok(),
        }
        machine
    }

    fn ask_macos(&mut self) {
        let ask = |name: &str| {
            let output = Command::new("/usr/sbin/sysctl").args(["-n", name]).output().ok()?;
            let text = String::from_utf8(output.stdout).ok()?.trim().to_owned();
            (!text.is_empty()).then_some(text)
        };
        self.processor = ask("machdep.cpu.brand_string");
        self.memory = ask("hw.memsize").and_then(|bytes| bytes.parse().ok());
        if let Some(version) = ask("kern.osproductversion") {
            self.system = format!("macOS {version}");
        }
        // As in `{ 1.50 1.25 1.10 }`, on some systems with a comma for the point.
        self.load = ask("vm.loadavg")
            .and_then(|load| load.split_whitespace().nth(1)?.replace(',', ".").parse().ok());
    }

    fn ask_linux(&mut self) {
        let after = |path: &str, name: &str, separator: char| {
            let text = fs::read_to_string(path).ok()?;
            let mut lines = text.lines().filter_map(|line| line.split_once(separator));
            let (_, value) = lines.find(|(key, _)| key.trim() == name)?;
            Some(value.trim().trim_matches('"').to_owned())
        };
        self.processor = after("/proc/cpuinfo", "model name", ':');
        let memory = after("/proc/meminfo", "MemTotal", ':');
        self.memory = memory
            .and_then(|text| text.split_whitespace().next()?.parse::<u64>().ok())
            .map(|kilobytes| kilobytes * 1024);
        if let Some(name) = after("/etc/os-release", "PRETTY_NAME", '=') {
            self.system = name;
        }
        let load = fs::read_to_string("/proc/loadavg").ok();
        self.load = load.and_then(|text| text.split_whitespace().next()?.parse().ok());
    }
}
