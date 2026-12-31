//! What the numbers were measured on.

use std::process::Command;

use serde_json::{Value, json};

fn output(program: &str, arguments: &[&str]) -> Option<String> {
    let output = Command::new(program).args(arguments).output().ok()?;
    let text = String::from_utf8(output.stdout).ok()?;
    let text = text.trim();
    (output.status.success() && !text.is_empty()).then(|| text.to_owned())
}

/// The name of the processor, however the system tells it.
fn processor() -> Option<String> {
    if cfg!(target_os = "macos") {
        return output("sysctl", &["-n", "machdep.cpu.brand_string"]);
    }
    if cfg!(windows) {
        return std::env::var("PROCESSOR_IDENTIFIER").ok();
    }
    let text = std::fs::read_to_string("/proc/cpuinfo").ok()?;
    let line = text.lines().find(|line| line.starts_with("model name"))?;
    Some(line.split_once(':')?.1.trim().to_owned())
}

/// How many programs wanted to run in the last 1, 5 and 15 minutes. Windows does not say.
pub fn load() -> Option<String> {
    if cfg!(target_os = "macos") {
        return output("sysctl", &["-n", "vm.loadavg"]);
    }
    std::fs::read_to_string("/proc/loadavg").ok().map(|text| text.trim().to_owned())
}

pub fn describe() -> Value {
    let system = if cfg!(target_os = "macos") {
        output("sw_vers", &["-productVersion"]).map(|version| format!("macOS {version}"))
    } else if cfg!(windows) {
        output("cmd", &["/C", "ver"])
    } else {
        output("uname", &["-sr"])
    };
    json!({
        "processor": processor(),
        "threads": std::thread::available_parallelism().map_or(1, |threads| threads.get()),
        "system": system,
        "architecture": std::env::consts::ARCH,
        "rustc": output("rustc", &["--version"]),
        "commit": output("git", &["rev-parse", "HEAD"]),
        "has_local_changes": output("git", &["status", "--porcelain"]).is_some(),
        "load_at_start": load(),
    })
}
