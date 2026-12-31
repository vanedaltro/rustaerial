//! Puts files of the repository where the package takes them from: the models and tasks of
//! `examples`, and the licences.

use std::path::Path;
use std::{env, fs, io};

fn main() -> io::Result<()> {
    let root = env::var("CARGO_MANIFEST_DIR").map_err(io::Error::other)?;
    let out = env::var("OUT_DIR").map_err(io::Error::other)?;
    let repository = Path::new(&root).join("../..");
    // In the package, the licences of others keep their place beside the notices.
    for (from, to) in [
        ("examples", "examples"),
        ("LICENSE", "licenses/LICENSE"),
        ("THIRD-PARTY.md", "licenses/THIRD-PARTY.md"),
        ("licenses", "licenses/licenses"),
    ] {
        let (from, to) = (repository.join(from), Path::new(&out).join(to));
        println!("cargo::rerun-if-changed={}", from.display());
        // A file that is no longer there must not stay in the package.
        if to.is_dir() {
            fs::remove_dir_all(&to)?;
        }
        if let Some(parent) = to.parent() {
            fs::create_dir_all(parent)?;
        }
        copy(&from, &to)?;
    }
    // The package does not import drawings, and has no server for assistants.
    for other in ["cad", "assistant-tasks"] {
        fs::remove_dir_all(Path::new(&out).join("examples").join(other))?;
    }
    Ok(())
}

/// Copies a file, or a folder with all that is in it.
fn copy(from: &Path, to: &Path) -> io::Result<()> {
    if !from.is_dir() {
        return fs::copy(from, to).map(drop);
    }
    fs::create_dir_all(to)?;
    for entry in fs::read_dir(from)? {
        let entry = entry?;
        copy(&entry.path(), &to.join(entry.file_name()))?;
    }
    Ok(())
}
