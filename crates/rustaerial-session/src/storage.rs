//! Where a session reads and writes files.

use std::fs::{self, File, OpenOptions, Permissions};
use std::io;
use std::path::{Path, PathBuf};

use rustaerial::format::{Disk, Files};

/// How a file is opened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// To read it.
    Read,
    /// To write it. It must be new, and a link that leads nowhere is not new.
    New,
    /// To write it, whether it is there or not. What it has stays, until it is written over.
    Write,
}

/// The files that an operation may use. The operations with `_with` in their names take one.
///
/// [`Disk`] has all files that the program itself may use, which is right for a person who
/// types the paths. A program that acts for somebody else brings its own, and then every
/// file that is read or written goes through it: models and all that they name, recordings,
/// pictures and converted models.
///
/// All methods take paths as somebody gave them. What they mean, for example where relative
/// ones begin, is up to the implementation.
pub trait Storage: Files {
    /// Opens a file.
    ///
    /// # Errors
    ///
    /// When it may not be used like this. [`io::ErrorKind::AlreadyExists`] if it is not new.
    fn open(&self, path: &Path, access: Access) -> io::Result<File>;

    /// The path of a file without links and detours. This storage accepts it too, and two
    /// paths of one file give the same.
    ///
    /// # Errors
    ///
    /// When there is no such file or it may not be used.
    fn real_path(&self, path: &Path) -> io::Result<PathBuf>;

    /// Who may use a file.
    ///
    /// # Errors
    ///
    /// When there is no such file or it may not be used.
    fn permissions(&self, path: &Path) -> io::Result<Permissions>;

    /// Gives a file another name. A file that has this name already is replaced.
    ///
    /// # Errors
    ///
    /// When one of the two may not be used, or the system refuses it.
    fn rename(&self, from: &Path, to: &Path) -> io::Result<()>;

    /// Removes a file. Of a link, only the link is removed.
    ///
    /// # Errors
    ///
    /// When there is no such file or it may not be used.
    fn remove(&self, path: &Path) -> io::Result<()>;

    /// Whether two paths lead to the same file, which is there.
    fn is_same_file(&self, a: &Path, b: &Path) -> bool {
        match (self.real_path(a), self.real_path(b)) {
            (Ok(a), Ok(b)) => a == b,
            _ => false,
        }
    }
}

impl Storage for Disk {
    fn open(&self, path: &Path, access: Access) -> io::Result<File> {
        match access {
            Access::Read => File::open(path),
            Access::New => File::create_new(path),
            Access::Write => OpenOptions::new().write(true).create(true).truncate(false).open(path),
        }
    }

    fn real_path(&self, path: &Path) -> io::Result<PathBuf> {
        path.canonicalize()
    }

    fn permissions(&self, path: &Path) -> io::Result<Permissions> {
        Ok(fs::metadata(path)?.permissions())
    }

    fn rename(&self, from: &Path, to: &Path) -> io::Result<()> {
        fs::rename(from, to)
    }

    fn remove(&self, path: &Path) -> io::Result<()> {
        fs::remove_file(path)
    }
}
