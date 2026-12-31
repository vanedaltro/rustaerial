//! Lets other programs watch environments.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use pyo3::prelude::*;
use rustaerial::env::EnvBatch;
use rustaerial::math::Real;
use rustaerial_watch::{Folder, Options};

use crate::errors::{EngineError, Exclusive};

/// How long to wait for a thread that uses it.
const PATIENCE: Duration = Duration::from_secs(1);

/// A socket for watchers, until it is closed.
#[pyclass(frozen, module = "rustaerial._engine")]
pub struct Broadcast {
    inner: Arc<Inner>,
    path: PathBuf,
}

struct Inner {
    open: Exclusive<Option<rustaerial_watch::Broadcast>>,
    /// The number of the batch that is shown. The one before it may still make steps.
    present: AtomicU64,
}

#[pymethods]
impl Broadcast {
    #[new]
    fn new(title: String, folder: Option<PathBuf>) -> PyResult<Self> {
        let options = Options { title, folder: folder.map(Folder::at) };
        let open = rustaerial_watch::Broadcast::open(options)
            .map_err(|error| EngineError::new_err(error.to_string()))?;
        let path = open.path().to_owned();
        let inner = Inner { open: Exclusive::new(Some(open)), present: AtomicU64::new(0) };
        Ok(Self { inner: Arc::new(inner), path })
    }

    fn path(&self) -> &Path {
        &self.path
    }

    /// Says goodbye to the watchers. After a fork, that is for the other process to do.
    fn close(&self, py: Python<'_>) -> PyResult<()> {
        py.detach(|| {
            if self.inner.open.is_forked() {
                return Ok(());
            }
            // Another thread may be noting a step, which takes only a moment.
            let begin = Instant::now();
            loop {
                match self.inner.open.lock() {
                    Ok(mut open) => {
                        drop(open.take());
                        return Ok(());
                    }
                    Err(error) if begin.elapsed() > PATIENCE => return Err(error),
                    Err(_) => thread::sleep(Duration::from_millis(1)),
                }
            }
        })
    }
}

/// Where a batch is shown, and its number there.
#[derive(Default)]
pub struct Shown(Mutex<Option<(Arc<Inner>, u64)>>);

impl Shown {
    pub fn show<T: Real>(&self, on: &Broadcast, batch: &EnvBatch<T>) -> PyResult<()> {
        let mut open = on.inner.open.lock()?;
        let Some(open) = &mut *open else {
            return Err(EngineError::new_err("this broadcast is closed"));
        };
        // It is the full path that `load_task` gave.
        open.show(batch, Some(Path::new(&batch.task().model)));
        let number = on.inner.present.fetch_add(1, Ordering::Relaxed) + 1;
        if let Ok(mut shown) = self.0.lock() {
            *shown = Some((Arc::clone(&on.inner), number));
        }
        Ok(())
    }

    /// Notes a step. If the broadcast cannot be used now, for example because it is just being
    /// closed, nobody is told of this step.
    pub fn note<T: Real>(&self, batch: &EnvBatch<T>) {
        let Ok(shown) = self.0.lock() else { return };
        if let Some((inner, number)) = &*shown
            && inner.present.load(Ordering::Relaxed) == *number
            && let Ok(mut open) = inner.open.lock()
            && let Some(open) = &mut *open
        {
            open.note(batch);
        }
    }
}
