//! What was read from the moments of a timeline, so that each is read only once.

use std::sync::Arc;

use rustaerial_session::Moment;

use crate::Timeline;

/// One thing for each moment, in the same order.
#[derive(Clone, Debug)]
pub(crate) struct Kept<T> {
    /// With the number of the moment.
    list: Vec<(u64, T)>,
    edition: u64,
}

impl<T> Default for Kept<T> {
    fn default() -> Self {
        Self { list: Vec::new(), edition: 0 }
    }
}

impl<T> Kept<T> {
    /// Reads at most `most` moments that it does not have yet, and returns how many.
    pub fn update(
        &mut self,
        timeline: &Timeline,
        most: usize,
        mut read: impl FnMut(&Arc<Moment>) -> T,
    ) -> usize {
        let moments = timeline.moments();
        if self.edition != timeline.edition() {
            // Some moments are gone. What was read of the others is still true.
            let mut old = std::mem::take(&mut self.list).into_iter();
            let kept = moments.iter().map_while(|moment| old.find(|(id, _)| *id == moment.id()));
            self.list = kept.collect();
            self.edition = timeline.edition();
        }
        let new = &moments[self.list.len().min(moments.len())..];
        self.list.extend(new.iter().take(most).map(|moment| (moment.id(), read(moment))));
        new.len().min(most)
    }

    #[cfg(test)]
    pub fn of(list: Vec<(u64, T)>) -> Self {
        Self { list, edition: 0 }
    }

    /// Forgets everything, for another run or recording.
    pub fn clear(&mut self) {
        self.list.clear();
    }

    /// What was read so far.
    pub fn list(&self) -> &[(u64, T)] {
        &self.list
    }
}
