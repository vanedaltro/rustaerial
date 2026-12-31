//! What touches, and how hard.

use std::collections::BTreeMap;

use rustaerial_live::Document;
use rustaerial_math::Vec3;

use crate::paper::{Paper, fixed, width};
use crate::text::fit;
use crate::theme::Ink;

/// Two bodies, and the force between them in N.
type Touch = ([usize; 2], f64);

/// The contacts of the moment that was shown last. They are calculated again for each other
/// moment, which takes about as long as a step.
#[derive(Debug, Default)]
pub struct Contacts {
    moment: Option<u64>,
    /// How many points there are, and what touches. Nothing if it is not known.
    seen: Option<(usize, Vec<Touch>)>,
}

impl Contacts {
    fn look(&mut self, document: &mut Document) {
        let moment = document.timeline().shown().id();
        if self.moment == Some(moment) {
            return;
        }
        self.moment = Some(moment);
        self.seen = document.contacts().ok().map(|contacts| {
            // Two bodies often touch at several points. The sum is what one wants to know.
            let mut sums = BTreeMap::<[usize; 2], Vec3<f64>>::new();
            for contact in &contacts {
                *sums.entry(contact.bodies).or_insert(Vec3::ZERO) += contact.force;
            }
            let sums = sums.into_iter().map(|(bodies, force)| (bodies, force.norm()));
            (contacts.len(), sums.collect())
        });
    }

    pub fn write(&mut self, document: &mut Document, paper: &mut Paper) {
        self.look(document);
        let Some((points, touches)) = &self.seen else {
            paper.title("Contacts", false);
            paper.text(1, 1, Ink::Faint, "A recording has none.");
            return;
        };
        paper.title(&format!("Contacts ({points})"), false);
        if touches.is_empty() {
            paper.text(1, 1, Ink::Faint, "Nothing touches.");
        }
        let size = paper.size();
        let rows = usize::from(size.rows.saturating_sub(1));
        let count = if touches.len() > rows { rows.saturating_sub(1) } else { touches.len() };
        for (row, (bodies, force)) in (1..).zip(&touches[..count]) {
            let end = size.columns.saturating_sub(3);
            let force = fixed(*force, 1);
            paper.text_before(end, row, Ink::Strong, &force);
            paper.text(end + 1, row, Ink::Faint, "N");
            let room = end.saturating_sub(width(&force) + 2);
            let name = |body: usize| document.parts().get(body).map_or("", |part| &part.name);
            let [first, second] = bodies.map(name);
            // Each has half, or what the other leaves.
            let half = room.saturating_sub(3) / 2;
            let first = fit(first, half.max(room.saturating_sub(width(second).saturating_add(3))));
            let second = fit(second, room.saturating_sub(width(&first) + 3));
            paper.text(1, row, Ink::Text, &format!("{first} - {second}"));
        }
        if count < touches.len() {
            let text = format!("and {} more", touches.len() - count);
            paper.text(1, size.rows - 1, Ink::Faint, &text);
        }
    }
}
