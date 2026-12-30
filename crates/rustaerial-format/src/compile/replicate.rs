//! `replicate`: several copies of what is inside.

use rustaerial_math::Vec3;

use super::bodies::{Item, Level, Part, class_inside};
use super::{Context, Scope};
use crate::names::Affixes;
use crate::pose::{Pose, euler};
use crate::value::Layers;

/// The content once for each copy, the last copy first.
pub(super) fn copies<'a>(
    context: &mut Context<'a, '_>,
    item: &Item<'a>,
    body: usize,
) -> Vec<Level<'a>> {
    let Item { element, scope } = item;
    let layers = Layers::only(*element);
    layers.require(&["count"], context.report);
    let count = layers.integer("count", context.report).unwrap_or(1);
    let offset = layers.numbers("offset", context.report).map_or(Vec3::ZERO, Vec3::from_array);
    let angles: [f64; 3] = layers.numbers("euler", context.report).unwrap_or_default();
    let separator = element.value("sep").unwrap_or_default();
    let class = class_inside(context, item);
    let settings = &context.sources[scope.source].settings;

    // All suffixes have the length of the count.
    let digits = count.to_string().len();
    let mut position = Vec3::ZERO;
    let mut levels = Vec::new();
    for copy in 0..count {
        if !context.count(*element) {
            break;
        }
        // Not the turn of the copy before and one more, which would add up errors.
        let attitude = euler(angles.map(|angle| f64::from(copy) * angle), settings);
        let frame = scope.frame.then(Pose { position, attitude });
        position += attitude.rotate(offset);
        let suffix = format!("{separator}{copy:0digits$}");
        let own = Affixes { suffix, ..Affixes::default() };
        let affixes = context.names.copy(*element, &scope.affixes, &own, context.report);
        let Some(affixes) = affixes else { break };
        levels.push(Level {
            children: element.children(),
            scope: Scope { class, affixes, frame, ..scope.clone() },
            body,
            part: Part::Replica,
        });
    }
    levels.reverse();
    levels
}
