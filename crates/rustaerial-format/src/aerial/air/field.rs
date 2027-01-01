use rustaerial_math::Vec3;
use rustaerial_model::air::{FieldSpec, Grid};

use super::grid;
use crate::aerial::read::{Item, Reader};
use crate::aerial::table::{Entry, Field, NAME, Need, Sign, Value};
use crate::aerial::units::Quantity;
use crate::document::Element;
use crate::names::Affixes;

/// Every one of them costs time at every rotor in every step, and the time to read its file.
const MOST_FIELDS: usize = 16;

pub(super) static FIELD: Entry = Entry {
    name: "field",
    about: "Wind on a regular grid in space, and optionally over time, from a file. It is added to \
            the other wind",
    is_single: false,
    fields: &[
        NAME,
        Field::new(
            "file",
            Value::File,
            "The file, seen from the file with this element. Its first line names columns, such as \
             't x y z u v w', and each other line has the velocity u v w in m/s at a moment t in s \
             and a place x y z in m",
        )
        .own()
        .needed(Need::Here),
        Field::new(
            "position",
            Value::Numbers(Quantity::Length, 3, Sign::Any),
            "Where the origin of the places in the file is in the world; 0 0 0 if left out",
        )
        .own(),
        Field::number(
            "factor",
            Quantity::Ratio,
            Sign::Any,
            "The velocities are multiplied by this; 1 if left out",
        )
        .own(),
        Field::new(
            "outside",
            Value::Word(&["nothing", "edge"]),
            "What it adds outside of its grid: nothing, which is the default, or the wind at the \
             nearest edge",
        )
        .own(),
    ],
    children: &[],
};

pub(super) fn read<'a>(
    reader: &mut Reader<'_, 'a, '_>,
    element: Element<'a>,
    item: &Item<'a>,
) -> FieldSpec {
    let numbers = item.numbers("position").and_then(|numbers| numbers.try_into().ok());
    FieldSpec {
        name: reader.name("field", element, &Affixes::default()),
        position: numbers.map_or(Vec3::ZERO, Vec3::from_array),
        factor: item.number("factor").unwrap_or(1.0),
        is_extended: item.word("outside") == Some("edge"),
        grid: grid_of(reader, element).unwrap_or_default(),
    }
}

/// `None` if something is wrong with the file, which is reported then.
fn grid_of<'a>(reader: &mut Reader<'_, 'a, '_>, element: Element<'a>) -> Option<Grid> {
    let fields = &reader.context.builder.air.fields;
    if fields.len() >= MOST_FIELDS {
        let text = format!("a model can have at most {MOST_FIELDS} wind fields");
        reader.context.report.error(element, text);
        return None;
    }
    let taken: usize = fields.iter().map(|field| field.grid.velocities.len()).sum();
    let room = Grid::MOST.saturating_sub(taken);
    grid::read(element, room, reader.context.files, reader.context.report)
}
