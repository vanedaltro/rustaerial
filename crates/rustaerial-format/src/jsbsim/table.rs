//! Reads the tables in functions.

use std::rc::Rc;

use rustaerial_model::aircraft::{Layer, Operation, Program, Register, TableSpecs};

use super::{Compiler, function};
use crate::document::{Element, Node};
use crate::memory;
use crate::report::{Message, Place, Report};

/// How many inputs a table can have. Each needs a level of elements in the file.
const MOST_INPUTS: usize = 8;

/// A table of a file whose numbers are among those of the aircraft.
pub(crate) struct Table {
    /// The input that each `independentVar` stands for, counted from 0.
    axes: Vec<usize>,
    content: Content,
    /// How many tables it has become.
    parts: usize,
}

enum Content {
    /// The number of a table with up to three inputs.
    Table(u32),
    /// What has one input less at each of these places.
    Places(Vec<(f64, Self)>),
}

/// Compiles a table. `inputs` are the registers of its `independentVar` elements in the order
/// of the file, or nothing if something is wrong with them.
pub(super) fn compile(
    element: Element<'_>,
    inputs: Option<&[Register]>,
    is_in_template: bool,
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    let known = compiler.functions.tables.get(&element.id()).cloned();
    let table = known.unwrap_or_else(|| {
        let table = read(element, compiler).map(Rc::new);
        compiler.functions.tables.insert(element.id(), table.clone());
        table
    })?;
    let inputs = inputs?;
    if !function::take(element, table.parts, is_in_template, compiler) {
        return None;
    }
    let mut keys = vec![Register::default(); table.axes.len()];
    for (axis, input) in table.axes.iter().zip(inputs) {
        keys[*axis] = *input;
    }
    Some(look_up(&table.content, &keys, program, compiler))
}

/// Reads a table and adds its numbers to those of the aircraft.
fn read(table: Element<'_>, compiler: &mut Compiler<'_>) -> Option<Table> {
    // Its numbers count once, even in a template.
    let size = 1 + letters_of(table) * memory::TABLE / memory::AIRCRAFT_PART;
    if !function::take(table, size, false, compiler) {
        return None;
    }
    let report = &mut *compiler.report;
    let axes = axes(table, report);
    let data: Vec<_> = table.children_named("tableData").collect();
    let read = match *data {
        [] => {
            report.error(table, "the table has no <tableData>");
            None
        }
        [single] => layer(single, report).map(Data::of_layer),
        _ => several(table, 2, report),
    };
    for child in table.children() {
        if !matches!(child.name(), "independentVar" | "tableData" | "description") {
            report.warn(child, "a table does not have this, so it has no effect");
        }
    }
    let (axes, data) = (axes?, read?);
    if axes.len() != data.inputs() {
        let text = format!(
            "its numbers need {} 'independentVar', and it has {}",
            data.inputs(),
            axes.len()
        );
        report.error(table, text);
        return None;
    }
    let tables = &mut compiler.aircraft.tables;
    let before = tables.tables.len();
    let content = data.add_to(tables);
    Some(Table { axes, content, parts: tables.tables.len() - before })
}

/// How much text there is in a table and its elements.
fn letters_of(table: Element<'_>) -> usize {
    let (mut waiting, mut count) = (vec![table], 0);
    while let Some(element) = waiting.pop() {
        for node in element.nodes() {
            match node {
                Node::Element(element) => waiting.push(element),
                Node::Text { text, .. } => count += text.len(),
                Node::Comment(_) => {}
            }
        }
    }
    count
}

/// The input that each `independentVar` stands for, counted from 0.
fn axes(table: Element<'_>, report: &mut Report) -> Option<Vec<usize>> {
    if let Some(kind) = table.value("type") {
        report.error_at(table, "type", format!("a table in a function cannot have type '{kind}'"));
        return None;
    }
    let mut axes = Vec::new();
    for variable in table.children_named("independentVar") {
        let lookup = variable.value("lookup").map_or("row", str::trim);
        let axis = match lookup {
            "row" | "" => Some(0),
            "column" => Some(1),
            "table" => Some(2),
            _ => lookup
                .strip_prefix("axis")
                .and_then(|n| n.parse().ok())
                .and_then(|n: usize| n.checked_sub(1).filter(|axis| *axis < MOST_INPUTS)),
        };
        let Some(axis) = axis else {
            let text = format!("'{lookup}' is not a part of a table; use row, column or table");
            report.error_at(variable, "lookup", text);
            return None;
        };
        if axes.contains(&axis) {
            report.error(variable, format!("the table has a '{lookup}' already"));
            return None;
        }
        axes.push(axis);
    }
    if axes.is_empty() {
        report.error(table, "the table needs an 'independentVar' with the name of a property");
        return None;
    }
    if let Some(missing) = (0..axes.len()).find(|axis| !axes.contains(axis)) {
        let names = ["row", "column", "table"];
        let name = names.get(missing).map_or_else(|| format!("axis{}", missing + 1), |&n| n.into());
        report.error(table, format!("an 'independentVar' with lookup=\"{name}\" is missing"));
        return None;
    }
    Some(axes)
}

/// The numbers of a table.
enum Data {
    /// With up to three inputs.
    Layers(Vec<Layer>),
    /// Tables with one input less at each of these places.
    Tables(Vec<(f64, Self)>),
}

impl Data {
    fn of_layer(layer: Layer) -> Self {
        Self::Layers(vec![layer])
    }

    fn inputs(&self) -> usize {
        match self {
            Self::Layers(layers) => {
                let in_one =
                    if layers.iter().any(|layer| !layer.columns.is_empty()) { 2 } else { 1 };
                in_one + usize::from(layers.len() > 1)
            }
            Self::Tables(tables) => 1 + tables.first().map_or(0, |(_, table)| table.inputs()),
        }
    }

    fn add_to(self, specs: &mut TableSpecs) -> Content {
        match self {
            Self::Layers(layers) => Content::Table(specs.add(layers)),
            Self::Tables(tables) => {
                let tables = tables.into_iter().map(|(place, data)| (place, data.add_to(specs)));
                Content::Places(tables.collect())
            }
        }
    }
}

/// Reads tables that are one after the other, each at its break point. `level` is how many
/// inputs there are at least without this one.
fn several(around: Element<'_>, level: usize, report: &mut Report) -> Option<Data> {
    if level >= MOST_INPUTS {
        report.error(around, format!("a table can have at most {MOST_INPUTS} inputs"));
        return None;
    }
    let mut tables: Vec<(f64, Data)> = Vec::new();
    for data in around.children_named("tableData") {
        let Some(written) = data.value("breakPoint") else {
            report
                .error(data, "attribute 'breakPoint' is missing; each of several tables needs it");
            return None;
        };
        let place = written.trim().parse().ok().filter(|place: &f64| place.is_finite());
        let Some(place) = place else {
            report.error_at(data, "breakPoint", format!("'{written}' is not a finite number"));
            return None;
        };
        let inner = if data.children_named("tableData").next().is_some() {
            several(data, level + 1, report)?
        } else {
            Data::of_layer(Layer { place, ..layer(data, report)? })
        };
        if let Some((before, _)) = tables.last()
            && *before >= place
        {
            let text = format!("the break points must rise, but {place} comes after {before}");
            report.error_at(data, "breakPoint", text);
            return None;
        }
        let inputs = tables.first().map_or(inner.inputs(), |(_, first)| first.inputs());
        if inputs != inner.inputs() {
            let text = format!("it needs {} inputs, and the first one {inputs}", inner.inputs());
            report.error(data, text);
            return None;
        }
        if inputs < 2 {
            report.error(data, "each of several tables needs rows and columns");
            return None;
        }
        tables.push((place, inner));
    }
    let is_flat =
        tables.iter().all(|(_, table)| matches!(table, Data::Layers(all) if all.len() == 1));
    // One nested table alone has one input more too, although it never matters.
    if is_flat && tables.len() > 1 {
        let layers = tables.into_iter().filter_map(|(_, table)| match table {
            Data::Layers(layers) => layers.into_iter().next(),
            Data::Tables(_) => None,
        });
        return Some(Data::Layers(layers.collect()));
    }
    Some(Data::Tables(tables))
}

/// Reads lines of numbers.
pub(super) fn layer(data: Element<'_>, report: &mut Report) -> Option<Layer> {
    let lines = lines_of(data);
    let mut wrong = |place: &Place, text: String| {
        report.add(Message::error(place.clone(), text).about(data.name()));
    };
    let Some((place, first)) = lines.first() else {
        wrong(data.place(), "the table has no numbers".into());
        return None;
    };
    let count = |line: &str| line.split_whitespace().count();
    let first_count = count(first);
    // The first line tells how many numbers each has, and the second whether there are
    // columns.
    let has_columns = lines.get(1).is_some_and(|(_, line)| count(line) == first_count + 1);
    let expected = if has_columns { first_count + 1 } else { 2 };
    if !has_columns && first_count != 2 {
        let text = format!(
            "this line has {first_count} numbers; a table has 2 in each line, or first the \
             columns and then lines with one number more"
        );
        wrong(place, text);
        return None;
    }
    let mut layer = Layer::default();
    for (number, (place, line)) in lines.iter().enumerate() {
        let is_header = has_columns && number == 0;
        if !is_header && count(line) != expected {
            let text = format!("this line has {} numbers and not {expected}", count(line));
            wrong(place, text);
            return None;
        }
        for (column, word) in line.split_whitespace().enumerate() {
            let value = word.parse().ok().filter(|value: &f64| value.is_finite());
            let Some(value) = value else {
                wrong(place, format!("'{word}' is not a finite number"));
                return None;
            };
            let (name, list) = match (is_header, column) {
                (true, _) => ("columns", &mut layer.columns),
                (_, 0) => ("rows", &mut layer.rows),
                _ => {
                    layer.values.push(value);
                    continue;
                }
            };
            if let Some(before) = list.last().filter(|before| **before >= value) {
                wrong(place, format!("the {name} must rise, but {value} comes after {before}"));
                return None;
            }
            list.push(value);
        }
    }
    Some(layer)
}

/// The lines of an element that hold something, with their places. A comment in a line
/// does not end it.
fn lines_of(data: Element<'_>) -> Vec<(Place, String)> {
    let mut lines: Vec<(Place, String)> = Vec::new();
    let mut is_new = true;
    for node in data.nodes() {
        let Node::Text { text, place, .. } = node else { continue };
        for (number, part) in text.split('\n').enumerate() {
            is_new |= number > 0;
            if is_new {
                let mut place = place.clone();
                if number > 0 {
                    place.line += u32::try_from(number).unwrap_or(u32::MAX - place.line);
                    place.column = 1;
                }
                lines.push((place, String::new()));
                is_new = false;
            }
            if let Some((_, line)) = lines.last_mut() {
                line.push_str(part);
            }
        }
    }
    lines.retain(|(_, line)| !line.trim().is_empty());
    lines
}

/// Adds the operations that look up a table, or all of them and then the results.
fn look_up(
    content: &Content,
    keys: &[Register],
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Register {
    match content {
        Content::Table(table) => {
            let registers = &mut compiler.aircraft.registers;
            program.compute(registers, Operation::Table(*table), &keys[..keys.len().min(3)])
        }
        Content::Places(tables) => {
            let (outer, inner) = keys.split_last().unwrap_or((&keys[0], &[]));
            let mut pairs = Vec::with_capacity(2 * tables.len());
            for (place, table) in tables {
                pairs.push(compiler.aircraft.registers.constant(*place));
                pairs.push(look_up(table, inner, program, compiler));
            }
            let registers = &mut compiler.aircraft.registers;
            let count = u32::try_from(pairs.len() / 2).unwrap_or(u32::MAX);
            let row = registers.row(program, &pairs);
            program.compute(registers, Operation::Interpolate(count), &[*outer, row])
        }
    }
}
