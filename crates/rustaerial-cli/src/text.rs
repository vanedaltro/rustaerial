//! Results for people to read.

use std::fmt::Write;
use std::path::Path;

use rustaerial_session::{
    BenchReport, Confidence, ContactInfo, ConvertSummary, CopyFailure, Data, ImportSummary,
    ModelForm, Reading, RecordingSummary, RunEnd, RunSummary, Session, SessionInfo, TouchInfo,
    When,
};

use crate::commands::{Drawn, Flown};

/// More failed copies or contacts than this are only counted.
const MOST_SHOWN: usize = 10;

/// More parts than this are only counted. JSON has all of them.
const MOST_PARTS: usize = 40;

pub fn check(path: &Path, model: &SessionInfo, warnings: usize) -> String {
    let warnings = match warnings {
        0 => String::new(),
        count => format!(", with {}", counted(count, "warning")),
    };
    format!("{} is valid{warnings}: {}", path.display(), contents(model))
}

fn contents(model: &SessionInfo) -> String {
    let plural = |count, one: &str| counted(count, one);
    let bodies =
        if model.bodies == 1 { "1 body".into() } else { format!("{} bodies", model.bodies) };
    let batteries = if model.batteries == 1 {
        "1 battery".into()
    } else {
        format!("{} batteries", model.batteries)
    };
    format!(
        "{bodies}, {}, {}, {}, {batteries}, {}",
        plural(model.joints, "joint"),
        plural(model.actuators, "actuator"),
        plural(model.rotors, "rotor"),
        plural(model.sensors, "sensor"),
    )
}

pub fn counted(count: usize, one: &str) -> String {
    format!("{count} {one}{}", if count == 1 { "" } else { "s" })
}

pub fn run(answer: &Flown<'_>) -> String {
    let Flown { summary, final_state: state, contacts, first_touch, recording, .. } = answer;
    let RunSummary { end, steps, time, simulated_time, wall_time, copies, threads, .. } = summary;
    let mut text = String::new();
    let of_copy = if *copies == 1 { String::new() } else { format!(" of copy 0 of {copies}") };
    line(&mut text, &format!("State{of_copy} after {} s:", number(*time)));
    text += &table(state.iter().map(|reading| {
        ["", &reading.info.path, &data(&reading.data), unit(reading.info.unit)].map(String::from)
    }));
    touches(&mut text, &of_copy, contacts, *first_touch);
    let speed = if *wall_time > 0.0 {
        format!(", {} times real time", number_of(simulated_time / wall_time, 3))
    } else {
        String::new()
    };
    line(
        &mut text,
        &format!(
            "\nFlew {} s in {steps} step{} with {} and {}. It took {} s{speed}.",
            number(*simulated_time),
            if *steps == 1 { "" } else { "s" },
            if *copies == 1 { "1 copy".into() } else { format!("{copies} copies") },
            counted(*threads, "thread"),
            number_of(*wall_time, 3),
        ),
    );
    if let Some(RecordingSummary { path, rows, columns, .. }) = recording {
        let columns = counted(columns.len(), "column");
        line(&mut text, &format!("Recorded {rows} rows with {columns} to {}", path.display()));
    }
    if *end == RunEnd::Failed {
        line(&mut text, "The simulation failed: no copy could go on.");
    }
    failures(&mut text, &summary.failures);
    text
}

/// The bodies that touch now, and those that touched first.
fn touches(text: &mut String, of_copy: &str, contacts: &[ContactInfo], first: Option<&TouchInfo>) {
    if !contacts.is_empty() {
        line(text, &format!("\nContacts{of_copy}, with the force on the second body:"));
        *text += &table(contacts.iter().take(MOST_SHOWN).map(|contact| {
            let ContactInfo { bodies: [one, other], position, force, .. } = contact;
            let [position, force] = [position, force].map(|numbers| {
                numbers.iter().map(|content| number_of(*content, 3)).collect::<Vec<_>>().join(" ")
            });
            ["", one, other, &format!("at {position} m"), &format!("{force} N")].map(String::from)
        }));
        if contacts.len() > MOST_SHOWN {
            line(text, &format!("  {} contacts in all", contacts.len()));
        }
    }
    if let Some(TouchInfo { bodies: [one, other], shapes: [a, b] }) = first {
        line(text, &format!("\nFirst touch{of_copy}: {one} with {other} ({a} with {b})"));
    }
}

fn failures(text: &mut String, failures: &[CopyFailure]) {
    for CopyFailure { copy, time, quantity } in failures.iter().take(MOST_SHOWN) {
        let quantity = quantity.to_lowercase();
        let time = number(*time);
        line(
            text,
            &format!(
                "Copy {copy} failed at {time} s: its {quantity} became infinite or undefined."
            ),
        );
    }
    if failures.len() > MOST_SHOWN {
        line(text, &format!("{} copies failed in all.", failures.len()));
    }
}

pub fn convert(model: &Path, summary: &ConvertSummary) -> String {
    let form = match summary.form {
        ModelForm::Portable => "portable",
        ModelForm::Plain => "plain",
    };
    if summary.written.is_empty() {
        return format!("{} already has the {form} form, so nothing changed", model.display());
    }
    let files: Vec<_> = summary.written.iter().map(|file| file.display().to_string()).collect();
    format!("Wrote the {form} form to {}", files.join(", "))
}

pub fn import(typed: &Path, summary: &ImportSummary) -> String {
    let ImportSummary { parts, vehicle, missing, model, .. } = summary;
    let mut text = String::new();
    line(&mut text, &format!("{} has {}:", summary.file.display(), counted(parts.len(), "part")));
    let millimetres = |size: [f64; 3]| {
        let [x, y, z] = size.map(|side| number_of(side * 1e3, 4));
        format!("{x} x {y} x {z} mm")
    };
    text += &table(parts.iter().take(MOST_PARTS).map(|part| {
        let mass = match (part.mass, part.size, part.volume) {
            (Some(mass), ..) => format!("{} g", number_of(mass * 1e3, 4)),
            (None, Some(_), None) => "no volume".into(),
            _ => String::new(),
        };
        let size = part.size.map_or(String::new(), millimetres);
        [String::new(), part.path.clone(), size, mass]
    }));
    if parts.len() > MOST_PARTS {
        line(&mut text, &format!("  {} more", parts.len() - MOST_PARTS));
    }
    let guesses = guesses(summary);
    if !guesses.is_empty() {
        line(&mut text, "\nFound, but nobody agreed yet, so it has no effect:");
        text += &table(guesses.into_iter());
    }

    if let Some(vehicle) = vehicle {
        line(&mut text, &format!("\nThe vehicle '{}':", vehicle.name));
        // To a thousandth of a millimetre, because the rest is noise.
        let center = vehicle.center.map(|side| number((side * 1e6).round() / 1e3)).join(" ");
        let mut rows = vec![
            ("mass", format!("{} kg", number(vehicle.mass))),
            ("size", vehicle.size.map_or(String::new(), millimetres)),
            ("centre of mass", format!("{center} mm")),
        ];
        if let Some(way) = vehicle.balance {
            let [front, left] = way.map(|side| number((side * 1e6).round() / 1e3 + 0.0));
            let text = format!("{front} mm before the middle of the rotors, {left} mm to the left");
            rows.push(("balance", text));
        }
        for (title, names) in [
            ("rotors", &vehicle.rotors),
            ("joints", &vehicle.joints),
            ("sensors", &vehicle.sensors),
        ] {
            rows.push((title, if names.is_empty() { "none".into() } else { names.join(", ") }));
        }
        text += &table(
            rows.into_iter().map(|(title, content)| [String::new(), title.to_owned(), content]),
        );
    }
    if let Some(missing) = missing {
        line(&mut text, &format!("\nThere can be no model yet: {missing}"));
    }

    let Some(model) = model else {
        let file = quoted(&typed.display().to_string());
        line(&mut text, "\nNothing was written. To make a model with all that was found:");
        line(&mut text, &format!("  rustaerial import {file} --accept --output FOLDER"));
        return text;
    };
    let others = counted(model.files.len().saturating_sub(2), "mesh file");
    line(&mut text, &format!("\nWrote {} with {others}", model.path.display()));
    let settings = model.settings.display();
    line(&mut text, &format!("Its settings are in {settings}. Change them to import it again"));
    if let (Some(control), Some(vehicle)) = (model.hover_control, vehicle)
        && !vehicle.rotors.is_empty()
    {
        line(&mut text, "\nTo let it hover 1 m above the floor:");
        let path = quoted(&model.path.display().to_string());
        let (name, control) = (&vehicle.name, number(control));
        line(
            &mut text,
            &format!(
                "  rustaerial run {path} --set \"body/{name}/position=0 0 1\" \
             --set \"actuator/*/control={control}\" --settle-rotors"
            ),
        );
    }
    text
}

/// What has no effect yet: what it is, how sure that is, and why.
fn guesses(summary: &ImportSummary) -> Vec<[String; 4]> {
    let settings = &summary.settings;
    let mut rows = Vec::new();
    let mut add = |what: String, confidence: Option<Confidence>, reason: &str| {
        let confidence = match confidence {
            Some(Confidence::High) => "sure",
            Some(Confidence::Medium) => "likely",
            Some(Confidence::Low) => "unsure",
            None => "",
        };
        rows.push([String::new(), what, confidence.into(), reason.into()]);
    };
    if let Some(unit) = settings.unit.as_ref().filter(|own| !own.confirmed) {
        add(format!("unit {}", unit.length), None, &unit.reason);
    }
    if let Some(guess) = &summary.axes {
        add("other axes".into(), None, &guess.reason);
    }
    for own in settings.parts.iter().filter(|own| !own.confirmed) {
        add(format!("part {}", own.path), None, &own.reason);
    }
    for own in settings.rotors.iter().filter(|own| !own.confirmed) {
        add(format!("rotor {}", own.name), own.confidence, &own.reason);
    }
    for own in settings.joints.iter().filter(|own| !own.confirmed) {
        add(format!("joint {}", own.name), own.confidence, &own.reason);
    }
    for own in settings.sensors.iter().filter(|own| !own.confirmed) {
        add(format!("sensor {}", own.name), own.confidence, &own.reason);
    }
    rows
}

/// For a terminal, which would split a path with a space.
fn quoted(path: &str) -> String {
    if path.contains(' ') { format!("\"{path}\"") } else { path.to_owned() }
}

pub fn render(drawn: &Drawn<'_>) -> String {
    let picture = drawn.picture;
    let mut text = String::new();
    failures(&mut text, drawn.failures);
    let (path, width, height) = (picture.path.display(), picture.width, picture.height);
    line(
        &mut text,
        &format!("Drew {path} with {width} by {height} pixels, after {} s", drawn.time),
    );
    for scale in drawn.scales {
        line(&mut text, &format!("On it, {scale}"));
    }
    line(&mut text, &format!("Drawn by {}", picture.device));
    text
}

pub fn model(info: &SessionInfo, hover_control: Option<f64>, session: &Session) -> String {
    let mut text = String::new();
    let name = if info.model.is_empty() { "A model without a name" } else { &info.model };
    line(&mut text, &format!("{name}: {}", contents(info)));
    let names = |kind: &str| {
        let mut names = Vec::new();
        for value in session.values() {
            let mut parts = value.path.split('/');
            if parts.next() == Some(kind)
                && let Some(name) = parts.next()
                && names.last() != Some(&name)
            {
                names.push(name);
            }
        }
        names.join(", ")
    };
    let mut rows = vec![
        ["mass".to_owned(), format!("{} kg", number(info.mass))],
        ["step".to_owned(), format!("{} s", number(info.timestep))],
    ];
    if let Some(control) = hover_control {
        let control = number(control);
        let text = format!("--set \"actuator/*/control={control}\" --settle-rotors");
        rows.push(["to hover".into(), text]);
    }
    for (title, kind) in [
        ("bodies", "body"),
        ("joints", "joint"),
        ("actuators", "actuator"),
        ("rotors", "rotor"),
        ("batteries", "battery"),
        ("sensors", "sensor"),
        ("shapes", "shape"),
    ] {
        rows.push([title.into(), names(kind)]);
    }
    rows.push(["keyframes".into(), info.keyframes.join(", ")]);
    rows.retain(|[_, content]| !content.is_empty());
    text += &table(rows.into_iter().map(|[title, content]| [String::new(), title, content]));
    line(
        &mut text,
        &format!(
            "\nIt has {} values. Add a word to look for some, such as `mass`, or --all.",
            session.values().len()
        ),
    );
    text
}

pub fn values(values: &[Reading], words: &[String]) -> String {
    if values.is_empty() {
        return format!("No value has all of: {}", words.join(" "));
    }
    table(values.iter().map(|Reading { info, data: content }| {
        let change = match info.change {
            When::Never => " (read only)",
            When::AtStart => " (only at the start)",
            When::Always => "",
        };
        let description = format!("{}{change}", info.description);
        [info.path.clone(), data(content), unit(info.unit).into(), description]
    }))
}

pub fn bench(report: &BenchReport) -> String {
    let BenchReport { machine, build, .. } = report;
    let mut text = String::new();
    if !report.failures.is_empty() {
        line(&mut text, "The simulation failed, so these times say nothing.");
        failures(&mut text, &report.failures);
        line(&mut text, "");
    }
    let processor = machine.processor.as_deref().unwrap_or("unknown processor");
    #[allow(clippy::cast_precision_loss, reason = "a rounded number is shown")]
    let memory = machine
        .memory
        .map_or(String::new(), |bytes| format!(", {:.0} GB", bytes as f64 / f64::from(1 << 30)));
    let load = machine.load.map_or("unknown".into(), |load| {
        format!("{load} in the last minute; far below {} is good", machine.cores)
    });
    let threads = counted(machine.cores, "thread");
    let name = if report.model.is_empty() { "without a name" } else { &report.model };
    line(&mut text, "| | |\n|---|---|");
    for (title, content) in [
        ("Machine", format!("{processor} ({}), {threads}{memory}", machine.architecture)),
        ("System", machine.system.clone()),
        ("Date", report.date.clone()),
        ("Load", load),
        ("Versions", format!("rustaerial {}, {}", build.version, build.compiler)),
        (
            "Optimisation",
            if build.is_optimized {
                build.optimization.clone()
            } else {
                format!("{}, NOT FULL: these times say nothing", build.optimization)
            },
        ),
        ("Model", format!("{name}, {}, steps of {} s", report.integrator, number(report.timestep))),
        ("Rounds", report.rounds.to_string()),
    ] {
        line(&mut text, &format!("| {title} | {content} |"));
    }
    line(
        &mut text,
        "\nTimes are in ns for each step of a copy: the time of a call divided by its steps and \
         copies.\n\n\
         | Copies | Bits | Threads | Steps per call | Median ns | Middle half | Least | Million steps/s |\n\
         |---|---|---|---|---|---|---|---|",
    );
    for result in &report.results {
        line(
            &mut text,
            &format!(
                "| {} | {} | {} | {} | {:.0} | {:.0} to {:.0} | {:.0} | {:.1} |",
                result.copies,
                report.bits,
                result.threads,
                result.steps_per_call,
                result.median,
                result.lower_quarter,
                result.upper_quarter,
                result.least,
                result.steps_per_second / 1e6,
            ),
        );
    }
    text
}

pub fn line(text: &mut String, line: &str) {
    // Writing to a text cannot fail.
    let _ = writeln!(text, "{line}");
}

/// Columns below each other. The last one can be of any length.
pub fn table<const N: usize>(rows: impl Iterator<Item = [String; N]>) -> String {
    let rows: Vec<_> = rows.collect();
    let width = |column: usize| rows.iter().map(|row| row[column].chars().count()).max();
    let widths: [usize; N] = std::array::from_fn(|column| width(column).unwrap_or(0));
    let mut text = String::new();
    for row in &rows {
        let mut cells = String::new();
        for (cell, width) in row.iter().zip(widths) {
            cells += cell;
            // Not by `{cell:width$}`, which panics above 65,535 characters.
            cells.extend(std::iter::repeat_n(' ', width - cell.chars().count() + 2));
        }
        line(&mut text, cells.trim_end());
    }
    text
}

/// `1` says that a number has no unit, which nobody has to read.
fn unit(unit: &str) -> &str {
    if unit == "1" { "" } else { unit }
}

fn data(data: &Data) -> String {
    match data {
        Data::Flag(flag) => flag.to_string(),
        Data::Integer(number) => number.to_string(),
        Data::Number(content) => number(*content),
        // What a sensor remembers can be very long.
        Data::Vector(numbers) if numbers.len() > 12 => counted(numbers.len(), "number"),
        Data::Vector(numbers) => {
            numbers.iter().map(|content| number(*content)).collect::<Vec<_>>().join(" ")
        }
        Data::Table(rows) => format!("table of {}", counted(rows.len(), "row")),
        Data::Text(text) => text.clone(),
        Data::Nothing => "none".into(),
    }
}

/// Six digits, which is enough to look at. JSON and recordings have all of them.
pub fn number(number: f64) -> String {
    number_of(number, 6)
}

pub fn number_of(number: f64, digits: usize) -> String {
    let rounded: f64 = format!("{number:.*e}", digits - 1).parse().unwrap_or(number);
    let size = rounded.abs();
    if size != 0.0 && !(1e-4..1e7).contains(&size) {
        format!("{rounded:e}")
    } else {
        // Without the sign of a zero.
        (rounded + 0.0).to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_have_six_digits() {
        for (content, text) in [
            (0.0, "0"),
            (-0.0, "0"),
            (2.943, "2.943"),
            (2.9430000000000005, "2.943"),
            (1234567.8, "1234570"),
            (-1.5e-9, "-1.5e-9"),
            (1e200, "1e200"),
            (f64::NAN, "NaN"),
            (f64::INFINITY, "inf"),
        ] {
            assert_eq!(number(content), text);
        }
    }

    #[test]
    fn columns_are_below_each_other() {
        let rows = [["a", "1", ""], ["längs", "20", "m"]].map(|row| row.map(String::from));
        assert_eq!(table(rows.into_iter()), "a      1\nlängs  20  m\n");
    }
}
