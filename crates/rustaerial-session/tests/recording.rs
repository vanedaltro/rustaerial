//! What is in the files.

mod common;

use std::fs;
use std::ops::ControlFlow;
use std::path::Path;

use common::{EVERYTHING, flying, load, number, quadrotor, set};
use parquet::file::reader::{FileReader, SerializedFileReader};
use parquet::record::Field;
use rustaerial_session::{
    Length, LoadRequest, RecordFormat, RecordRate, RecordRequest, RunEnd, Session, SessionError,
    Speed,
};
use tempfile::tempdir;

fn record(path: &Path, values: &[&str], rate: RecordRate) -> RecordRequest {
    RecordRequest {
        path: path.to_owned(),
        format: None,
        values: values.iter().map(|value| (*value).to_owned()).collect(),
        rate,
        copies: None,
        overwrite: false,
    }
}

struct Table {
    columns: Vec<String>,
    rows: Vec<Vec<f64>>,
}

/// The columns here have no quotes.
fn csv(path: &Path) -> Table {
    let text = fs::read_to_string(path).unwrap();
    assert!(text.ends_with('\n') && !text.contains('\r'));
    let mut lines = text.lines().map(|line| line.split(','));
    Table {
        columns: lines.next().unwrap().map(str::to_owned).collect(),
        rows: lines.map(|line| line.map(|number| number.parse().unwrap()).collect()).collect(),
    }
}

#[allow(clippy::cast_precision_loss)]
fn parquet(path: &Path) -> Table {
    let reader = SerializedFileReader::new(fs::File::open(path).unwrap()).unwrap();
    let schema = reader.metadata().file_metadata().schema_descr();
    let columns = schema.columns().iter().map(|column| column.name().to_owned()).collect();
    let row = |row: parquet::record::Row| {
        let numbers = row.get_column_iter().map(|(_, field)| match field {
            Field::Double(number) => *number,
            Field::Long(number) => *number as f64,
            other => panic!("{other}"),
        });
        numbers.collect()
    };
    let rows = reader.get_row_iter(None).unwrap().map(|r| row(r.unwrap())).collect();
    Table { columns, rows }
}

#[test]
fn a_recording_at_100_hz_has_a_row_every_10_ms() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("flight.csv");
    let values = ["body/chassis/position", "rotor/*/speed"];
    let mut session = load(&flying());
    session.start_recording(&record(&path, &values, RecordRate::Hertz(100.0))).unwrap();
    session.run(Length::Seconds(5.0), Speed::Fast).unwrap();
    let summary = session.finish_recording().unwrap();
    let table = csv(&path);
    let columns = [
        "time [s]",
        "copy",
        "body/chassis/position/x [m]",
        "body/chassis/position/y [m]",
        "body/chassis/position/z [m]",
        "rotor/front_left/speed [rad/s]",
        "rotor/rear_left/speed [rad/s]",
        "rotor/rear_right/speed [rad/s]",
        "rotor/front_right/speed [rad/s]",
    ];
    assert_eq!(table.columns, columns);
    assert_eq!(summary.columns, columns);
    assert_eq!((table.rows.len(), summary.rows), (501, 501));
    // The same flight without a recording, looked at after each 5 steps.
    let mut other = load(&flying());
    for (index, row) in table.rows.iter().enumerate() {
        // What a person would write is the nearest number to the true time.
        let time: f64 = format!("{}.{:02}", index / 100, index % 100).parse().unwrap();
        assert_eq!((row[0], row[1]), (time, 0.0));
        assert!((number(&other, "simulation/time", 0) - time).abs() < 1e-12);
        let height = number(&other, "body/chassis/position/z", 0);
        let speed = number(&other, "rotor/front_right/speed", 0);
        assert_eq!((row[4], row[8]), (height, speed));
        other.step(5).unwrap();
    }
}

#[test]
fn both_formats_have_the_same_content_for_any_run() {
    let folder = tempdir().unwrap();
    let request = LoadRequest {
        copies: 12,
        changes: vec![set("body/arm/velocity/y", "2", Some(3))],
        ..LoadRequest::text(EVERYTHING)
    };
    let values = ["body/tool", "joint", "actuator/*/control", "battery", "simulation/steps"];
    let rate = RecordRate::EverySteps(3);
    let mut files = Vec::new();
    for (number, name) in ["a.csv", "b.CSV", "c.parquet", "d.parquet"].iter().enumerate() {
        let path = folder.path().join(name);
        let threads = Some(if number % 2 == 0 { 1 } else { 4 });
        let mut session = load(&LoadRequest { threads, ..request.clone() });
        let request = record(&path, &values, rate);
        let request = RecordRequest { copies: Some(vec![11, 3, 3, 0]), ..request };
        session.start_recording(&request).unwrap();
        if number % 2 == 0 {
            session.step(1000).unwrap();
        } else {
            // With pauses that are not at a row.
            for steps in [1, 0, 498, 2, 499] {
                session.step(steps).unwrap();
            }
        }
        let summary = session.finish_recording().unwrap();
        // Rows 0, 3, ... 999 of three copies.
        assert_eq!(summary.rows, 334 * 3);
        files.push(path);
    }
    let bytes = |index: usize| fs::read(&files[index]).unwrap();
    assert!(bytes(0) == bytes(1) && bytes(2) == bytes(3));
    let (text, binary) = (csv(&files[0]), parquet(&files[2]));
    assert_eq!(text.columns, binary.columns);
    assert!(text.columns.contains(&"body/tool/position/x [m]".to_owned()));
    assert_eq!(text.rows, binary.rows);
    let copies: Vec<_> = text.rows[..4].iter().map(|row| (row[0], row[1])).collect();
    assert_eq!(copies, [(0.0, 0.0), (0.0, 3.0), (0.0, 11.0), (0.003, 0.0)]);
}

/// What is on the disk while the run goes on is what is left if the program is killed.
#[test]
fn the_file_can_be_read_at_any_time() {
    let folder = tempdir().unwrap();
    for name in ["a.csv", "a.parquet"] {
        let (path, copy) = (folder.path().join(name), folder.path().join("copy"));
        let read = if name == "a.csv" { csv } else { parquet };
        let mut session = load(&flying());
        session.start_recording(&record(&path, &["*"], RecordRate::EverySteps(1))).unwrap();
        assert_eq!(read(&path).rows.len(), 0);
        let mut looks = 0;
        let watch = &mut |_: &Session| {
            fs::copy(&path, &copy).unwrap();
            for (index, row) in (0_u32..).zip(read(&copy).rows) {
                assert_eq!(row[0], f64::from(index) / 500.0);
            }
            looks += 1;
            ControlFlow::Continue(())
        };
        session.run_watched(Length::Steps(3000), Speed::Fast, watch).unwrap();
        let rows = read(&path).rows.len();
        assert!(rows > 2500 && looks > 0, "{name}: {rows} rows");
        // The rest follows when the session ends, also without a word.
        drop(session);
        assert_eq!(read(&path).rows.len(), 3001);
    }
}

#[test]
fn a_failed_copy_has_rows_up_to_its_failure() {
    let folder = tempdir().unwrap();
    for name in ["a.csv", "a.parquet"] {
        let path = folder.path().join(name);
        let mut session = load(&LoadRequest { copies: 2, ..flying() });
        let values = ["body/chassis/velocity"];
        session.start_recording(&record(&path, &values, RecordRate::EverySteps(1))).unwrap();
        session.step(100).unwrap();
        session.change(&[set("body/chassis/velocity/x", "1e200", Some(1))]).unwrap();
        session.step(100).unwrap();
        session.change(&[set("body/chassis/velocity/x", "1e200", Some(0))]).unwrap();
        let summary = session.run(Length::Steps(100_000), Speed::Fast).unwrap();
        assert_eq!(summary.end, RunEnd::Failed);
        session.finish_recording().unwrap();
        let table = if name == "a.csv" { csv(&path) } else { parquet(&path) };
        for (copy, steps) in [(0.0, 200.0), (1.0, 100.0)] {
            let rows: Vec<_> = table.rows.iter().filter(|row| row[1] == copy).collect();
            let last = rows.last().unwrap();
            assert!((steps / 500.0..steps / 500.0 + 0.02).contains(&last[0]), "{last:?}");
            for (index, row) in (0_u32..).zip(&rows) {
                assert_eq!(row[0], f64::from(index) / 500.0);
            }
        }
        assert!(table.rows.iter().flatten().all(|number| number.is_finite()));
    }
}

#[test]
fn files_are_not_replaced_by_accident() {
    let folder = tempdir().unwrap();
    let model = folder.path().join("model.csv");
    fs::copy(quadrotor(), &model).unwrap();
    let before = fs::read(&model).unwrap();
    let mut session = load(&LoadRequest::file(&model));
    let mut request = record(&model, &[], RecordRate::Hertz(100.0));
    for overwrite in [false, true] {
        request.overwrite = overwrite;
        let error = session.start_recording(&request).unwrap_err();
        assert!(matches!(error, SessionError::Recording { .. }), "{error}");
        assert_eq!(fs::read(&model).unwrap(), before);
    }
    // Also not under a second name of the same file. That name gets a file of its own.
    let link = folder.path().join("link.csv");
    fs::hard_link(&model, &link).unwrap();
    session.start_recording(&RecordRequest { path: link.clone(), ..request.clone() }).unwrap();
    session.finish_recording().unwrap();
    assert_eq!(csv(&link).columns[0], "time [s]");
    assert_eq!(fs::read(&model).unwrap(), before);
    let path = folder.path().join("old.csv");
    fs::write(&path, "old".repeat(100_000)).unwrap();
    request.path.clone_from(&path);
    // A mistake in the request leaves the old file alone.
    request.values = vec!["rotor/none".into()];
    assert!(session.start_recording(&request).is_err());
    request.values.clear();
    request.overwrite = false;
    let error = session.start_recording(&request).unwrap_err().to_string();
    assert!(error.ends_with("old.csv: this file exists already, and may not be replaced"));
    assert_eq!(fs::read(&path).unwrap().len(), 300_000);
    request.overwrite = true;
    session.start_recording(&request).unwrap();
    assert!(session.start_recording(&request).is_err());
    session.finish_recording().unwrap();
    assert_eq!(csv(&path).rows.len(), 0);
    assert!(session.finish_recording().is_err());
}

#[test]
fn what_cannot_be_recorded_is_refused() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.csv");
    let mut session = load(&flying());
    let mut refused = |request: RecordRequest, expected: &str| {
        let error = session.start_recording(&request).unwrap_err().to_string();
        assert!(error.contains(expected), "{error}");
        assert!(!path.exists());
    };
    let rate = RecordRate::Hertz(100.0);
    refused(record(&path, &["rotor/front_left/spin"], rate), "no number");
    refused(record(&path, &["rotor/front_lft/speed"], rate), "did you mean");
    refused(record(&path, &[], RecordRate::Hertz(60.0)), "does not fit steps of 2 ms");
    refused(record(&folder.path().join("a.txt"), &[], rate), ".csv or .parquet");
    refused(record(&folder.path().join("no/a.csv"), &[], rate), "a.csv");
    for copies in [vec![], vec![1]] {
        let request = RecordRequest { copies: Some(copies), ..record(&path, &[], rate) };
        refused(request, "copy");
    }
}

#[test]
fn a_recording_goes_on_through_changes_but_not_through_a_reset() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("flight");
    let mut session = load(&flying());
    session.step(7).unwrap();
    let values = ["air/wind/x", "simulation/copy"];
    let request = record(&path, &values, RecordRate::Hertz(50.0));
    session.start_recording(&RecordRequest { format: Some(RecordFormat::Csv), ..request }).unwrap();
    assert!(session.is_recording());
    session.step(10).unwrap();
    session.change(&[set("air/wind/x", "3", None)]).unwrap();
    session.step(10).unwrap();
    assert!(session.reset().is_err());
    session.finish_recording().unwrap();
    // The rows begin where the recording did, and show what was true at their time.
    assert_eq!(
        csv(&path).rows,
        [[0.014, 0.0, 0.0, 0.0], [0.034, 0.0, 0.0, 0.0], [0.054, 0.0, 3.0, 0.0]]
    );
    session.reset().unwrap();
}

#[test]
fn a_recording_keeps_the_start_and_the_units_that_it_has() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.csv");
    let mut session = load(&LoadRequest::text(EVERYTHING));
    let values = ["body/arm/position/z", "actuator/exact/control"];
    session.start_recording(&record(&path, &values, RecordRate::EverySteps(1))).unwrap();
    // There is no row yet, so the start can still change.
    session.change(&[set("body/arm/position/z", "2", None)]).unwrap();
    session.step(0).unwrap();
    let error = session.change(&[set("body/arm/position/z", "50", None)]).unwrap_err();
    assert!(error.to_string().contains("finish it before"), "{error}");
    session.step(1).unwrap();
    // A servo has an angle as its control value, and a motor a torque.
    let servo = ["gain", "bias"].map(|name| format!("actuator/exact/{name}"));
    let servo = [set(&servo[0], "7 0 0", None), set(&servo[1], "0 -7 0", None)];
    let error = session.change(&servo).unwrap_err().to_string();
    assert!(error.starts_with("actuator/exact/control: its unit"), "{error}");
    // Other parameters are no problem.
    session.change(&[set("body/arm/mass", "1.3", None)]).unwrap();
    session.step(1).unwrap();
    let summary = session.finish_recording().unwrap();
    assert_eq!(summary.columns[3], "actuator/exact/control [N*m]");
    let table = csv(&path);
    assert_eq!((table.rows.len(), table.rows[0][2]), (3, 2.0));
    session.change(&servo).unwrap();
    let unit = |session: &Session| session.search("actuator/exact/control")[0].unit;
    assert_eq!(unit(&session), "rad");
}

/// A failed first step leaves the session at the start.
#[test]
fn a_flight_that_failed_at_once_is_not_repaired_within_a_recording() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.csv");
    let too_fast = set("body/chassis/velocity/x", "1e200", None);
    let mut session = load(&LoadRequest { changes: vec![too_fast], ..flying() });
    session.start_recording(&record(&path, &[], RecordRate::EverySteps(1))).unwrap();
    let summary = session.step(1000).unwrap();
    assert_eq!((summary.end, summary.steps), (RunEnd::Failed, 0));
    let repair = [set("body/chassis/velocity/x", "0", None)];
    assert!(session.change(&repair).is_err());
    session.finish_recording().unwrap();
    session.change(&repair).unwrap();
    assert_eq!(session.step(5).unwrap().steps, 5);
}

#[test]
fn a_recording_from_a_later_start_has_exact_times() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.csv");
    let changes = vec![set("simulation/time", "0.1", None)];
    let mut session = load(&LoadRequest { changes, ..LoadRequest::file(quadrotor()) });
    let values = ["simulation/steps"];
    session.start_recording(&record(&path, &values, RecordRate::Hertz(50.0))).unwrap();
    session.run(Length::Seconds(0.2), Speed::Fast).unwrap();
    session.finish_recording().unwrap();
    let times: Vec<f64> = csv(&path).rows.iter().map(|row| row[0]).collect();
    assert_eq!(times, [0.1, 0.12, 0.14, 0.16, 0.18, 0.2, 0.22, 0.24, 0.26, 0.28, 0.3]);
}

/// The standard selection fits every model.
#[test]
fn without_a_choice_the_motion_is_recorded() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.csv");
    let mut session = load(&flying());
    session.start_recording(&record(&path, &[], RecordRate::Hertz(100.0))).unwrap();
    let columns = session.finish_recording().unwrap().columns;
    // Time, copy, 13 of the body, 4 controls, 4 speeds, 3 of the battery and 7 of sensors.
    assert_eq!(columns.len(), 2 + 13 + 4 + 4 + 3 + 7);
    let fixed = "<mujoco><worldbody><body/></worldbody></mujoco>";
    let mut session = load(&LoadRequest::text(fixed));
    let request = record(&folder.path().join("b.csv"), &[], RecordRate::Hertz(100.0));
    session.start_recording(&request).unwrap();
}
