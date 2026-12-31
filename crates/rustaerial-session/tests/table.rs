//! Rows that stay in memory are those of a file.

mod common;

use std::fs;

use common::{flying, load, set};
use rustaerial_session::{
    Disk, Length, LoadRequest, RecordRate, RecordRequest, Session, SessionError, Speed,
    TableRequest,
};
use tempfile::tempdir;

fn request(values: &[&str], length: Length) -> TableRequest {
    let values = values.iter().map(|value| (*value).to_owned()).collect();
    TableRequest { values, rate: None, length, memory: 1 << 24 }
}

#[test]
fn a_saved_table_is_the_file_of_a_recording() {
    let folder = tempdir().unwrap();
    let file = |name: &str| folder.path().join(name);
    // One copy fails, and has fewer rows.
    let changes = [flying().changes, vec![set("body/*/velocity/x", "1e200", Some(1))]].concat();
    let start = LoadRequest { copies: 3, changes, ..flying() };
    let length = Length::Seconds(6.0);
    for ending in ["csv", "parquet"] {
        let mut session = load(&start);
        let [recorded, saved] = ["recorded", "saved"].map(|name| file(name).with_extension(ending));
        session
            .start_recording(&RecordRequest {
                path: recorded.clone(),
                format: None,
                values: Vec::new(),
                rate: RecordRate::usual(session.info().timestep),
                copies: None,
                overwrite: false,
            })
            .unwrap();
        let direct = session.run(length, Speed::Fast).unwrap();
        assert_eq!(direct.failures.len(), 1);
        let direct = session.finish_recording().unwrap();

        let mut session = load(&start);
        session.start_table(&request(&[], length)).unwrap();
        assert!(session.finish_recording().is_err(), "it is no file");
        session.run(length, Speed::Fast).unwrap();
        let table = session.finish_table().unwrap();
        let summary = table.save_with(&saved, false, &Disk).unwrap();
        assert_eq!((summary.rows, &summary.columns), (direct.rows, &direct.columns));
        assert!(fs::read(&recorded).unwrap() == fs::read(&saved).unwrap(), "{ending}");
        let again = table.save_with(&saved, false, &Disk).unwrap_err().to_string();
        assert!(again.contains("exists already"), "{again}");
    }
}

#[test]
fn a_table_has_a_limit() {
    let mut session = load(&flying());
    let steps = |request: &TableRequest, session: &mut Session| {
        session.start_table(request).unwrap();
        session.run(request.length, Speed::Fast).unwrap();
        session.finish_table().unwrap()
    };
    // 101 rows with 3 numbers.
    let one = request(&["body/chassis/position/z"], Length::Seconds(1.0));
    let table = steps(&TableRequest { memory: 101 * 24, ..one.clone() }, &mut session);
    assert_eq!((table.every_steps(), table.rows().len()), (5, 101));
    // Without a rate, there are fewer rows if there is less room.
    session.reset().unwrap();
    let all = steps(&one, &mut session);
    for (memory, every, apart) in [(100, 10, 2), (51, 10, 2), (50, 20, 4), (2, 320, 64)] {
        session.reset().unwrap();
        let table = steps(&TableRequest { memory: memory * 24, ..one.clone() }, &mut session);
        assert_eq!(table.every_steps(), every, "{memory}");
        assert!(table.rows().eq(all.rows().step_by(apart)), "{memory}");
        assert!(table.is_thinned() && !all.is_thinned());
    }
    let too_little = TableRequest { memory: 47, ..one.clone() };
    assert!(session.start_table(&too_little).is_err());
    // A rate that was asked for counts.
    let rate = Some(RecordRate::Hertz(100.0));
    let refused = TableRequest { memory: 101 * 24 - 1, rate, ..one.clone() };
    let error = session.start_table(&refused).unwrap_err().to_string();
    assert!(error.contains("101 rows of 3 numbers for each of 1 copies need 3 kB"), "{error}");
    let endless = TableRequest { length: Length::Steps(u64::MAX), rate, ..one.clone() };
    assert!(session.start_table(&endless).is_err());
    // A longer run than was said does not need more memory.
    session.start_table(&one).unwrap();
    session.run(Length::Seconds(2.0), Speed::Fast).unwrap();
    assert_eq!(session.finish_table().unwrap().rows().len(), 101);
    assert!(session.finish_table().is_err());
}

/// So a request can be checked before the session leaves its place.
#[test]
fn a_reset_is_possible_until_there_are_rows() {
    let mut session = load(&flying());
    let one = request(&["body/chassis/position/z"], Length::Steps(20));
    session.step(33).unwrap();
    session.start_table(&one).unwrap();
    session.reset().unwrap();
    session.run(one.length, Speed::Fast).unwrap();
    assert!(session.reset().is_err());
    let table = session.finish_table().unwrap();
    let mut other = load(&flying());
    other.start_table(&one).unwrap();
    other.run(one.length, Speed::Fast).unwrap();
    assert!(table.rows().eq(other.finish_table().unwrap().rows()));
}

#[test]
fn columns_are_chosen_like_values() {
    let mut session = load(&flying());
    let length = Length::Steps(1);
    session.start_table(&request(&["body/chassis/position", "rotor/*/speed"], length)).unwrap();
    session.run(length, Speed::Fast).unwrap();
    let table = session.finish_table().unwrap();
    assert_eq!(table.choose("body").unwrap(), [2, 3, 4]);
    assert_eq!(table.choose("body/*/position/z").unwrap(), [4]);
    assert_eq!(
        (&*table.columns()[4].path, table.columns()[4].unit),
        ("body/chassis/position/z", "m")
    );
    let error = table.choose("rotor/front_left/sped").unwrap_err();
    let SessionError::UnknownValue { suggestion, .. } = error else { panic!("{error}") };
    assert_eq!(suggestion.as_deref(), Some("rotor/front_left/speed"));
}
