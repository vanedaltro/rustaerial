//! Recordings that are read again.

mod common;

use std::fs;
use std::path::{Path, PathBuf};

use common::{flying, load, quadrotor};
use rustaerial_session::{
    Length, LoadRequest, Reader, RecordRate, RecordRequest, Replay, ReplayRequest, Session, Speed,
};
use tempfile::tempdir;

fn record(path: &Path, request: &LoadRequest, values: &[&str]) -> Session {
    let mut session = load(request);
    let record = RecordRequest {
        path: path.to_owned(),
        format: None,
        values: values.iter().map(|value| (*value).to_owned()).collect(),
        rate: RecordRate::EverySteps(5),
        copies: None,
        overwrite: true,
    };
    session.start_recording(&record).unwrap();
    session.run(Length::Seconds(10.0), Speed::Fast).unwrap();
    session.finish_recording().unwrap();
    session
}

fn request(path: impl Into<PathBuf>) -> ReplayRequest {
    ReplayRequest { path: path.into(), format: None, copy: None, memory: 1 << 26 }
}

fn problem(session: &Session, path: &Path) -> String {
    session.read_recording(&request(path)).unwrap_err().to_string()
}

#[test]
fn a_recording_shows_what_the_run_showed() {
    let folder = tempdir().unwrap();
    for name in ["flight.csv", "flight.parquet"] {
        let path = folder.path().join(name);
        record(&path, &flying(), &[]);
        let Replay { history, copy, rows, warnings } =
            load(&LoadRequest::file(quadrotor())).read_recording(&request(&path)).unwrap();
        assert_eq!((copy, rows, history.len(), &warnings[..]), (0, 1001, 1001, &[][..]));
        let mut live = load(&flying());
        let mut moments = Vec::new();
        history.update(&mut moments, &mut 0);
        let mut reader = Reader::new(&moments[0]).unwrap();
        for moment in &moments {
            assert_eq!(moment.time(), live.time());
            for path in ["body/chassis/position", "rotor/front_left/speed", "sensor/gyro/value/x"] {
                assert_eq!(reader.read(moment, path).unwrap(), live.read(path, 0).unwrap());
            }
            // For drawing.
            let now = reader.body(moment, 1).unwrap();
            let mut there = Reader::new(&live.moment()).unwrap();
            assert_eq!(now, there.body(&live.moment(), 1).unwrap());
            live.step(5).unwrap();
        }
        // What the file does not have is not made up.
        let last = moments.last().unwrap();
        assert!(last.is_recorded());
        let error = reader.read(last, "body/chassis/mass").unwrap_err().to_string();
        assert_eq!(error, "body/chassis/mass: it is not in the recording");
        assert!(last.values().all(|value| value.path != "body/chassis/mass"));
        assert!(last.values().any(|value| value.path == "battery/pack/voltage"));
    }
}

#[test]
fn a_long_recording_is_read_more_coarsely() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("flight.csv");
    record(&path, &flying(), &[]);
    let request = ReplayRequest { memory: 300_000, ..request(&path) };
    let replay = load(&LoadRequest::file(quadrotor())).read_recording(&request).unwrap();
    let mut moments = Vec::new();
    replay.history.update(&mut moments, &mut 0);
    assert_eq!(replay.rows, 1001);
    assert!((64..500).contains(&moments.len()), "{}", moments.len());
    assert_eq!((moments[0].time(), moments.last().unwrap().time()), (0.0, 10.0));
    let step = 1 << replay.history.thinned();
    assert!(moments.windows(2).all(|pair| pair[1].steps() - pair[0].steps() <= step));
}

#[test]
fn copies_are_chosen_and_missing_values_are_said() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("flight.csv");
    let two = LoadRequest { copies: 2, ..flying() };
    record(&path, &two, &["rotor/*/speed"]);
    let session = load(&LoadRequest::file(quadrotor()));
    let second = session.read_recording(&ReplayRequest { copy: Some(1), ..request(&path) });
    let second = second.unwrap();
    assert_eq!((second.copy, second.rows), (1, 1001));
    assert_eq!(
        second.warnings,
        ["the recording does not say where 'chassis' is, so it is shown as at the start"]
    );
    let error = session.read_recording(&ReplayRequest { copy: Some(7), ..request(&path) });
    let error = error.unwrap_err().to_string();
    assert!(error.contains("does not have this copy, only 0, 1"), "{error}");
}

#[test]
fn a_broken_recording_says_what_is_wrong() {
    let folder = tempdir().unwrap();
    let session = load(&LoadRequest::file(quadrotor()));
    let write = |name: &str, text: &[u8]| {
        let path = folder.path().join(name);
        fs::write(&path, text).unwrap();
        path
    };
    let height = "time [s],copy,body/chassis/position/z [m]";
    for (text, expected) in [
        ("", "the first columns must be"),
        ("a,b\n1,2\n", "the first columns must be"),
        ("time [s],copy\n", "it has no values"),
        (height, "it has no rows"),
        ("time [s],copy,body/arm/mass [kg]\n0,0,1\n", "of another model"),
        (&format!("{height}\n0,0,1\n0.1,0,high\n"), "line 3: 'high' is no number"),
        (&format!("{height}\n0,0\n"), "line 2: it has 2 numbers, not 3"),
        (&format!("{height}\n0.1,0,1\n0.1,0,1\n"), "line 3: the time 0.1 s does not come after"),
        (&format!("{height}\n0,-1,1\n"), "line 2: -1 is no number of a copy"),
    ] {
        let problem = problem(&session, &write("a.csv", text.as_bytes()));
        assert!(problem.contains(expected) && problem.contains("a.csv"), "{text}: {problem}");
    }
    assert!(problem(&session, &write("a.csv", &[0xff, 0xfe, 0, 1])).contains("a.csv"));
    assert!(problem(&session, &write("a.parquet", b"PAR1 nothing")).contains("damaged"));
    assert!(problem(&session, &folder.path().join("none.csv")).contains("none.csv"));
    assert!(problem(&session, &write("a.txt", b"")).contains(".csv or .parquet"));
    // The writing program was killed.
    let path = write("a.csv", format!("{height}\n0,0,1\n0.1,0,2\n0.2,0").as_bytes());
    let replay = session.read_recording(&request(&path)).unwrap();
    assert_eq!((replay.rows, replay.warnings.len()), (2, 2));
}

/// A damaged file is an error or gives other numbers, but never a panic.
#[test]
fn damaged_parquet_files_do_no_harm() {
    let folder = tempdir().unwrap();
    let path = folder.path().join("flight.parquet");
    record(&path, &flying(), &["body/chassis/position"]);
    let whole = fs::read(&path).unwrap();
    let session = load(&LoadRequest::file(quadrotor()));
    let damaged = folder.path().join("damaged.parquet");
    let mut seed = 1_u64;
    let mut random = move |most: usize| {
        // SplitMix64, by S. Vigna.
        seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mixed = (seed ^ (seed >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        usize::try_from((mixed ^ (mixed >> 27)) % most as u64).unwrap()
    };
    for round in 0..300 {
        let mut bytes = whole.clone();
        if round % 3 == 0 {
            bytes.truncate(random(whole.len()));
        } else {
            // Mostly at the end, where the list of parts is.
            let from = if round % 3 == 1 { 0 } else { whole.len().saturating_sub(2000) };
            for _ in 0..4 {
                let at = from + random(whole.len() - from);
                bytes[at] = u8::try_from(random(256)).unwrap();
            }
        }
        fs::write(&damaged, bytes).unwrap();
        let _ = session.read_recording(&request(&damaged));
    }
}
