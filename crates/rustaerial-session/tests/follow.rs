//! A session that shows what another one does.

use rustaerial::model::Quantity;
use rustaerial_session::{Change, Elsewhere, LoadRequest, Session};

fn example() -> Session {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
    let changes = vec![Change::new("actuator/*/control", 3.2)];
    Session::load(&LoadRequest { changes, ..LoadRequest::file(path) }).unwrap()
}

fn moment(session: &Session, episode: u64) -> Elsewhere {
    let copy = session.states().copy(0).unwrap();
    let numbers = Quantity::ALL
        .into_iter()
        .filter(|quantity| !matches!(quantity, Quantity::Time | Quantity::TimeCarry))
        .map(|quantity| (quantity, copy.quantity(quantity).iter().collect()));
    Elsewhere { episode, steps: session.info().steps, numbers: numbers.collect() }
}

#[test]
fn everything_is_as_in_the_other_one() {
    let (mut other, mut ours) = (example(), example());
    let history = ours.keep_history(1 << 24);
    let inlet = ours.follow();
    for _ in 0..5 {
        other.step(30).unwrap();
        inlet.put(moment(&other, 1));
        ours.step(1).unwrap();
        // Nothing new comes, so nothing happens.
        ours.step(100).unwrap();
        assert_eq!(ours.time(), other.time());
        // What rounding took from the time there is of no use here.
        let all = |session: &Session| {
            let mut all = session.read_all("*", 0).unwrap();
            all.retain(|reading| reading.info.path != "simulation/time_rounding");
            all
        };
        assert_eq!(all(&ours), all(&other));
    }
    let times = |history: &rustaerial_session::History| {
        let mut moments = Vec::new();
        history.update(&mut moments, &mut 0);
        moments.iter().map(|moment| moment.time()).collect::<Vec<_>>()
    };
    assert_eq!(times(&history), [0.06, 0.12, 0.18, 0.24, 0.3]);
    // Another episode begins, also if it is further than the last one was.
    other.step(30).unwrap();
    inlet.put(moment(&other, 2));
    ours.step(1).unwrap();
    assert_eq!(times(&history), [0.36]);
    other.reset().unwrap();
    inlet.put(moment(&other, 2));
    ours.step(1).unwrap();
    assert_eq!(times(&history), [0.0]);
}

#[test]
fn what_does_not_fit_is_refused_and_changes_nothing() {
    let (mut other, mut ours) = (example(), example());
    ours.change(&[Change::new("simulation/timestep", 0.001)]).unwrap();
    let inlet = ours.follow();
    other.step(10).unwrap();
    let before = ours.read_all("*", 0).unwrap();
    let refused = |ours: &mut Session, change: &dyn Fn(&mut Elsewhere)| {
        let mut wrong = moment(&other, 1);
        change(&mut wrong);
        inlet.put(wrong);
        let error = ours.step(1).unwrap_err().to_string();
        assert_eq!(ours.read_all("*", 0).unwrap(), before);
        error
    };
    let error = refused(&mut ours, &|wrong| wrong.numbers[1].1.truncate(3));
    assert!(error.contains("another model") && error.contains("Velocities"), "{error}");
    let error = refused(&mut ours, &|wrong| wrong.numbers[0].1[2] = f64::NAN);
    assert!(error.contains("Positions") && error.contains("not finite"), "{error}");
    // Without sensors: the delays are missing in what differs from the model.
    let mut less = moment(&other, 1);
    let sensors = other.model().sensors().len();
    let is_of_sensors = |quantity: Quantity| format!("{quantity:?}").starts_with("Sensor");
    for (_, numbers) in less.numbers.iter_mut().filter(|(what, _)| is_of_sensors(*what)) {
        numbers.clear();
    }
    for (_, numbers) in less.numbers.iter_mut().filter(|(what, _)| *what == Quantity::Variation) {
        numbers.truncate(numbers.len() - sensors);
    }
    inlet.put(less);
    ours.step(1).unwrap();
    // The steps there are shorter.
    assert_eq!((ours.time(), other.time()), (0.01, 0.02));
    let path = "body/chassis/position/z";
    assert_eq!(ours.read(path, 0).unwrap(), other.read(path, 0).unwrap());

    let error = ours.change(&[Change::new(path, 3.0)]).unwrap_err().to_string();
    assert!(error.contains("only be watched"), "{error}");
    assert!(ours.reset().is_err());
}
