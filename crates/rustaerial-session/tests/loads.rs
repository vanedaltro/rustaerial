//! What acts at a moment.

mod common;

use common::{flying, load, number, quadrotor, set};
use rustaerial::math::{Quat, Vec3};
use rustaerial_session::{
    Change, LoadRequest, Loads, Reader, RecordRate, RecordRequest, ReplayRequest, Session, Vehicle,
};

const GRAVITY: f64 = 9.81;

fn look(session: &Session) -> (Loads, Vec<Vehicle>) {
    let moment = session.moment();
    let mut reader = Reader::new(&moment).unwrap();
    (reader.loads(&moment).unwrap(), reader.vehicles(&moment).unwrap())
}

fn near(a: Vec3<f64>, b: Vec3<f64>, most: f64) -> bool {
    (a - b).norm() <= most
}

/// The scenario of the desktop app: four equal forces at the rotors of a drone that hovers.
#[test]
fn the_rotors_of_a_hovering_drone_carry_a_quarter_of_its_weight_each() {
    let mut session = load(&LoadRequest {
        changes: vec![Change::new("actuator/*/control", 1.2 * GRAVITY / 4.0)],
        settle_rotors: true,
        ..LoadRequest::file(quadrotor())
    });
    session.step(500).unwrap();
    let (loads, vehicles) = look(&session);
    let [vehicle] = vehicles[..] else { panic!("{vehicles:?}") };
    assert_eq!((vehicle.body, vehicle.mass), (1, 1.2));
    let height = number(&session, "body/chassis/position/z", 0);
    assert!(near(vehicle.center, Vec3::new(0.0, 0.0, height), 1e-9));
    let places = [(0.15, 0.15), (-0.15, 0.15), (-0.15, -0.15), (0.15, -0.15)];
    assert_eq!(loads.rotors.len(), 4);
    for ((rotor, (x, y)), spin) in loads.rotors.iter().zip(places).zip([-1.0, 1.0, -1.0, 1.0]) {
        assert!(near(rotor.position, Vec3::new(x, y, height + 0.02), 1e-6), "{rotor:?}");
        assert!(near(rotor.force, Vec3::new(0.0, 0.0, 1.2 * GRAVITY / 4.0), 1e-3), "{rotor:?}");
        // The body turns the other way than the rotor.
        assert!(rotor.speed * spin > 100.0 && rotor.torque.z * spin < -0.01, "{rotor:?}");
        assert_eq!((rotor.body, rotor.diameter), (1, 0.24));
        assert!(near(rotor.axis, Vec3::new(0.0, 0.0, 1.0), 1e-9));
        assert!(near(rotor.side, Vec3::new(1.0, 0.0, 0.0), 1e-9));
    }
    assert!(loads.contacts.is_empty() && loads.winds == [Vec3::ZERO]);
}

/// Everything together moves and turns the drone as Newton and Euler say. The acceleration is
/// measured from where it is after one and two short steps, which knows nothing of forces.
#[test]
fn all_loads_together_explain_the_motion() {
    let mut session = load(&flying());
    let step = 1e-4;
    let changes = [
        set("air/wind", "3 -2 1", None),
        set("body/chassis/center_of_mass", "0.01 -0.02 0.03", None),
        set("body/chassis/applied_force", "0.2 0.1 -0.3", None),
        set("body/chassis/applied_torque", "0.01 0.02 -0.01", None),
        Change::new("rotor/rear_left/effectiveness", 0.8),
        Change::new("simulation/timestep", step),
    ];
    session.change(&changes).unwrap();
    session.step(3000).unwrap();
    let (loads, vehicles) = look(&session);
    assert_eq!((&loads.winds[..], loads.has_local_wind), (&[Vec3::new(3.0, -2.0, 1.0)][..], false));
    assert!(loads.rotors.iter().all(|rotor| rotor.wind == loads.winds[0]));
    assert_eq!((loads.rotors.len(), loads.others.len(), loads.contacts.len()), (4, 1, 0));
    let (vehicle, other) = (vehicles[0], loads.others[0]);
    assert!(near(vehicle.center, other.position, 1e-12));
    let (mut force, mut torque) = (other.force, other.torque);
    for rotor in &loads.rotors {
        force += rotor.force;
        torque += rotor.torque + (rotor.position - vehicle.center).cross(rotor.force);
    }

    // The angular momentum about the centre, with the moments of inertia of the file. That of
    // the rotors is in their torques.
    let momentum = |session: &Session| {
        let numbers = |path: &str| session.read(path, 0).unwrap().numbers().unwrap();
        let [w, x, y, z] = numbers("body/chassis/attitude")[..] else { panic!() };
        let [p, q, r] = numbers("body/chassis/angular_velocity")[..] else { panic!() };
        Quat::new(w, x, y, z).to_matrix() * Vec3::new(0.01 * p, 0.01 * q, 0.02 * r)
    };
    let center = |session: &Session| look(session).1[0].center;
    let (place, turning) = (center(&session), momentum(&session));
    session.step(1).unwrap();
    let (next, turned) = (center(&session), momentum(&session));
    session.step(1).unwrap();
    let acceleration = (center(&session) - next * 2.0 + place) * (1.0 / (step * step));
    let weight = Vec3::new(0.0, 0.0, -GRAVITY * vehicle.mass);
    let expected = (force + weight) * (1.0 / vehicle.mass);
    assert!(near(acceleration, expected, 5e-3), "{acceleration:?} {expected:?}");
    let change = (turned - turning) * (1.0 / step);
    assert!(near(change, torque, 1e-3), "{change:?} {torque:?}");
    assert!(expected.norm() > 0.3 && torque.norm() > 0.05, "{expected:?} {torque:?}");
}

/// A thing at rest, and what a motor without a rotor does.
#[test]
fn contacts_carry_a_thing_that_lies_and_motors_push() {
    let model = "<mujoco><worldbody><geom type='plane' size='5 5 .1'/>
        <body pos='0 0 .1'><freejoint/><geom type='box' size='.2 .2 .1' mass='2'/>
          <site name='s' pos='.1 0 0'/></body>
        <body pos='3 0 4'><geom size='.1' mass='5'/>
          <body><joint axis='0 1 0'/><geom size='.05' pos='1 0 0' mass='1'/>
            <body pos='1 0 0'><joint axis='0 1 0'/><geom size='.05' pos='1 0 0' mass='1'/></body>
          </body></body></worldbody>
        <actuator><motor name='m' site='s' gear='0 0 1 0 0 0'/></actuator></mujoco>";
    let mut session = load(&LoadRequest::text(model));
    session.change(&[Change::new("actuator/m/control", 4.0)]).unwrap();
    session.step(2000).unwrap();
    let (loads, vehicles) = look(&session);
    let sum = loads.contacts.iter().fold(Vec3::ZERO, |sum, contact| sum + contact.force);
    assert_eq!(loads.contacts.len(), 4);
    assert!(near(sum, Vec3::new(0.0, 0.0, 2.0 * GRAVITY - 4.0), 1e-3), "{sum:?}");
    assert!(loads.contacts.iter().all(|contact| contact.bodies == [0, 1]));
    let [push] = loads.others[..] else { panic!("{:?}", loads.others) };
    assert!(push.body == 1 && near(push.force, Vec3::new(0.0, 0.0, 4.0), 1e-3), "{push:?}");
    assert!(near(push.torque, Vec3::new(0.0, -0.4, 0.0), 1e-3), "{push:?}");
    // The arm begins behind its base, which cannot move.
    let bodies: Vec<_> = vehicles.iter().map(|vehicle| (vehicle.body, vehicle.mass)).collect();
    assert_eq!(bodies, [(1, 2.0), (3, 2.0)]);
}

#[test]
fn a_recording_has_places_but_no_forces() {
    let folder = tempfile::tempdir().unwrap();
    let path = folder.path().join("flight.csv");
    let mut session = load(&flying());
    session
        .start_recording(&RecordRequest {
            path: path.clone(),
            format: None,
            values: Vec::new(),
            rate: RecordRate::EverySteps(10),
            copies: None,
            overwrite: false,
        })
        .unwrap();
    session.step(100).unwrap();
    session.finish_recording().unwrap();
    let request = ReplayRequest { path, format: None, copy: None, memory: 1 << 20 };
    let last = session.read_recording(&request).unwrap().history.last().unwrap();
    let mut reader = Reader::new(&last).unwrap();
    let center = reader.vehicles(&last).unwrap()[0].center;
    assert!(near(center, look(&session).1[0].center, 1e-9));
    let problem = reader.loads(&last).unwrap_err().to_string();
    assert!(problem.contains("recording"), "{problem}");
}
