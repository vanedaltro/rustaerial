//! The aerodynamics of JSBSim on bodies of a MuJoCo model.

use rustaerial_session::{Change, Data, LoadRequest, Session};

const DRONE: &str = include_str!("../../../examples/quadrotor.xml");

/// Lift from a table over the angle of attack, 0.1 m ahead of the centre of mass and 0.05 m to
/// the left.
const WING: &str = r#"
  <aerodynamics name="wing" body="chassis">
    <metrics>
      <wingarea unit="M2">0.3</wingarea>
      <location name="AERORP" unit="M"><x>0.1</x><y>0.05</y><z>0</z></location>
    </metrics>
    <axis name="LIFT">
      <function name="wing/lift">
        <product>
          <p>dynamic_pressure</p>
          <p>metrics/wing-area</p>
          <table>
            <independentVar>angle_of_attack</independentVar>
            <tableData>
              -0.2  -0.9
               0.0   0.1
               0.2   1.1
            </tableData>
          </table>
        </product>
      </function>
    </axis>
  </aerodynamics>"#;

fn load(text: &str, changes: Vec<Change>) -> Session {
    let request = LoadRequest { changes, ..LoadRequest::text(text) };
    let session = Session::load(&request).unwrap();
    assert!(session.warnings().is_empty(), "{:?}", session.warnings());
    session
}

fn number(session: &Session, path: &str) -> f64 {
    match session.read(path, 0) {
        Ok(Data::Number(number)) => number,
        other => panic!("{path}: {other:?}"),
    }
}

fn three(session: &Session, path: &str) -> [f64; 3] {
    ["x", "y", "z"].map(|axis| number(session, &format!("{path}/{axis}")))
}

fn assert_near(a: [f64; 3], b: [f64; 3], tolerance: f64) {
    let is_near = a.iter().zip(b).all(|(a, b)| (a - b).abs() <= tolerance);
    assert!(is_near, "{a:?} and {b:?}");
}

#[test]
fn the_lift_of_a_winged_drone_acts_at_its_reference_point() {
    let winged = DRONE.replace("</aerial>", &format!("{WING}</aerial>"));
    // It climbs a little, so the air comes from above, at -0.1 rad.
    let changes = || {
        vec![
            Change::new("body/chassis/velocity/x", 15.0),
            Change::new("body/chassis/velocity/z", 15.0 * 0.1_f64.tan()),
            Change::new("body/chassis/position/z", 50.0),
        ]
    };
    let [mut plain, mut drone] = [DRONE, &winged].map(|text| load(text, changes()));
    assert!((number(&drone, "aircraft/wing/angle_of_attack") + 0.1).abs() < 1e-12);
    // The table has -0.4 there.
    let lift = -0.4 * 0.3 * number(&drone, "aircraft/wing/dynamic_pressure");
    assert!((number(&drone, "aircraft/wing/lift") - lift).abs() < 1e-9 * lift.abs());
    // Lift is at a right angle to the path, which points up by 0.1 rad.
    let force = [-lift * 0.1_f64.sin(), 0.0, lift * 0.1_f64.cos()];
    assert_near(three(&drone, "aircraft/wing/aero_force"), force, 1e-9);
    let torque = [0.05 * force[2], -0.1 * force[2], -0.05 * force[0]];
    assert_near(three(&drone, "aircraft/wing/aero_torque"), torque, 1e-9);

    // The body feels that, besides what the plain drone does.
    for session in [&mut plain, &mut drone] {
        session.change(&[Change::new("simulation/timestep", 1e-7)]).unwrap();
        session.step(1).unwrap();
    }
    let change = |path: &str, per_second: f64| {
        let (one, other) = (three(&plain, path), three(&drone, path));
        std::array::from_fn(|axis| (other[axis] - one[axis]) * per_second)
    };
    assert_near(change("body/chassis/velocity", 1e7), force.map(|f| f / 1.2), 1e-4);
    let turning = [torque[0] / 0.01, torque[1] / 0.01, torque[2] / 0.02];
    assert_near(change("body/chassis/angular_velocity", 1e7), turning, 1e-4 * 50.0);
}

/// Functions can use how fast a body accelerates, and that of a part that hangs on others has
/// no joint of its own that would say it. So this compares with how velocities change.
#[test]
fn a_part_of_an_arm_knows_how_it_accelerates() {
    let model = |base: &str, free: &str| {
        format!(
            r#"<mujoco><option timestep="1e-5" gravity="0 0 -9.81"/><worldbody>
            <body name="base" pos="0 0 100" quat="0.9 0.1 0.3 -0.2">{base}
            <inertial pos="0.05 0.02 -0.03" mass="2" diaginertia="0.1 0.2 0.15"/>
            <body name="upper" pos="0.2 0.1 0">{free}
              <joint name="a" type="slide" axis="0.2 1 0.3" pos="0.1 0 0"/>
              <joint name="b" axis="0.3 0.1 1" pos="0 0.1 0.05"/>
              <joint name="c" axis="1 0.2 0.1" pos="0.05 0 0.1"/>
              <inertial pos="0.1 0 0.02" mass="0.7" diaginertia="0.02 0.03 0.04"/>
              <body name="middle" pos="0 0 0.3"><inertial pos="0 0 0.1" mass="0.2"
                diaginertia="0.01 0.01 0.01"/>
              <body name="tip" pos="0.3 0 0.1" quat="0.8 0 0.5 0.1">
                <joint name="d" type="ball" pos="0.02 0.03 0.01"/>
                <inertial pos="0.1 0.05 0" mass="0.4" diaginertia="0.01 0.02 0.02"/>
              </body></body>
            </body></body></worldbody>
            <aerial version="1"><aerodynamics name="tip" body="tip">
              <axis name="LIFT"><function name="lift"><product>
                <p>dynamic_pressure</p><p>angle_of_attack</p><v>0.01</v>
              </product></function></axis>
            </aerodynamics></aerial></mujoco>"#
        )
    };
    let mut changes = vec![
        Change::new("joint/a/velocity", 1.5),
        Change::new("joint/b/position", 0.7),
        Change::new("joint/b/velocity", -3.0),
        Change::new("joint/c/position", -0.4),
        Change::new("joint/c/velocity", 2.0),
        Change::new("joint/d/velocity/x", 1.0),
        Change::new("joint/d/velocity/y", -2.5),
        Change::new("joint/d/velocity/z", 4.0),
    ];
    let mut fixed = load(&model("", ""), changes.clone());
    for (axis, (speed, turn)) in ["x", "y", "z"].iter().zip([(9.0, 1.0), (-4.0, 2.0), (3.0, -3.0)])
    {
        changes.push(Change::new(format!("body/base/velocity/{axis}"), speed));
        changes.push(Change::new(format!("body/base/angular_velocity/{axis}"), turn));
    }
    let mut free = load(&model("<freejoint/>", ""), changes);
    for session in [&mut fixed, &mut free] {
        let read = |session: &Session| {
            ["velocity", "angular_velocity", "velocity_rate", "angular_acceleration"]
                .map(|name| three(session, &format!("aircraft/tip/{name}")))
        };
        session.step(1).unwrap();
        let before = read(session);
        session.step(1).unwrap();
        let now = read(session);
        session.step(1).unwrap();
        let after = read(session);
        for quantity in [0, 1] {
            let rate =
                std::array::from_fn(|axis| (after[quantity][axis] - before[quantity][axis]) / 2e-5);
            let size = rate.iter().fold(0.0, |size: f64, rate| size.max(rate.abs()));
            assert!(size > 2.0, "{rate:?}");
            // A step takes the velocities of its start, so positions are off by 1e-5 of them.
            assert_near(now[quantity + 2], rate, 1e-3 * size);
        }
    }
}

#[test]
fn each_copy_of_a_body_has_its_own_forces() {
    let text = format!(
        r#"<mujoco><worldbody><replicate count="3" offset="0 2 0" sep="-">
        <body name="chassis" pos="0 0 5"><freejoint/><geom size="0.1" mass="1"/></body>
        </replicate></worldbody><aerial version="1">{WING}</aerial></mujoco>"#
    );
    let session = load(&text, vec![Change::new("body/chassis-1/velocity/x", 20.0)]);
    let lift = ["wing-0", "wing-1", "wing-2"]
        .map(|name| number(&session, &format!("aircraft/{name}/lift")));
    assert!(lift[0] == 0.0 && lift[1] > 1.0 && lift[2] == 0.0, "{lift:?}");
}

/// What a function needs of a later one is that of the step before, as in JSBSim.
#[test]
fn a_function_before_its_turn_gives_the_step_before() {
    let text = r#"<mujoco><worldbody><body name="b" pos="0 0 90"><freejoint/>
        <geom size="0.1" mass="1"/></body></worldbody><aerial version="1">
        <aerodynamics name="a" body="b"><property value="1">own/number</property>
          <function name="first"><sum><p>second</p><v>10</v></sum></function>
          <function name="second"><product><p>own/number</p><v>2</v></product></function>
        </aerodynamics></aerial></mujoco>"#;
    let mut session = load(text, Vec::new());
    let first = |session: &Session| number(session, "first");
    // There is no step before, so it is computed for who asks.
    assert_eq!(first(&session), 12.0);
    session.step(2).unwrap();
    session.change(&[Change::new("own/number", 3.0)]).unwrap();
    assert_eq!((first(&session), number(&session, "second")), (12.0, 6.0));
    session.step(1).unwrap();
    assert_eq!(first(&session), 16.0);
}
