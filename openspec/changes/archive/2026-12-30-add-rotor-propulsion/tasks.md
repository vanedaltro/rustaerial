# Tasks

## 1. Models

- [x] 1.1 Implement coefficient and table propellers, and verify against published data and JSBSim
- [x] 1.2 Implement motor, speed controller and battery with an implicit speed update, and verify step response and stability at 4 ms
- [x] 1.3 Implement reaction, spin-up and gyroscopic torque, and verify momentum conservation
- [x] 1.4 Implement drag areas and motor failures, and verify terminal velocity

## 2. Format

- [x] 2.1 Simulate `rotor`, `motor`, `battery` and `drag`, which `add-model-format` already reads. Add the time constant and current limit of the motor to the reader and schema, read the files of `table`, remove the warnings, and verify `examples/quadrotor.xml` hovers here and in MuJoCo
- [x] 2.2 Read APC propeller data files, and verify the values against the source file

## 3. Speed

- [x] 3.1 Benchmark the example quadcopter alone and in batches, compare with JSBSim's F450, and publish both

## Proof of the scenarios

A case is a folder in `conformance/cases/`; the others are tests, with their file in `crates/`.

| Scenario | Proof |
|---|---|
| Published propeller data | Case `propeller-wind-tunnel`, all 17 points of a run of the UIUC database |
| JSBSim propeller | Case `propeller-jsbsim`, 20 conditions |
| Step command | `a_step_of_the_throttle_settles_without_overshoot` and `the_way_to_a_new_speed_converges_to_the_exact_one` in `rustaerial-sim/tests/rotors.rs`; cases `motor-step` and `motor-step-4ms`, against a separate solution in much smaller steps |
| Conserved momentum | `a_rotor_that_changes_its_speed_conserves_momentum` in `rustaerial-sim/tests/rotors.rs` |
| Conserved momentum while tumbling | The same test for Runge-Kutta 4, `a_tumbling_vehicle_converges_to_conserved_momentum` for the others, and `a_rotor_on_a_hinged_arm_conserves_momentum` for both, in the same file |
| Long hover | `a_hover_with_constant_throttle_ends_with_an_empty_battery` in the same file |
| Hover in both simulators | `the_example_hovers_with_a_quarter_of_its_weight_on_each_motor` in `rustaerial-format/tests/format/rotors.rs` here, `rustaerial-format/tests/data/saved.py` in MuJoCo |
| Failed motor | `a_failed_rotor_loses_its_thrust_and_torque` in `rustaerial-sim/tests/rotors.rs` |
| Terminal velocity | `a_falling_body_reaches_its_terminal_velocity` in the same file |

What the requirements say beyond their scenarios:

| Part | Proof |
|---|---|
| Voltage and current limits | `every_step_solves_the_equations_of_motor_and_battery` in `rustaerial-flight/src/rotor_tests.rs`, `the_current_limit_holds` and `a_weak_battery_gives_all_it_can` in `rustaerial-sim/tests/rotors.rs` |
| Rotors that the air drives | `settling_finds_the_speed_at_which_the_air_drives_a_rotor` in `rustaerial-sim/tests/rotors.rs` compares `settle_rotors` with 50 s of steps |
| Stable small rotors at 4 ms | `tiny_rotors_are_stable_at_large_steps` in `rustaerial-sim/tests/rotors.rs`, up to 20 ms |
| Same control value as the MuJoCo motor | `the_control_value_means_the_same_as_for_a_plain_motor` in the same file |
| Rotor state is saved, restored, reset and checked in each copy, without allocation, for any number of threads | The tests in `rustaerial-sim/tests/simulation.rs` and `allocation.rs`, whose model has three rotors, a battery and a drag area |
| APC files | The tests in `rustaerial-format/src/aerial/curves.rs`. Once, all 1198 tables of 54 published files were compared with a separate reader; those files are not stored, because their licence is unclear |

## Open

- **Changed scenario.** "Conserved momentum" did not say that the vehicle has no momentum at the start. One that tumbles keeps it within 1e-8 only with Runge-Kutta 4; the errors of Euler and the implicit integrator are of first order, as for bodies without rotors. The specification now has a scenario for each. The owner has to confirm this.
- **Changed goal.** The design wanted a quadcopter that costs little more than a free body. It costs several times as much (`docs/benchmarks.md`), and the goal is now the speed target of `ROADMAP.md`.
- The yaw torque of `examples/quadrotor.xml` is 2.3 % smaller than in MuJoCo, because it follows from the propeller and not from the gear (`design.md`). The owner has to confirm this.
- Thrust and power of the published propeller agree by construction, because the measured coefficients are our table. The independent part is the measured efficiency.
- The site of the UIUC database names no licence. The case cites 17 rows with their source, and no file of it is stored.
- Current limits, and commands of thrust or speed for a motor, are compared with formulas, but not with another program.
- The voltages of a cell (4.2 V full, 3.2 V empty, a straight line between) are an assumption and cannot be set in a file.
- One table of an APC file is used at all speeds of a rotor.
- Only macOS on Apple silicon with the current Rust was run. CI has to show Linux, Windows and the minimum Rust version.
