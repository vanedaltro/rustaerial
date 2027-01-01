# Tasks

## 1. Constraints

- [x] 1.1 Implement equalities and tendons, and verify against MuJoCo
- [x] 1.2 Implement the remaining planned actuators, and verify against MuJoCo
- [ ] 1.3 Implement attaching and releasing, and verify momentum. **Open:** both are there. Letting go changes nothing by itself, and with RK4 the linear and the angular momentum stay within 1e-9. With Euler, which is the usual one, and with `implicitfast`, that is so only for bodies without joints whose centre of mass is their origin, and for the angular one only in the step that lets go. A drone with an arm changes them by 3e-9 and 1.7e-7 in this step and by 2e-6 and 2.7e-5 in a second, and by as much in MuJoCo and without an equality. Besides, taking hold changed the angular momentum by 8.5e-5 of its value while the equality stopped the load. MuJoCo 4.2.0 changes it by 8.8e-5 in the same test. See [the design](design.md#decisions)
- [x] 1.4 Prepare what these share: the data and the reader for equalities, tendons and actuators, with errors and defaults, compared with MuJoCo; the lines of `connect`, `weld` and `joint`; forces of actuators on fixed tendons; exact hulls

## 2. Use

- [x] 2.1 Implement both rope forms, and verify period, slack and the largest mass ratio. The period is 0.06 % too long with a tendon and 0.17 % too short with a chain. [The guide](../../../docs/manipulation.md#how-heavy-a-load-can-be) has the ratios: 20 with a tendon as it comes, 200 with a harder limit, 500 with a chain and steps of 2 ms
- [x] 2.2 Build a drone with an arm and a gripper, and verify pick and place with a simple controller. The box of 0.2 kg ends 0.3 mm from its place, and 0.1 mm with a suction cup
- [ ] 2.3 Add the three tasks, train them, and publish the settings. **Open for grasping.** All three tasks are there, and settings, curves and policies are [published](../../../docs/learning.md#the-published-policies). Of fresh episodes, 99.6 % succeed for `slung_load` (one seed, 1,000 episodes) and 100 % for `formation` (three seeds, 100 episodes each). For `grasp` it is 0 %: the policy stands on the ground beside the box. Its reward for touching has to tell the box from the ground. The time for training was used up

## Proof of the scenarios

`equality`, `tendon`, `servos`, `ties`, `ropes` and `actuators` are in `crates/rustaerial-format/tests/format`, `attach` and `allocation` in `crates/rustaerial-sim/tests`, `manipulation` and `examples` in `crates/rustaerial-env/tests/env`, `tendons` in `crates/rustaerial-render/tests/render`, and the files that begin with `test_` in `crates/rustaerial-python/tests`. All were run on macOS.

| Scenario | Proof |
|---|---|
| Four-bar linkage | `a_driven_linkage_stays_closed` in `equality`: 10 s, open by at most 0.02 mm. This needs `solref="0.004 1" solimp="0.9999 0.9999"` in the file; with the normal softness it opens by 10 mm, in MuJoCo too. `motion_with_equalities_is_that_of_mujoco` compares the motion |
| Pick and place | `a_box_is_taken_and_put_down_where_it_should_be` in `manipulation`: with fingers on an arm and with a suction cup |
| Pendulum period | `a_load_swings_as_long_as_the_closed_form_says` in `ropes`: both forms, all integrators |
| Dropped load | `both_momenta_stay_when_a_load_is_dropped_in_cruise` in `attach`: linear and angular, for simple bodies. `letting_go_with_an_arm_changes_no_more_than_the_integrator`: 1e-9 with RK4, more with the other integrators. See task 1.3 |
| Formation | `each_of_32_drones_sees_and_earns_its_own` in `manipulation`, `test_each_of_several_vehicles_counts_as_an_environment` in `test_training` |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| Connect, weld, joint and tendon equalities (*Constraints and tendons*) | `the_forces_of_equalities_are_those_of_mujoco` and `motion_with_equalities_is_that_of_mujoco` in `equality`, `equalities_and_tendons_are_those_of_mujoco` in `ties` |
| Fixed and spatial tendons: drums, pulleys, springs, limits, friction, armature | `the_forces_of_tendons_are_those_of_mujoco`, `motion_with_tendons_is_that_of_mujoco` and `forces_in_32_bit_are_those_of_mujoco` in `tendon`, `flags_turn_off_the_springs_and_dampers_of_tendons` in `ties` |
| The remaining actuators (1.2) | `controllers_and_motors_are_those_of_mujoco`, `forces_at_one_moment_are_those_of_mujoco`, `motion_over_steps_is_that_of_mujoco` and `all_servos_act` in `servos` |
| Finger and suction grippers (*Grippers*) | `a_box_is_taken_and_put_down_where_it_should_be` in `manipulation` |
| Ropes go slack (*Slung loads*) | `a_slack_rope_does_nothing` and `a_rope_that_gets_straight_catches_the_load` in `ropes` |
| The largest mass ratio (2.1) | `heavy_loads_hang_on_light_ropes` in `ropes`: what works and what does not |
| Take and release in flight (*Attach and release*) | `momentum_stays_when_a_load_is_taken_and_dropped_where_it_is`, `a_load_that_is_taken_where_it_is_does_not_jump`, `each_copy_has_its_own_places` and `what_cannot_be_attached_is_an_error_and_changes_nothing` in `attach`, `test_a_load_is_taken_and_dropped` in `test_simulation` |
| How far the angular momentum changes when a load is taken | `angular_momentum_stays_as_well_as_the_equality_is_hard` in `attach` |
| No memory is taken while stepping | `ten_thousand_steps_allocate_nothing` in `allocation`, `crates/rustaerial-env/tests/allocation.rs` |
| Tasks for grasping, slung loads and formation (*Manipulation and swarm tasks*) | `all_tasks_run_and_do_not_depend_on_threads` in `examples`, `the_tasks_can_be_done_and_cheats_earn_less` in `manipulation`, `test_pettingzoo_accepts_the_environment` in `test_interfaces` |
| The published policies (2.3) | `test_a_published_policy_still_flies` and `test_all_vehicles_have_to_succeed` in `test_training` |
| The new settings and terms of tasks | `terms_can_be_about_a_load`, `tools_are_numbers_of_the_action`, `the_nearest_are_those_with_the_smallest_distances`, `places_of_a_formation_are_a_grid` and `mistakes_in_the_terms_for_loads_say_what_to_do` in `manipulation` |
| Tendons are drawn | All of `tendons` |

## For the owner

1. Run `cargo run --release -p rustaerial-env --example pick_and_place`, and open `examples/arm_drone.xml` and `examples/slung_load.xml` in the desktop app. Do the gripper and the rope look right? No person has looked at them in a window.
2. Decide about task 1.3. Is it enough that a dropped load keeps the momentum within 1e-9 with RK4, and with the other integrators as well as MuJoCo does? And that taking a load keeps the angular momentum as well as MuJoCo does? One shared point for both forces would keep it exactly, and would no longer agree with MuJoCo.
3. Decide whether `grasp` stays in the package before a policy has learned it.

## Open

- The momentum with Euler and `implicitfast`, and the angular momentum while a load is taken (1.3), and a policy for `grasp` (2.3).
- CI has not run with this change. Linux, Windows and the minimum Rust version are unproven.
- `slung_load` was trained with one seed, so how much it depends on the seed is unknown.
- Models without the new features give the same bits, but a step needs 0.6 to 1.6 % more instructions than before. Times on a busy machine could not tell more. Measure again on one that is idle. Models with tendons were not measured.
- With contact, two models with ropes around several cylinders differed from MuJoCo once these touched, by up to 6e-3 of an acceleration. The tendons still agreed. We think that it is the known choice of other contact points for cylinders, and did not prove it.
- The command line and the MCP server have no command to attach. They can set `held_position`, `held_attitude` and `active` of an equality.
- The part of a rope that lies on a drum is not drawn.
- Rotor wash on loads and other drones comes with `add-vtol-aerodynamics`.
- `crates/rustaerial-studio/Cargo.lock` has newer `zbus` and `zgvariant`, which do not belong to this change: RUSTSEC-2026-0751 and RUSTSEC-2026-0752 were published meanwhile, and `studio-deny` failed. Nothing else in the file differs from before. Only Linux uses these crates, so they were not built here.
