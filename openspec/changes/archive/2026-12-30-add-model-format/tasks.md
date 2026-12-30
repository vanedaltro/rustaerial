# Tasks

## 1. MuJoCo files

- [x] 1.1 Implement the description with positions in the file, includes and default classes, and verify inheritance against MuJoCo
- [x] 1.2 Implement bodies, joints, shapes, sites, cameras, frames, replicas and attached models, and verify compiled values against MuJoCo for at least 20 public models
- [x] 1.3 Implement inertia from shapes and meshes, and verify against MuJoCo
- [x] 1.4 Implement actuators, keyframes and options, and verify joint motion under each actuator type

## 2. Aerial block

- [x] 2.1 Implement the three places for the block, defaults and references by name, and verify that all give the same model
- [x] 2.2 Write the schema and a check that the reader and the schema agree
- [x] 2.3 Implement writing in both forms, and verify round trips and loading in MuJoCo

## 3. Robustness

- [x] 3.1 Implement units, warnings, strict mode and name suggestions, and verify each message with a test file
- [x] 3.2 Implement URDF reading, and verify with three public robots
- [x] 3.3 Add fuzzing of the reader, and verify an hour without a panic
- [x] 3.4 Compare `docs/mjcf-support.md` with MuJoCo's printed schema in a test

The hour of 3.3 is this command. It must end without `FAILED`. It did on macOS, with 41,193,832 inputs:

```sh
cargo run -p rustaerial-format --example fuzz -- --minutes 60 --jobs 4 --seed 1
```

## Proof of the scenarios

Files are in `crates/rustaerial-format/` if nothing else is said.

| Scenario | Proof |
|---|---|
| Same compiled model | `tests/data/public.py` compares 23 public models; the tests in `tests/format/bodies.rs`, `shapes.rs`, `defaults.rs` and `actuators.rs` compare our own with `compiled.json` from MuJoCo |
| Unsupported element | `what_is_not_simulated_gives_a_warning_and_strict_mode_refuses_it` in `tests/format/schema.rs`, for every such element and attribute; `every_mistake_is_explained` in `tests/format/mistakes.rs` |
| Two forms | `both_forms_can_be_converted_without_loss` in `tests/format/aerial.rs`; `all_places_for_the_block_give_the_same_model` in the same file for the requirement |
| Portable file in MuJoCo | `attached_models_are_converted_too` and `a_moved_block_keeps_its_xml_prefixes` in the same file; `portable_files_are_the_same_in_mujoco` and `the_block_survives_saving_in_mujoco` in the same file, with `tests/data/compile.py` and `saved.py`, which run MuJoCo |
| Unknown name | `every_mistake_is_explained`, with the examples in `tests/mistakes/aerial.txt` |
| Damaged files | `damaged_files_give_an_error_or_a_model` in `tests/format/robustness.rs`, and `examples/fuzz.rs` |
| Newer version | `every_mistake_is_explained`, example "A newer version" in `tests/mistakes/aerial.txt` |
| Public robot | `tests/data/public.py`, for two robots of Bullet and two drones of gym-pybullet-drones |
| Inches | `values_have_their_units_and_defaults` in `tests/format/aerial.rs`, `units_become_si` in `src/aerial/units.rs` |

Case `quadrotor-hover` in `conformance/cases/` and `the_example_hovers_with_a_quarter_of_its_weight_on_each_motor` in `tests/format/rotors.rs` show that the example flies as in MuJoCo.

## Open

- Only macOS on Apple silicon with Rust 1.101 was run. CI has to show Linux, Windows, the minimum Rust version and its own new steps.
- No editor has tried the schema, only `xmllint`.
- Unlike MuJoCo, a URDF link without `<inertial>` has no mass. The owner has to confirm this, and that `gravcomp`, `springyield`, `actuatorgravcomp`, polynomial damping, velocity limits, and `scale` and `massscale` of frames are not planned.
