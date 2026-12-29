# Tasks

## 1. MuJoCo files

- [ ] 1.1 Implement the description with positions in the file, includes and default classes, and verify inheritance against MuJoCo
- [ ] 1.2 Implement bodies, joints, shapes, sites, cameras, frames, replicas and attached models, and verify compiled values against MuJoCo for at least 20 public models
- [ ] 1.3 Implement inertia from shapes and meshes, and verify against MuJoCo
- [ ] 1.4 Implement actuators, keyframes and options, and verify joint motion under each actuator type

## 2. Aerial block

- [ ] 2.1 Implement the three places for the block, defaults and references by name, and verify that all give the same model
- [ ] 2.2 Write the schema and a check that the reader and the schema agree
- [ ] 2.3 Implement writing in both forms, and verify round trips and loading in MuJoCo

## 3. Robustness

- [ ] 3.1 Implement units, warnings, strict mode and name suggestions, and verify each message with a test file
- [ ] 3.2 Implement URDF reading, and verify with three public robots
- [ ] 3.3 Add fuzzing of the reader, and verify an hour without a panic
- [ ] 3.4 Compare `docs/mjcf-support.md` with MuJoCo's printed schema in a test
