# Tasks

## 1. Models

- [ ] 1.1 Implement coefficient and table propellers, and verify against published data and JSBSim
- [ ] 1.2 Implement motor, speed controller and battery with an implicit speed update, and verify step response and stability at 4 ms
- [ ] 1.3 Implement reaction, spin-up and gyroscopic torque, and verify momentum conservation
- [ ] 1.4 Implement drag areas and motor failures, and verify terminal velocity

## 2. Format

- [ ] 2.1 Simulate `rotor`, `motor`, `battery` and `drag`, which `add-model-format` already reads. Add the time constant and current limit of the motor to the reader and schema, read the files of `table`, remove the warnings, and verify `examples/quadrotor.xml` hovers here and in MuJoCo
- [ ] 2.2 Read APC propeller data files, and verify the values against the source file

## 3. Speed

- [ ] 3.1 Benchmark the example quadcopter alone and in batches, compare with JSBSim's F450, and publish both
