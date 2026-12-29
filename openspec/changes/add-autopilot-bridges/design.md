# Design

## Context

ArduPilot sends motor values by UDP to port 9002 and expects one line of JSON with time, gyroscope, acceleration, position, velocity and attitude. PX4 connects by TCP to port 4560 and exchanges MAVLink messages for sensors and actuators. The two have no transport in common. JSBSim itself needs separate bridge programs for both.

## Goals / Non-Goals

**Goals:**

- An unmodified autopilot build flies a vehicle after one command.

**Non-Goals:**

- Hardware in the loop, ROS 2, ground stations; the autopilots connect to those themselves.

## Decisions

- **Two small adapters over one interface:** actuator values in, sensor values out.
- **Lockstep by default:** the simulation waits for the autopilot, so results do not depend on the speed of the computer.
- **MAVLink by the `mavlink` crate,** and JSON by hand, since ArduPilot's reader is strict about layout.
- **Mapping of channels to rotors and surfaces is part of the model file.**
- **The autopilots are started by the user or by a script and never bundled.** Both have copyleft or separate licences and large builds.

## Risks / Trade-offs

- [Interfaces change] → releases of both are named and tested each week in CI.
- [PX4's message rates and timing are not fully documented] → measured with the named release and written down.
