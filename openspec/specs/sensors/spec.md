# sensors Specification

## Purpose
Provides measurements for autopilots and policies.

## Requirements

### Requirement: Sensor types
The system SHALL provide accelerometer, gyroscope, magnetometer, barometer, airspeed, GPS, range finder, optical flow, velocity, joint, rotor speed and battery sensors, and the MuJoCo sensors listed as supported.

#### Scenario: Accelerometer at rest
- **WHEN** a level drone rests on the ground
- **THEN** the accelerometer reads 9.81 m/s² upwards within 0.01

#### Scenario: Same readings as MuJoCo
- **WHEN** a file with MuJoCo sensors flies a recorded motion
- **THEN** readings agree within 1e-6 of their size

### Requirement: Sensor errors
Each sensor SHALL accept bias, noise, drift, misalignment, range, resolution, sampling rate and delay.

#### Scenario: Noise density
- **WHEN** a resting gyroscope with a stated noise density is recorded for an hour
- **THEN** its Allan deviation at 1 s matches the stated value within 5 percent

#### Scenario: Delay
- **WHEN** a sensor has a delay of 20 ms
- **THEN** a step appears 20 ms after it happened

### Requirement: Repeatable errors
Sensor errors SHALL depend only on the seed, the copy and the time.

#### Scenario: Same seed
- **WHEN** a flight is repeated with the same seed
- **THEN** all measurements are identical

### Requirement: Mounting
Sensors SHALL be placed at sites and SHALL include the effects of their distance from the centre of mass.

#### Scenario: Sensor on an arm
- **WHEN** a body spins with an accelerometer 0.1 m from the axis
- **THEN** it reads the centripetal acceleration within 0.1 percent

### Requirement: Failures
Sensors SHALL accept a failure that freezes, drops or biases the signal.

#### Scenario: GPS loss
- **WHEN** the GPS fails for 5 s
- **THEN** no new positions appear in that time, and they return afterwards
