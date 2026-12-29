# Spec Delta

## Purpose

Computes rotor forces in hover, climb, descent and forward flight.

## ADDED Requirements

### Requirement: Rotor in any flow
Rotors SHALL give thrust, torque, side force and hub moments for flow from any direction.

#### Scenario: Published rotor
- **WHEN** a small propeller with published data in slanted flow is simulated
- **THEN** thrust agrees within 10 percent over the measured range

### Requirement: Ground effect
Rotors SHALL gain thrust near the ground.

#### Scenario: Low hover
- **WHEN** a rotor hovers at a height of half its diameter
- **THEN** the gain in thrust agrees with the cited model within 1 percent

### Requirement: Descent into the wake
Rotors SHALL lose thrust in the vortex ring state.

#### Scenario: Fast vertical descent
- **WHEN** a quadcopter descends vertically at the critical speed with constant commands
- **THEN** mean thrust falls and fluctuates

### Requirement: Helicopter rotor
Rotors SHALL support collective, cyclic, flapping and speed control.

#### Scenario: JSBSim helicopter
- **WHEN** the main rotor of JSBSim's ah1s turns at its nominal speed in hover in both programs
- **THEN** thrust and torque agree within 5 percent over the range of collective

### Requirement: Wash on other parts
Rotor wash SHALL act on wings and bodies that lie in it.

#### Scenario: Blown wing
- **WHEN** a wing at zero airspeed stands behind a running rotor
- **THEN** its surfaces produce force
