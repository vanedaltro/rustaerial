# rotor-propulsion Specification

## Purpose
Turns motor commands into forces, torques and battery use.

## Requirements

### Requirement: Propeller forces
A rotor SHALL produce thrust and torque from its speed, diameter, air density and advance ratio, by constant coefficients or tables.

#### Scenario: Published propeller data
- **WHEN** a propeller with published wind-tunnel data is simulated at the measured points
- **THEN** thrust and power agree within 1 percent at every table point

#### Scenario: JSBSim propeller
- **WHEN** the same tables are used in JSBSim and here at 20 conditions
- **THEN** thrust and power agree within 0.1 percent

### Requirement: Motor behaviour
Rotor speed SHALL follow from motor torque, propeller torque and inertia, with voltage and current limits.

#### Scenario: Step command
- **WHEN** the command of a motor steps from 30 to 70 percent
- **THEN** speed rises without overshoot from the numerical method, and its settled value matches the closed-form solution within 0.1 percent

### Requirement: Torque on the vehicle
Rotors SHALL exert reaction torque, spin-up torque and gyroscopic torque on their body.

#### Scenario: Conserved momentum
- **WHEN** a free vehicle without air and without angular momentum in total changes the speed of one rotor
- **THEN** total angular momentum changes by less than 1e-8 of that of the rotor, with every integrator

#### Scenario: Conserved momentum while tumbling
- **WHEN** such a vehicle tumbles while the speed of one rotor changes
- **THEN** total angular momentum changes by less than 1e-8 of that of the rotor with Runge-Kutta 4, and with the other integrators the change halves with the step

### Requirement: Battery
A battery SHALL lower its voltage with current and charge used, and SHALL report charge.

#### Scenario: Long hover
- **WHEN** a drone hovers with a constant throttle command until the battery is empty
- **THEN** thrust falls as voltage falls, and the charge used equals the integral of current within 0.1 percent

### Requirement: Same control meaning
A rotor that replaces a MuJoCo motor SHALL by default accept the same control value as that motor.

#### Scenario: Hover in both simulators
- **WHEN** the example quadcopter receives a quarter of its weight on each motor
- **THEN** it hovers in both simulators, and after 5 s its height differs from the start by less than 1 mm in each

### Requirement: Failures
Each rotor SHALL accept a loss of effectiveness from none to complete during flight.

#### Scenario: Failed motor
- **WHEN** one of four motors stops
- **THEN** only its thrust and torque disappear

### Requirement: Simple drag
A body SHALL accept drag areas along its axes.

#### Scenario: Terminal velocity
- **WHEN** a body falls until its speed is constant
- **THEN** the speed matches the closed-form value within 0.1 percent
