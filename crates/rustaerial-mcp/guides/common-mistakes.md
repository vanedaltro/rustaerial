# Common mistakes

Always use `check_model` after a change: it shows all mistakes at once, each with its line. The
first one is often the reason for others. Names of attributes and values have small and capital
letters.

## What check_model finds

Each row is a change of the model in the guide `first-model`.

| Wrong | Right | Message |
|---|---|---|
| `diameter="24 kg"` | `diameter="24 cm"` | attribute 'diameter' has the unit 'kg', but a length is in m, cm, mm, inch, in, ft |
| `diameter="24cms"` | `diameter="24 cm"` | attribute 'diameter' needs one number, and '24cms' is none |
| `cT="0.11"` | `ct="0.11"` | unknown attribute 'cT'; did you mean 'ct'? |
| `actuator="motor1"` | `actuator="m1"` | there is no actuator 'motor1' |
| `spin="clockwise"` | `spin="cw"` | attribute 'spin' must be 'cw' or 'ccw' |
| `gear="0 0 1 0 0 -0.016" ctrlrange="0 7"` | `gear="0 0 1 0 0 0.016" ctrlrange="0 8"` | the rotor turns the wrong way: the torque in the gear of its actuator has the other sign |
| `<aerial>` | `<aerial version="1">` | attribute 'version' is missing |
| `<text name="rustaerial">` | `<text name="rustaerial"><![CDATA[` | this text must hold the aerial block, in <![CDATA[...]]> or in 'data' |
| `ctrlrange="-8 8"` | `ctrlrange="0 8"` | the control range of this actuator goes below zero, but a rotor does not turn the other way: it stands still then |

## What no message says

These models can be used, but do not fly as somebody meant. The last column shows what to look for
in the answer of `load_model`.

| Wrong | Right | Why | Answer |
|---|---|---|---|
| nothing | `<freejoint/>` | The body cannot move. | `"joints":0` |
| nothing | `<inertial pos="0 0 0" mass="1.2" diaginertia="0.01 0.01 0.02"/>` | The mass comes from the shapes, as if they were of water. | `"mass_kg":1.6` |
| `mass="1200"` | `mass="1.2"` | The mass is in kilograms. | `"mass_kg":1200.0` |

## In a run

- The vehicle falls at once: control values are 0 at the start, and rotors stand still. Set control
  values and use `settle_rotors` of `load_model`.
- It tips over after some seconds: nothing controls it. Shorten the run, or change control values
  between runs.
- The simulation fails because a number is not finite: the time step is too large for a fast or
  stiff model. Try `simulation/timestep=0.0005`.
