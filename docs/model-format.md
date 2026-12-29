# Model format

A rustaerial model is a MuJoCo XML file with one extra block, `<aerial>`. MuJoCo describes bodies, joints, shapes, motors and sensors. The aerial block adds what MuJoCo has no words for: rotors, batteries, wings, aerodynamic tables and control systems.

This is a proposal. `add-model-format` settles the details.

## Two ways to write it

MuJoCo refuses a file with elements it does not know, including elements in another XML namespace. It does accept custom text and keeps it when saving. So the block can be written in two places:

| Form | Where the block is | Opens in MuJoCo |
|---|---|---|
| **Portable** (default) | In `<custom><text name="rustaerial">`, as CDATA | Yes |
| **Plain** | Directly under `<mujoco>` | No |

Both mean the same, and `rustaerial convert` changes one into the other. The plain form is easier to edit, because editors can check and colour it. A third option keeps the block in its own file: `<text name="rustaerial" data="file:quad.aerial.xml"/>`.

Checked with MuJoCo 4.2.0: [`examples/quadrotor.xml`](../examples/quadrotor.xml) loads, hovers for 5 seconds, and still has its aerial block after MuJoCo saves it again.

## Joining the two halves

The aerial block refers to MuJoCo elements by name. It never repeats a position or a mass.

| Aerial element | Refers to | Effect |
|---|---|---|
| `rotor` | an `actuator` | Replaces the plain thrust of that motor with a rotor model |
| `rotor` | a `site` | A rotor without a counterpart in MuJoCo |
| `wing`, `drag`, `aerodynamics` | a `body` | Forces on that body |
| `surface` | a `joint` | The joint angle is the deflection |
| `battery`, `tank` | a `body` | Its mass changes that body |

When a rotor replaces an actuator, the control value keeps its meaning. If the MuJoCo motor takes newtons, so does the rotor: it finds the speed that would give this thrust in still air. A policy can therefore move between the two simulators. `command="speed"` or `command="throttle"` choose another meaning.

A tilting rotor needs nothing special. Its site is on a body with a hinge joint, and the thrust turns with it.

## Elements

| Element | Purpose | Change |
|---|---|---|
| `default` | Shared values, also by class, as in MuJoCo | `add-model-format` |
| `rotor`, `motor`, `battery`, `drag` | Electric propulsion and simple drag | `add-rotor-propulsion` |
| `atmosphere`, `wind` | Air and its movement | `add-flight-core`, `add-atmosphere-and-wind` |
| `aerodynamics` with `axis`, `function`, `table` | JSBSim aerodynamics | `add-jsbsim-models` |
| `flight_control`, `autopilot`, `system` | JSBSim control systems | `add-flight-control` |
| `wing`, `surface`, `airfoil`, `interaction` | Wings by strips and rotor wash | `add-vtol-aerodynamics` |
| `engine`, `tank` | Fuel engines | `add-engine-library` |
| `gas_cell` | Airships and balloons | `add-lighter-than-air` |
| `task` | Learning task defaults | `add-rl-environments` |

JSBSim's elements keep their names and structure, so they can be pasted in. Numbers are SI unless a `unit` attribute says otherwise. In a pasted JSBSim part, `<aerodynamics units="jsbsim">` keeps JSBSim's own defaults.

## A VTOL in outline

```xml
<aerial version="1">
  <rotor name="tilt_left" actuator="left_motor" spin="cw" diameter="0.4">
    <table name="C_THRUST" file="apc_16x8_ct.csv"/>
    <table name="C_POWER"  file="apc_16x8_cp.csv"/>
  </rotor>
  <airfoil name="wing_section" file="mh60.csv"/>
  <wing name="left_wing" body="fuselage" airfoil="wing_section"
        root="0.05 0.1 0" tip="0.0 0.9 0.03" chord="0.24 0.18" strips="12"/>
  <surface name="left_aileron" wing="left_wing" joint="aileron_l" span="0.6 0.95" chord="0.25"/>
  <interaction rotor="tilt_left" wing="left_wing"/>
</aerial>
```

## JSBSim files

An `fdm_config` file loads directly, with its engine, system and initial-condition files. `rustaerial convert` turns it into this format. JSBSim has no shapes for display or collision, so the result has contact points at the landing gear, and a mesh can be added from CAD.

The other direction, writing JSBSim files, works only for a single body and is refused with the reason otherwise.

## Versions

`version` is required. A newer major version is refused. Unknown elements are errors, with the nearest known name as a suggestion.
