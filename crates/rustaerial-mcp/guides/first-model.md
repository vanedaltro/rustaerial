# The first model

A model is one XML file. MuJoCo's elements describe bodies, shapes and motors; the block
`<aerial>` adds rotors and batteries. This is a complete drone:

```xml
<mujoco model="first">
  <option timestep="0.002" integrator="RK4"/>
  <custom>
    <text name="rustaerial"><![CDATA[
<aerial version="1">
  <battery name="pack" cells="4" capacity="1.5 Ah" resistance="12 mOhm"/>
  <default>
    <rotor diameter="24 cm" inertia="4e-5" ct="0.11" cp="0.045" battery="pack">
      <motor kv="920 rpm/V" resistance="0.12"/>
    </rotor>
  </default>
  <rotor name="front_left" actuator="m1" spin="cw"/>
  <rotor name="rear_left" actuator="m2" spin="ccw"/>
  <rotor name="rear_right" actuator="m3" spin="cw"/>
  <rotor name="front_right" actuator="m4" spin="ccw"/>
</aerial>
    ]]></text>
  </custom>
  <worldbody>
    <light pos="0 0 3"/>
    <geom name="floor" type="plane" size="5 5 0.1"/>
    <body name="chassis" pos="0 0 1">
      <freejoint/>
      <inertial pos="0 0 0" mass="1.2" diaginertia="0.01 0.01 0.02"/>
      <geom type="box" size="0.1 0.1 0.02"/>
      <site name="s1" pos="0.15 0.15 0"/>
      <site name="s2" pos="-0.15 0.15 0"/>
      <site name="s3" pos="-0.15 -0.15 0"/>
      <site name="s4" pos="0.15 -0.15 0"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="m1" site="s1" gear="0 0 1 0 0 0.016" ctrlrange="0 8"/>
    <motor name="m2" site="s2" gear="0 0 1 0 0 -0.016" ctrlrange="0 8"/>
    <motor name="m3" site="s3" gear="0 0 1 0 0 0.016" ctrlrange="0 8"/>
    <motor name="m4" site="s4" gear="0 0 1 0 0 -0.016" ctrlrange="0 8"/>
  </actuator>
</mujoco>
```

The blocks below are calls of tools, in this order. The first writes the model above; put all of
it into `text`. If you can write files yourself, do that instead.

```json
{"tool": "write_model_file", "arguments": {"file": "first.xml", "text": "..."}}
```

Correct the file until this one finds no error:

```json
{"tool": "check_model", "arguments": {"file": "first.xml"}}
```

Load it. The answer has its name, `model-1`, and in `hover_control` the control value that keeps
it in the air: 2.943 N for each motor, a quarter of its weight.

```json
{"tool": "load_model", "arguments": {"file": "first.xml"}}
```

Load it again with this value, with rotors that already turn. Without `settle_rotors` they begin
to turn at the start, and the drone falls a little first.

```json
{"tool": "load_model", "arguments": {"file": "first.xml", "set": ["actuator/*/control=2.943"], "settle_rotors": true}}
```

Fly it for 5 seconds. It stays 1 m above the floor, where it began.

```json
{"tool": "run", "arguments": {"model": "model-2", "seconds": 5}}
```

Look at its height over time:

```json
{"tool": "read_result", "arguments": {"result": "result-1", "values": ["body/chassis/position/z"]}}
```

Nothing keeps it upright: control values stay as they are set. A small difference between the
motors makes it tip over. To try what happens, change values and go on:

```json
{"tool": "set_values", "arguments": {"model": "model-2", "set": ["actuator/m1/control=3"]}}
```

```json
{"tool": "run", "arguments": {"model": "model-2", "seconds": 1}}
```
