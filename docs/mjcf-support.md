# MuJoCo XML support

Element names come from the schema that MuJoCo 4.2.0 prints. No file can be read yet; the table is the plan. The engine itself already moves bodies with free, ball, hinge and slide joints, and is [compared with MuJoCo](../conformance/README.md) in doing so.

| MJCF | Read in | Notes |
|---|---|---|
| `compiler`, `size`, `statistic`, `include` | `add-model-format` | `size` is accepted and ignored: memory is computed |
| `option` | `add-model-format` | `timestep`, `gravity`, `wind`, `density`, `viscosity`, `integrator`. Solver options with `add-contact` |
| `default` and classes, `frame`, `replicate`, `attach` | `add-model-format` | |
| `asset`: `mesh`, `texture`, `material`, `model` | `add-model-format` | Meshes are loaded here, drawn by `add-viewer`, collide with `add-contact` |
| `asset`: `hfield` | `add-contact` | Terrain |
| `body`, `inertial`, `joint`, `freejoint`, `geom`, `site`, `camera`, `light` | `add-model-format` | Mass from shapes included |
| `actuator`: `general`, `motor`, `position`, `velocity`, `intvelocity`, `damper` | `add-model-format` | On joints and sites |
| `actuator`: `pid`, `dcmotor`, `orientation` | `add-aerial-manipulation` | |
| `actuator`: `adhesion` | `add-aerial-manipulation` | Suction grippers |
| `actuator`: `cylinder`, `muscle` | Not planned | |
| `sensor`: inertial, magnetometer, joint, actuator, frame, clock | `add-sensors` | |
| `sensor`: `rangefinder`, `camprojection`, touch, force, contact, distance | `add-sensors`, `add-contact` | |
| `sensor`: tendon | `add-aerial-manipulation` | |
| `keyframe` | `add-model-format` | Starting states |
| `custom` | `add-model-format` | Carries the aerial block |
| `contact`: `pair`, `exclude` | `add-contact` | |
| `equality`: `connect`, `weld`, `joint`, `tendon` | `add-aerial-manipulation` | |
| `tendon` | `add-aerial-manipulation` | Slung loads |
| `visual`, `asset`: `skin` | `add-viewer` | `skin` is ignored |
| Fluid forces: inertia and ellipsoid models | `add-flight-core` | The forces work and agree with MuJoCo. Later off for a body that has aerial elements, so that drag is not counted twice |
| `deformable`, `flexcomp`, `composite` | Not planned | Soft bodies |
| `extension` and plugins | Not planned | Compiled code for MuJoCo |

What is not planned gives a warning that names the element and line, or an error in strict mode.
