# Mass of a JSBSim aircraft

What `mass_balance` and the tanks mean, in our own words. Observed with JSBSim 1.3.3, and read in `src/models/FGMassBalance.cpp`, `FGMassBalance.h`, `src/models/FGPropulsion.cpp` and `src/models/propulsion/FGTank.cpp` at commit `66f7fafc` (tag `v1.3.3`). `crates/rustaerial-format/src/jsbsim/mass.rs` follows this note. Axes and signs of the products of inertia are in [the note about files](jsbsim-files.md).

## Parts

The aircraft is the sum of the empty aircraft, the point masses and the contents of the tanks. Each has a mass, a place and its own inertia. The sum is made with the parallel axis theorem around the common centre.

- If an element is there twice, the first counts. Places are different: only `<location name="CG">` is that of the empty aircraft, and of several the last counts. The same holds for the named places in `metrics`.
- A point mass needs a place. Its own inertia comes from a `form`, or from `ixx` to `iyz` in it, with the same meaning as those of the aircraft. Its attribute `negated_crossproduct_inertia` is its own too.

| `form` | About x, which is its axis | About y and z |
|---|---|---|
| `tube` | m r² | m (6 r² + l²) / 12 |
| `cylinder` | m r² / 2 | m (3 r² + l²) / 12 |
| `sphere`, which is hollow | 2 m r² / 3 | the same |
| `ball`, which is solid | 2 m r² / 5 | the same |

Lengths without a unit are in feet, unlike places.

## Tanks

- `contents` is the mass in the tank, and not more than `capacity`. Without `capacity` it is nearly zero, so nothing fits into it.
- A full tank is at `location`, an empty one at `drain_location`, and between them it is in between. Without a second place it stays.
- A liquid with a `radius` has the inertia of a solid ball, times `inertia_factor`. Without one it has none. The radius is in inches.
- Solid fuel has a `grain_config`. `CYLINDRICAL` is a tube of `length` with the outer `radius`, whose bore grows until the fuel in it is what is left. `ENDBURNING` is a rod that gets shorter. `FUNCTION` has functions for its inertia.
- The density of the fuel has no effect on any of this.

Until engines are simulated nothing is burnt, so tanks are masses that stay. Changing the mass or the place of a point mass during a run needs the same as burning fuel, so `add-engine-library` brings both.
