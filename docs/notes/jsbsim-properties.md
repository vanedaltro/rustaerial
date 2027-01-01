# Properties of JSBSim

What the names mean, in our own words. Observed with JSBSim 1.3.3 by `conformance/references/with_jsbsim.py`, and read in `src/models/FGAuxiliary.cpp`, `FGAccelerations.cpp`, `FGAerodynamics.cpp`, `FGAircraft.cpp` and `src/FGFDMExec.cpp` at commit `66f7fafc` (tag `v1.3.3`). The code in `crates/rustaerial-model/src/aircraft` and `crates/rustaerial-flight/src/aircraft` follows this note.

## Order of a step

First the motion moves on, then the air, the mass, and all that follows from the motion are computed. After that come engines, aerodynamics, landing gear and external forces, their sum, and last the accelerations. So a function in the aerodynamics sees the motion of this step, but the forces of the landing gear and the accelerations of the step before.

Before the first step, JSBSim computes everything once, so the first step has a step before it too.

## Air

- The angle of attack is that of the airspeed in the x-z plane, zero below about 0.3 mm/s. The sideslip is measured from that plane.
- Their rates follow from the present airspeed and the rates of the three velocities in body axes one step before. Wind counts as steady.
- `aero/qbarUW-psf` has the dynamic pressure without the sideways velocity, `aero/qbarUV-psf` without the vertical one.
- `aero/bi2vel` and `aero/ci2vel` are span and chord divided by twice the airspeed.
- `aero/h_b-mac-ft` and `aero/h_b-cg-ft` are the heights of the reference point and the centre of mass above ground, divided by the span. They have no unit, whatever their name says.
- `metrics/lv-norm` and `metrics/lh-norm` are both divided by the chord.
- The calibrated airspeed is the usual one for compressible flow, behind a normal shock above Mach 1. The equivalent one compares densities.
- `atmosphere/wind-mag-fps` has the vertical part too. `atmosphere/psiw-rad` is where the wind goes to.

## Forces

- `fbx`, `fby`, `fbz` are along x forward, y right and z down.
- `fwx`, `fwz`, `fsx` and `fsz` are drag and lift: positive to the back and up, in the axes of the wind and of the angle of attack alone. `fsy` is to the right.
- `forces/load-factor` is the lift divided by the weight on a scale, so its gravity is the standard one, and not the local one.
- `accelerations/Nx`, `Ny` and `Nz` are what a scale at the centre of mass would feel, positive forward, right and up, in units of 9.80665 m/s2. `n-pilot-*` is the same at the eye point, with z down.
- `inertia/ixy` and `iyz` are positive for mass in front on the right, and on the right below; `inertia/ixz` is negative for mass in front below.
- `uidot`, `vidot` and `widot` are along axes that do not turn with the Earth. They come with `add-planet-model`.

## What differs here

JSBSim rounds what it converts with. The largest difference is 8.8e-6 in the density at sea level, and all forces of the air have it. The other differences are smaller than 1e-5, unless two forces nearly cancel. The script therefore allows 2e-5 relative; the largest difference found was 1.2e-5, in `accelerations/wdot-ft_sec2`.
