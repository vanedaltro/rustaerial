# Air and wind of JSBSim

What JSBSim does with wind, turbulence and weather, in our own words. Observed with JSBSim 1.3.3, and read in `src/models/atmosphere` and `src/models/FGAtmosphere.cpp` at commit `66f7fafc` (tag `v1.3.3`). "Observed" means that an experiment with the program showed it; the rest is only read.

## Wind

There is one wind for the whole aircraft. It is the sum of four parts with the axes north, east and down, in ft/s:

| Part | Names |
|---|---|
| Steady wind | `atmosphere/wind-north-fps` and so on. `wind-mag-fps` and `psiw-rad` are the same as a speed and a direction |
| Constant gust | `atmosphere/gust-north-fps` and so on |
| Cosine gust | `atmosphere/cosine-gust/...` |
| Turbulence | `atmosphere/turb-north-fps` and so on |

`total-wind-north-fps` and so on are the sum. `psiw-rad` is where the wind goes to, not where it comes from. A speed without a direction blows to the north, and a speed of zero also stops the vertical part.

Turbulence also turns the air: `p-turb-rad_sec`, `q-` and `r-`. This turning is taken from the turning of the body before the aerodynamics see it, as `velocities/p-aero-rad_sec`. The equations of motion keep the real one.

## Turbulence

`atmosphere/turb-type` has these numbers (observed):

| Number | Name | What it does |
|---|---|---|
| 0 | none | nothing |
| 1 | standard | nothing, it is not written |
| 2 | Culp | up and down gusts with a rhythm and random spikes |
| 3 | Milspec | Dryden turbulence of MIL-F-8785C. It is the one without other orders |
| 4 | Tustin | the same spectrum with other filters |

Other numbers give nothing.

Types 3 and 4 are off until `turbulence/milspec/severity` is above 0 (observed). It goes to 7, from light to severe. `turbulence/milspec/windspeed_at_20ft_AGL-fps` gives the strength near the ground.

- Below 1,000 ft, lengths and strengths follow the height and the wind at 20 ft. Heights below 10 ft count as 10 ft. Above 2,000 ft, the lengths are 1,750 ft, and the strength comes from the curves of probability in figure 7 of the specification, by height and severity. Between them, everything is mixed in proportion. The height is that above sea level.
- The airspeed of the filters leaves the turbulence out. Without airspeed there is no turbulence.
- A wing span of 0 counts as 30 ft.
- The filters are those of J. Yeager, *Implementation and Testing of Turbulence Models for the F18-HARV Simulation*, NASA CR-1998-206937: equations 30 to 35 for type 3, and 18 to 26 for type 4. They begin at zero, so the first seconds are too calm.
- Across the path and upward, type 3 has the filter of the gusts along the path with half of the length, where the spectrum needs a filter of second order. Long waves are right, and short ones have a third more power (observed, for steps from 1/60 s to 1/480 s). So pitch and yaw are about 13 % stronger than those of type 4. Type 4 follows the spectrum.
- The strength of `p-turb-rad_sec` comes from Yeager's formula 1.9 σ / √(L b), with the strength σ and length L of the vertical gusts and the span b. It is that of the specification for the lengths high up. At 300 ft it is a third stronger than the spectrum there (observed).
- The part along the wind and the part across it turn with the direction of the steady wind.

Type 2 uses `turb-gain` from 0 to 1, `turb-rate` from 0 to 30 and `turb-rhythmicity` from 0 to 1. A sine is mixed with random spikes, up and down. They decay by a tenth in each step, so they depend on the length of a step. The next one comes after 0.21 to 1.21 s, each pause as likely as the others, and its strength is as evenly spread (observed). The first step of a spike has another strength than the rest of it. The vertical wind stays within 40 ft/s, and becomes weaker below three wing spans. The wind to the sides has a speed of 1 ft/s and turns with the spikes, which also roll the air.

Random numbers come from `simulation/randomseed`. Ours are others, so turbulence can be compared by its strength and its spectrum, and not by its values.

## Cosine gust

It rises as half a cosine, stays, and falls. The names below `atmosphere/cosine-gust/` can only be written: `startup-duration-sec`, `steady-duration-sec`, `end-duration-sec`, `magnitude-ft_sec`, the direction `X-`, `Y-` and `Z-velocity-ft_sec`, of which only the ratio counts, `frame`, and `start`.

`frame` says which axes the direction has (observed): 1 those of the body, 2 those of the flow, 3 north, east and down. Any other number gives no gust. Body axes are those at the moment when the gust starts, and the gust does not turn with the aircraft afterwards. The time begins at 0 in the first step of the gust, so after n steps it is n - 1 steps old. The last step is the last one that ends before the gust does: a step that reaches beyond the end has no gust at all, however strong it still was, and a gust that is shorter than a step never blows (observed). The flow is that of the step before, and includes the constant gust (observed). A rise of 0 s gives no number.

## Downburst

`atmosphere/updownburst/number-of-cells` can be set. In 1.3.3 no part of the program uses these cells, so there is nothing to compare with, and no model to copy.

## Weather

The standard atmosphere of 1976, with changes. Most of this is observed, with the aircraft `brick` of this repository at altitudes from -300 m to 90 km.

| Name | Meaning |
|---|---|
| `delta-T` | How much warmer it is at every altitude, in degrees Rankine |
| `SL-graded-delta-T` | How much warmer it is at sea level. It fades out in a line, and is zero at a geopotential altitude of 91 km. Written, it is the difference at sea level; read, it is that divided by 298,556 ft |
| `P-sl-psf` | The pressure at sea level |
| `RH`, `dew-point-R`, `vapor-pressure-psf`, `vapor-fraction-ppm` | Four ways to give the humidity |
| `saturated-vapor-pressure-psf` | The most that the air can hold |
| `T-sl-R`, `rho-sl-slugs_ft3`, `a-sl-fps` | At sea level, with the changes of temperature and pressure |
| `theta`, `delta`, `sigma`, `a-ratio` | Temperature, pressure, density and speed of sound as shares of those at sea level on the same day, not on a standard day |
| `density-altitude`, `pressure-altitude` | The geometric altitude at which the standard has this density or pressure. Below the sea they go on with the lowest layer |
| `override/temperature`, `pressure`, `density` | If they exist, they replace the value |

The pressure is computed again from the sea up with the changed temperatures, by the same equations 33a and 33b of the standard, so a warm day has more pressure at altitude. The vapour has no part in this.

What is kept of the humidity is the mixing ratio *f*, the mass of vapour for each mass of dry air.

- The pressure of the vapour is *e = p f / (f + e0)* with *e0* = 18.016 / 28.9645, the ratio of the molecular weights.
- The saturation follows the Magnus formula with the numbers of D. Sonntag (1990), *e = 611.2 Pa exp(17.62 t / (243.12 + t))*, *t* in degrees Celsius. The dew point is its inverse. `RH` is the share of it in percent.
- Humid air has the gas constant of dry air times *(1 + f / e0) / (1 + f)*. So it is lighter, and sound is faster in it. The ratio of the specific heats stays 1.4, and the viscosity that of dry air.
- *f* is limited by saturation, and by the largest humidity that was measured at each altitude, which the document of the standard gives. Found by asking for too much on a day that is 139 K too warm, in parts per million over the geopotential altitude in km, linear between them:

| 0 | 1 | 2 | 4 | 6 | 8 | 10 | 12 | 14 | 16 and above |
|---|---|---|---|---|---|---|---|---|---|
| 35,000 | 31,000 | 28,000 | 22,000 | 8,900 | 4,700 | 1,300 | 230 | 48 | 38 |

- These limits change *f* for good: an aircraft that climbs and comes back finds drier air than before.
- When the humidity is set, the largest one is that at the pressure altitude. In the steps afterwards it is that at the real altitude.
- So air that is nearly full of vapour, on a day with a low pressure at sea level, keeps less of it than the air there can hold. At 1,700 m on a day with 960.7 hPa and 27.7 K too warm, JSBSim keeps 28,052 of 30,000 parts per million. Its density is then 4.8e-4 higher than ours, and its speed of sound 2.4e-4 lower (observed).
- `RH` set in the same moment as `delta-T` still refers to the temperature before.

Its molecular weight of air is 28.9645 and that of the printed standard 28.9644. So for the same pressure at sea level its density there is higher by 3.5e-6, and its pressure falls faster, by the same share of its logarithm (observed on 11 days; nothing above 1e-7 is left when this is taken into account). High up on a cold day that becomes 6e-5. Without other orders, its pressure at sea level is also higher than 101,325 Pa by 5.4e-6, so that its density there is higher by 9e-6 in all.

Published aircraft use `density-altitude` in most of their tables for engines, and read pressure, density and temperature.

## What is different here

- The wind can differ from place to place, and each rotor has the wind at its centre. An aircraft with tables has one wind, at its centre of mass. Where the wind differs along its wing, `p-aero-rad_sec` and `r-aero-rad_sec` also have the turning that fits it best.
- `wind-north-fps` and so on are the steady wind at the reference height of a profile. JSBSim has no profiles.
- Our humidity has the same limits, but they do not change *f*: air that was dry up high is humid again further down.
- `SL-graded-delta-T` is read as it was written. `RH`, `dew-point-R` and `vapor-pressure-psf` can only be read; `vapor-fraction-ppm` sets the humidity, and so does `humidity` of `<atmosphere>`.
- Temperatures are limited to differences of 90 K, each for `delta-T` and `SL-graded-delta-T`, and the pressure at sea level to between 1 and 10,000 hPa.
- The pressure at sea level can also change from place to place. JSBSim has nothing like it.
