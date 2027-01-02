"""Turbulence: its strength and its spectrum, since the random numbers are others.

An aircraft that no force reaches flies straight on in both programs, some times for 1,000 seconds,
and the script compares how strongly the air moves and turns around it. Chance makes both differ, by
an amount that follows from the spectrum: what is allowed is five standard errors, which happens by
chance once in two million times. To this it adds a share for what is not the same in the two.
"""

import numpy as np

# All in feet, as JSBSim has it. This is near the ground, where the wind at 20 ft counts.
HEIGHT = 300.0
WIND = 30.0
SPEED = 400.0
RATE = 120
SECONDS = 1000
RECORDS = 8
SPAN = 32.8

TURNING = [f"atmosphere/{axis}-turb-rad_sec" for axis in "pqr"]
NAMES = [f"atmosphere/turb-{axis}-fps" for axis in ("north", "east", "down")] + TURNING

AIRCRAFT = f"""<?xml version="1.0"?>
<fdm_config name="stone" version="2.0" release="ALPHA">
  <metrics>
    <wingarea unit="FT2"> 100 </wingarea>
    <wingspan unit="FT"> {SPAN} </wingspan>
    <chord unit="FT"> 3 </chord>
    <location name="AERORP" unit="IN"> <x> 0 </x> <y> 0 </y> <z> 0 </z> </location>
  </metrics>
  <mass_balance>
    <ixx unit="SLUG*FT2"> 1000 </ixx>
    <iyy unit="SLUG*FT2"> 1000 </iyy>
    <izz unit="SLUG*FT2"> 1000 </izz>
    <emptywt unit="LBS"> 2000 </emptywt>
    <location name="CG" unit="IN"> <x> 0 </x> <y> 0 </y> <z> 0 </z> </location>
  </mass_balance>
  <ground_reactions/>
  <aerodynamics>
    <axis name="DRAG"> <function name="aero/none"> <value> 0 </value> </function> </axis>
  </aerodynamics>
</fdm_config>
"""
MILSPEC = "atmosphere/turbulence/milspec"
ELEMENT = '<turbulence wind_speed="1"/>'
SETTINGS = {
    f"{MILSPEC}/windspeed_at_20ft_AGL-fps": WIND,
    f"{MILSPEC}/severity": 3.0,
    "atmosphere/turb-gain": 0.8,
    "atmosphere/turb-rate": 10.0,
    "atmosphere/turb-rhythmicity": 0.3,
}
# The models by their numbers. 3 and 4 are one here.
CULP, MIL, TUSTIN = 2, 3, 4

# The lengths of the turbulence at this height in the specification.
LEVEL = HEIGHT / (0.177 + 0.000823 * HEIGHT) ** 1.2
LENGTHS = [LEVEL, LEVEL, HEIGHT]
# Waves of two decades, as wave numbers times each length.
WAVES = [10 ** (step / 4) for step in range(-2, 7)]


def roll_ratio():
    """How strong our roll is, as a share of JSBSim's.

    Ours has the spectrum of the specification. JSBSim has the strength that Yeager's report gives,
    for lengths as they are high up, where both are the same within 2 %.
    """
    length = np.pi * HEIGHT / (4 * SPAN)
    specified = np.pi / 2 * 0.8 * length ** (1 / 3) * np.pi / (4 * SPAN * HEIGHT)
    return np.sqrt(specified) / (1.9 / np.sqrt(HEIGHT * SPAN))


def simpler(wave):
    """The power of JSBSim's number 3 across the path and upward, as a share of the spectrum.

    Its filter has one order where the spectrum needs two: that of the gusts along the path, for
    half of the length. This is right for long waves, and a third too much for short ones.
    """
    return (1 + wave**2) ** 2 / (1 + 3 * wave**2) / (1 + wave**2 / 4)


def simpler_turning(length, size):
    """How much stronger the turning is that follows from it, for a filter of this size."""
    numbers = (np.arange(200_000) + 0.5) * np.pi * RATE / SPEED / 200_000
    waves = numbers * length
    spectrum = (1 + 3 * waves**2) / (1 + waves**2) ** 2
    slope = spectrum * numbers**2 / (1 + (size * numbers) ** 2)
    return np.sqrt(np.sum(slope * simpler(waves)) / np.sum(slope))


def power(record, frequency):
    """The mean power at a frequency in radians for each sample, and how many pieces gave it.

    Each piece has four waves, which fade in and out.
    """
    size = round(4 * 2 * np.pi / frequency)
    pieces = record[: len(record) // size * size].reshape(-1, size)
    place = np.arange(size)
    window = 0.5 - 0.5 * np.cos(2 * np.pi * place / size)
    sums = pieces @ (window * np.exp(-1j * frequency * place))
    return np.mean(np.abs(sums) ** 2) / np.sum(window**2), len(pieces)


def strengths(kind, ours, theirs):
    """Yields what is compared, the ratio of ours and how far it may be from one."""
    length = RECORDS * SECONDS * SPEED
    for axis, name in enumerate(NAMES):
        own, other = (np.sqrt(np.mean(records[..., axis] ** 2)) for records in (ours, theirs))
        if kind == CULP:
            # It has no pitch and yaw. Its spikes come every 0.71 s, and the mean square of so many
            # has an error of 0.8 %. The wind to the sides is a wave of them.
            if axis < 4:
                yield name, own / other, 0.04
            continue
        size = LENGTHS[axis] if axis < 3 else SPAN
        # The strength has half the error of its square, and both programs have one.
        error = np.sqrt(2 * size / length) / 2 * np.sqrt(2)
        if axis < 3:
            yield name, own / other, 5 * error + 0.01
        else:
            sizes = {4: 4 * SPAN / np.pi, 5: 3 * SPAN / np.pi}
            known = roll_ratio() if axis == 3 else 1.0
            if kind == MIL and axis > 3:
                known = 1 / simpler_turning(HEIGHT if axis == 4 else LEVEL, sizes[axis])
            # These waves are so short that it counts how JSBSim makes its filters. A step is 8 % of
            # the size in number 3, whose filters have an error of half of that. Those of number 4
            # lose some of the shortest waves.
            yield name, own / other / known, 5 * error + (0.05 if kind == MIL else 0.03)


def spectra(kind, ours, theirs):
    """The same for the spectrum, with the worst wave of each axis."""
    for axis, size in enumerate(LENGTHS):
        found = []
        for wave in WAVES:
            frequency = wave / size * SPEED / RATE
            sums = [[power(row[:, axis], frequency) for row in rows] for rows in (ours, theirs)]
            own, other = (np.mean([mean for mean, _ in rows]) for rows in sums)
            pieces = sum(count for _, count in sums[0])
            allowed = 5 * np.sqrt(2 / pieces) + 0.05
            known = 1 / simpler(wave) if kind == MIL and axis else 1.0
            found.append((f"power of {NAMES[axis]} at {wave:.2f}", own / other / known, allowed))
        yield max(found, key=lambda one: abs(np.log(one[1])) / one[2])


def compare(kind, ours, theirs):
    """Takes records of both, with an axis for each of NAMES. Returns whether they are alike."""
    rows = [*strengths(kind, ours, theirs)]
    if kind != CULP:
        rows += spectra(kind, ours, theirs)
    # What is known to differ is taken out of these.
    is_good = True
    for name, ratio, allowed in rows:
        is_close = abs(np.log(ratio)) <= allowed
        is_good &= bool(is_close)
        print(f"  {'' if is_close else 'WRONG '}{name}: {ratio - 1:+.1%} ({allowed:.1%} allowed)")
    return is_good
