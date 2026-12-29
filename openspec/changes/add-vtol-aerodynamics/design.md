# Design

## Context

Tables for a whole aircraft exist only for a few vehicles and rarely cover transition. Strip and blade-element methods need only the section and shape, are fast, and are well understood. JSBSim's helicopter rotor covers flapping and inflow lag, but not wash on other parts.

## Goals / Non-Goals

**Goals:**

- Reasonable results from shape alone, better ones with measured data.
- Cheap enough for learning.

**Non-Goals:**

- Flow simulation, blade flexibility, noise.

## Decisions

- **Strips with section data for all angles.** Data up to stall is extended by a published flat-plate method. Each strip uses its local flow, including rotation, wash and gusts.
- **Finite span by a lifting-line correction, solved once per step from the last value.** A full solution at each step is too slow.
- **Unsteady stall as an option,** off by default.
- **Blade elements with momentum theory and dynamic inflow after Pitt and Peters.** Coefficients can be computed in advance as tables, which gives nearly the same result at the price of a lookup.
- **Published empirical models for ground effect and the vortex ring state,** each cited and each with its own switch.
- **Rotor wash as a contracting, bending tube** that adds velocity to the strips it meets.
- **Helicopter controls (collective, cyclic, flapping) use the same rotor model.**

## Risks / Trade-offs

- [Little public data for transition] → components are compared separately with wind-tunnel data, and complete vehicles are marked by what was checked.
- [Many effects at once are hard to debug] → each has a switch and an overlay in the app.
