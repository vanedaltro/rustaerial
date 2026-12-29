# Design

## Context

JSBSim offers five turbulence settings, a cosine gust and downburst cells. It applies one wind to the whole aircraft. For a VTOL near a building, the wind differs between the rotors.

## Goals / Non-Goals

**Goals:**

- Published turbulence spectra, repeatable for each copy.

**Non-Goals:**

- Computing air flow around buildings; results from other programs can be read.

## Decisions

- **Wind is a function of position and time.** Uniform wind is the simple case and costs nothing extra.
- **Dryden turbulence by the military specification is the default,** with JSBSim's other models available by their numbers.
- **Von Kármán turbulence as an addition,** approximated by filters.
- **Turbulence for hovering uses the wind speed instead of the airspeed,** because the usual filters stop working at zero airspeed.
- **Wind files are a regular grid in space, optionally over time.**

## Risks / Trade-offs

- [Military models are meant for larger aircraft at speed] → the documentation states the range of each model.
