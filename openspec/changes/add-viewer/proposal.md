# Proposal

## Why

People find mistakes in models and policies by watching them. Images from simulated cameras need the same renderer.

## What Changes

- Add a renderer that draws scenes into images, with or without a window.
- Add a desktop app with 3D view, model tree, plots, time bar and controls.
- Show forces, wind, contacts, trails and frames.
- Provide colour, depth and segmentation images for learning.

## Capabilities

### New Capabilities

- `scene-rendering`: drawing scenes into images
- `desktop-app`: the graphical program

### Modified Capabilities

None.

## Impact

New crates `rustaerial-render` and `rustaerial-studio`.
