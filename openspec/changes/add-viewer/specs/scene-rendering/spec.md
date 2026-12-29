# Spec Delta

## Purpose

Draws worlds and vehicles for people and for cameras.

## ADDED Requirements

### Requirement: Scene content
The renderer SHALL draw all shapes, meshes, height fields, materials, textures, lights and cameras of a model.

#### Scenario: Reference pictures
- **WHEN** the reference scenes are drawn on each platform
- **THEN** they match the stored pictures within the stated difference

### Requirement: Without a window
The renderer SHALL work on a machine without a display.

#### Scenario: Server
- **WHEN** a picture is requested on a server without a display
- **THEN** it is written to a file

### Requirement: Camera images
Simulated cameras SHALL give colour, depth and segmentation images for each copy.

#### Scenario: Depth of a wall
- **WHEN** a camera faces a wall 2 m away
- **THEN** the depth at the centre is 2 m within 1 mm
