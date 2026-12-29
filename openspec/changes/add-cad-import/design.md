# Design

## Context

STL, OBJ and glTF are meshes and easy to read. STEP holds exact surfaces and must be turned into meshes. `rustscape-step`, from our own project rustscape, already does this in Rust alone: it reads assemblies with names and colours, computes mass and inertia from the exact surfaces, makes closed triangle meshes, finds holes and faces, and proposes joints. Its documentation names the limits: a solid with an unknown surface makes the whole file an error, and compressed files are not read.

## Goals / Non-Goals

**Goals:**

- A quadcopter from STEP to hover in under ten minutes.
- Every guess is visible and can be changed.

**Non-Goals:**

- Wings, which `add-vtol-aerodynamics` adds to the import; editing CAD, flow simulation, native formats of CAD programs.

## Decisions

- **STEP by `rustscape-step`,** as a git dependency at a fixed commit, and always built in. OpenCASCADE would add a large C++ library under the LGPL. What our test files need and the reader lacks is added in rustscape, so both projects gain.
- **Its frames on holes and its proposed joints feed the suggestions** for motors and hinges.
- **Assembly structure is kept:** parts become bodies or fixed shapes, and names carry over.
- **Mass from density per part, or from a weighed mass** that scales it. A weighed mass is usually more reliable.
- **Rotors are found by looking for thin round parts and motor holes,** and are always confirmed by the user.
- **Collision by convex pieces with a limit on their number.** Detailed meshes stay for display.

## Risks / Trade-offs

- [Meshes with holes give a wrong volume] → they are detected and reported, and the convex hull is offered.
- [Some CAD files use surfaces that the reader does not know] → 20 files from several CAD programs are tried first; meshes remain as the other way in.
- [`rustscape-step` promises no stable interface] → a fixed commit, used only by the CAD crate.
- [STL has no units] → the size is shown and the user confirms it.
