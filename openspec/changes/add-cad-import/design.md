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

- **STEP by `rustscape-step`,** as a git dependency at a fixed commit, and always built in. OpenCASCADE would add a large C++ library under the LGPL. It was tried with 63 files from more than ten CAD programs; [rustscape-step.md](rustscape-step.md) has the results, the cost and what is missing.
- **`rustscape-multibody` reads STL and gives mass properties of triangles.** `rustscape-step` needs it anyway.
- **The steps are functions with plain data between them:** file, assembly, suggestions, plan, files in memory, files on the disk. Guesses are stored in the same settings as decisions and have no effect until they are confirmed.
- **Its frames on holes and its proposed joints feed the suggestions** for motors and hinges.
- **Assembly structure is kept:** parts become bodies or fixed shapes, and names carry over.
- **Mass from density per part, or from a weighed mass** that scales it. A weighed mass is usually more reliable.
- **Meshes are repaired only where their shape stays the same:** corners that almost meet, triangles that are there twice or face the wrong way, and corners on the edges of others. Each repair is said. Holes are never filled. For an open part, the user chooses its convex hull, or the thickness of its walls.
- **Joints make bodies.** Each confirmed joint gets a body with the parts that it moves. An import does not know what drives a joint, so none has an actuator, which is said.
- **glTF is turned from y up to z up,** as Blender does. Its lengths are in m by definition, but the unit can be replaced, because some programs ignore that.
- **Rotors are found by looking for thin round parts and motor holes,** and are always confirmed by the user.
- **Collision by convex pieces with a limit on their number.** Detailed meshes stay for display.
- **A part is cut into pieces and joined again.** Planes cut it where the hulls get smallest, and pairs are joined whose common hull sticks out least. A box, cylinder, capsule or sphere replaces a hull if it fits. The error is measured on the original triangles with an upper bound, so it is too large rather than too small. The default is 16 pieces and 2 mm; if they do not reach it, a note says how far off they are, and whether more pieces can help. What lies in one plane, such as the end of a tube, is measured as the box that it gets, because that can cover a hole.
- **The corners of a hull are rounded to one step,** the one that the largest number in a mesh file has. The search for a hull is only exact for such numbers. Without it, corners that sine and cosine put 1e-18 beside an axis made hulls that left out other corners.
- **A surface that goes through itself is said and not repaired.** Its volume depends on what was meant. The search looks at a fixed number of triangles, so it ends at the same place on every computer.
- **Rotors are found by propellers, then motors, then motor holes.** Names count most, then twisted equal blades, then round parts or four holes around a middle. Twisted blades show the direction of turning; flat ones do not, so neighbours are taken to turn against each other. Without a propeller, the diameter is what fits between the rotors, with low confidence.
- **Blades of their own are one propeller** if all in a part that is called propeller, or all around one hub or motor that are called so, go from near the same axis to the same distance on different sides. They are measured together. A blade alone looks like a propeller of half the size beside the right place.
- **A propeller belongs to one rotor:** the one that names it, or else the nearest whose circle it is in. So two on one axis do not count twice.
- **Hinges come only from the proposed joints** that are not screws, not on the axis of a rotor and not one of several pins between the same parts. Slides are never suggested, because no proposed one in the public files that were tried was clearly one.
- **Drag areas are shadows with cd = 1.1.** This is between a cube (1.05) and a plate (1.17) in Hoerner's *Fluid-Dynamic Drag*. For the 3DR Iris it gives 0.0215 m² ahead. NASA measured 0.017 to 0.022 m² on the similar Iris+ (Russell and others, AHS Forum 72, 2016, figure 30, read from the plot).

- **A vehicle has at most 2048 shapes for contact.** A public car with 200 detailed parts would have had 3200, which the engine refuses. With many parts, each gets fewer, and a note says so.
- **Contact keeps the softness that MuJoCo has by default.** The drawing says nothing about it, and a harder one would need shorter steps.
- **The settings are the only thing that is decided.** The command fills them in from options, the app from fields, and both write them beside the model. So neither can do something that the other cannot repeat. The app shows lengths in mm and masses in g.
- **The app shows the parts as bodies on one free body** that nobody simulates. When up or front change, only its pose does, and the same renderer, camera and way to click serve as for a model.
- **A draft follows each change.** It has the mass and the balance but no shapes for contact, which are the slow part. Everything slow has a thread, the newest wish wins, and what is not wanted any more is stopped.
- **The loader warned about hollow meshes too often.** Rays here meet the hull of a mesh, which is said if a sensor sends rays. Meshes on the body of the sensor itself are never met, so they give no warning any more. Every import with a rangefinder had one.

## Risks / Trade-offs

- [Meshes with holes give a wrong volume] → they are detected and reported, and the convex hull is offered.
- [Some CAD files use surfaces that the reader does not know] → 20 files from several CAD programs are tried first; meshes remain as the other way in.
- [`rustscape-step` promises no stable interface] → a fixed commit, used only by the CAD crate.
- [STL has no units] → the size is shown and the user confirms it.
