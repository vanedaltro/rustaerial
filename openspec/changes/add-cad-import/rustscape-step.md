# What `rustscape-step` can and cannot do

Tried at commit `4493996bbcbf7c14968573f35c75cf5e0c133c3d` on 31 December 2026, with 63 public STEP files from SolidWorks, Fusion 360, Inventor, Onshape, CATIA V5, Creo and Pro/ENGINEER, NX, Solid Edge, I-DEAS, CoCreate, FreeCAD, Open CASCADE and some small programs. The files are not in this repository, because most have another licence or none. [step-files.csv](step-files.csv) has the result of each, with its SHA-256 and address. `rustscape` as the address means that `crates/rustscape-step/tests/files/fetch.sh` of rustscape fetches it.

## Result

- **60 of 63 files are read.** The other three have no solids.
- **56 of these 60 give a mass for all solids.** 55 can be compared with Open CASCADE 8.0.1, an independent kernel, which was installed only for this: 41 agree within 1e-6, 48 within 1e-5 and all within 1.5e-4.
- **13 files state their volume** through the program that wrote them. 12 are read, and all agree within 6.5e-5 (`nist_ftc_07`; there Open CASCADE agrees with the program and we do not, so the difference is ours). Fewer than 20 with a stated volume were found, which is why Open CASCADE was used for the rest.
- Mass, centre and inertia of whole assemblies, as written by the import and read by MuJoCo 4.2.0, were compared with Open CASCADE for six files and agree within 5e-5 of the largest value.
- **Triangles are less exact than surfaces:** their volume differs by up to 2.8 percent (`occ-11752.stp`). So mass comes from the surfaces, and from triangles only where the surfaces fail.
- Most files take less than two seconds. The slowest are `source-two.step` with 16 s and `emax.step` (75 MB) with 6 s, on an Apple M2 that was busy with other work.

## What is missing

Each is handled with a message or a note that names the part. None stops the work on `add-cad-import`. The numbers are in the order of use for this project.

| # | File | What is missing | What would be needed |
|---|---|---|---|
| 1 | `source-two.step` (Fusion 360) | 12 of 34 solids, all M3 screws with modelled threads, need more than 200 million steps. More than a minute did not suffice either | Cheaper faces with helical edges |
| 2 | `podracer.step` face #42182, `juno2.step` face #17365 (Fusion 360) | Mass is found, but there are no triangles at any deviation that was tried: "its edges cross each other" on a spline surface. The part stays invisible and without contact | Trimming of spline surfaces that endures edges which nearly touch |
| 3 | `rebot-cover.step` face #2788, an extruded curve (Creo); `emax.step`, 12 windings, for example face #255791, a spline surface (SolidWorks 2013) | Neither mass nor triangles: "its edges do not enclose it". Open CASCADE reads both files | Edges that cross the seam or have small gaps on these surfaces |
| 4 | `source-v.step` (SolidWorks 2017), `splinecage.stp`; also parts of `modular-frame.step`, `modular-all.step` and four NIST files | `SHELL_BASED_SURFACE_MODEL` is left out, and a file with nothing else is refused | Take closed shells as solids, and give the triangles of open ones |
| 5 | `cf-shield.step`, solid `Fillet13` (SolidWorks 2010) | No exact mass, because its error of 0.11 percent is above the limit of 0.1. We take the mass of the triangles, with a note | Give the value together with its error, and let the caller decide |
| 6 | `modular-frame.step`, `modular-all.step` (Onshape, AP242) | `TESSELLATED_SHELL` is left out | Read it as triangles |
| 7 | All | The volume that a file states cannot be asked for, although it would find errors | A function that gives stated properties |
| 8 | Seen in the code, in no file | One unknown surface makes the whole file an error | An error for that solid only |
| 9 | Seen in the code | A solid that fails hides the frames on holes and faces of its whole part, and joints are only proposed between parts, not between solids of one part | Frames for each solid |
| 10 | None | Compressed files (`.stpZ`) are refused; we ask to unpack them | Not needed |

`nist-properties.step` has only properties and no geometry, so it is refused rightly.

`as1-pe.stp` says inches for a bracket that then is 5 m long. The reader follows the file. It is a good test for a warning about the size.

## Cost

| | |
|---|---|
| Crates | 9 new in `Cargo.lock`: `rustscape-step`, `-multibody`, `-ir`, `-lang`, `-units`, `-waves`, `spade`, `robust`, and `rustaerial-cad` itself |
| Clean release build of a small program with it | 41 s, or 177 s of processor time, on an Apple M2 with 8 cores |
| Size of that program | 1.06 MB without symbols; an empty one has 0.35 MB |
| Licences | All on the list in `deny.toml`. `cargo deny check` passes without a change to it |
| Lowest Rust | 1.98 for `rustscape-step`; ours is 1.99 |
| Other software | None. Open CASCADE for Python takes 959 MB |

**Decision:** use it, always built in. It reads what drone builders export, its volumes agree with those of the CAD programs, and what it lacks concerns few files, for which triangles (STL, OBJ, glTF) remain.
