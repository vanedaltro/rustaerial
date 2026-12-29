# Tasks

## 1. Files

- [ ] 1.1 Read STL, OBJ and glTF, and verify size and part names with public files
- [ ] 1.2 Try `rustscape-step` on 20 STEP files from several CAD programs, compare volumes with those the programs report, and list what is missing
- [ ] 1.3 Connect the STEP reader with assemblies, names and colours, add what is missing in rustscape, and verify volumes

## 2. Model

- [ ] 2.1 Implement mass properties and mesh checks, and verify against closed forms
- [ ] 2.2 Implement convex pieces, and verify limits and distances
- [ ] 2.3 Implement suggestions for rotors and hinges from its frames and proposed joints, and verify on five public drones
- [ ] 2.4 Draft drag areas, and compare them with published data for one drone

## 3. Interfaces

- [ ] 3.1 Add `rustaerial import` with a settings file for repeated imports, and verify that a second run gives the same model
- [ ] 3.2 Add the guided import to the app, and time a new user from STEP to hover
