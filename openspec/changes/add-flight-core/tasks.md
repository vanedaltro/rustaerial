# Tasks

## 1. Foundations

- [ ] 1.1 Implement the number trait, spatial algebra, quaternions and frames, and verify against published examples in 32 and 64 bit
- [ ] 1.2 Implement the compiled model and the field-by-field state, and verify that 1,000 copies equal 1,000 single runs

## 2. Dynamics

- [ ] 2.1 Implement the articulated-body algorithm with all joint types, and verify against MuJoCo on random trees of up to 20 bodies
- [ ] 2.2 Implement the shorter path for a single free body, and verify that it agrees with the general one
- [ ] 2.3 Implement the three integrators, and verify their order of accuracy by halving the step
- [ ] 2.4 Implement changing mass and forces at points, and verify momentum balance

## 3. Air

- [ ] 3.1 Implement the standard atmosphere and constant wind, and verify against the published table
- [ ] 3.2 Implement both fluid models, and verify against MuJoCo

## 4. Running

- [ ] 4.1 Implement save and restore, seeds and per-copy failure reports, and verify repeatability across thread counts
- [ ] 4.2 Add benchmarks for a free body and a 10-body tree, alone and in batches, and publish the results with the machine used
