# ALICE

ALICE is a 23-actuator wheeled companion robot with two articulated legs, two arms, a parallel Stewart neck and active antennas.

![ALICE life modes](cad/exports/gate1_final/alice_6_life_modes_sheet.png)

## Release baseline

- [System requirements v1.1](docs/SRS_v1_1.md) and [kinematic tree](docs/KINEMATIC_TREE.json)
- [Mechanical inspection atlas](cad/exports/gate1_final/alice_12panel_precision_atlas.png) and [Gate 1 hashes](cad/exports/gate1_final/release_sha256.json)
- [Board revisions, power simulations and hardware holds](pcb/GATE2B.md) and [Gate 2 hashes](pcb/exports/gate2_sha256.json)
- [MuJoCo model](rl_training/alice_23dof.xml), [URDF](simulation/alice_23dof.urdf) and [closed-loop SDF](simulation/alice_23dof.sdf)

Gate 2 is verified for virtual integration. Fabrication, energization and load testing remain on hold. The release reports describe what was measured, what was modeled and what still needs bench verification.

The build scripts target the Windows workspace described in the SRS. Use a byte-preserving checkout to verify the release manifests. Private environment files, local tool caches and high-resolution intermediate scene meshes stay outside the repository.
