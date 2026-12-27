# ADR 0007: Lumped RC thermal model instead of FEM

Status: Accepted

## Context
The twin must predict temperatures with uncertainty bands, run faster than real time on a
laptop, and be calibrated from a few sensors. A finite element model would be slower and
need far more geometry and material data than the rig can supply.

## Decision
Use a lumped RC network (about 8 to 15 nodes) with an implicit BDF solver from SciPy. Use
parameter ensembles for 90 % bands. Use Elmer FEM only as an offline check, not in the loop.

## Consequences
- Fast predictions and simple calibration; the node graph is shared with the 3D view.
- Spatial detail inside a node is lost; the offline FEM check tests whether that matters.
- The twin states whether it runs in `orbit` or `lab` environment (plan section 1).
