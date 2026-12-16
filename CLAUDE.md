# CLAUDE.md

## What this is

MATLAB code for "Constrained Motion Planning of a Cable-Driven Soft Robot With Compressible
Curvature Modeling" (Lai, Lu, Zhao, Chu; IEEE RA-L 7(2), 2022). A two-segment cable-driven soft
continuum robot (3 cables per segment, plus a base insertion/translation `d`) is modelled with
piecewise constant curvature extended with *compressible* curvature length: the axial stiffness
and the (Poisson-shrinking) cross-section radii depend on the cable forces. Motion planning is a
per-via-point constrained optimisation (fmincon) of the 6 cable tensions + `d` that tracks a tip
trajectory while holding a set tip orientation (constraint 1) or avoiding an obstacle
(constraint 2, `manipulator.m`, commented out in `opt.m`).

## Files

- `opt.m` - main script: builds a via-point trajectory (figure-8 active; O, oval, spiral, 7-star,
  square commented out), sets the tip orientation `var = 20` deg (ZYZ of `rotz(20)`), solves
  `fmincon` per via-point (bounds `lb`/`ub`, linear `A*x <= b`), animates with `drawAnimation`,
  and plots tracking errors (figure 2) and orientation deviation (figure 7).
- `fwk.m` - forward kinematics cable forces -> tip position; `fwkeul_alpha/beta/gamma.m` - tip
  ZYX Euler angles from the same model.
- `manipulator.m` - body/obstacle distance for the collision constraint.
- `drawAnimation.m` - 3-D drawing of the robot for one actuation vector; `verify_fig_7.m` draws one pose.
- `compute_r_o_r_i.m`, `*.mlx` - symbolic derivations (Symbolic Toolbox / live scripts; not run).
- `depth_cam_obsv.m` - RealSense D435 + Computer Vision Toolbox observation code (needs hardware).
- `ral_supp.pdf` - supplementary material.

## Dependencies

MATLAB R2017a+ with Optimization Toolbox (`fmincon`, `optimoptions`) and a toolbox providing
`rotx/roty/rotz` (degrees) and `rotm2eul` (Robotics System Toolbox).

## Docker (replication)

Runs under GNU Octave 8.4 (Ubuntu 24.04) with the upstream files unchanged; shims in
`docker/octave_shims/`:

- `fmincon.m` -> Octave `sqp` (bounds, linear inequalities/equalities; finite-difference BFGS-SQP,
  not MATLAB's interior-point),
- `rotx/roty/rotz.m`, `rotm2eul.m` (ZYX and ZYZ with MATLAB's conventions and singularity handling),
- `optimoptions.m` (stores options), `camproj.m` (no-op),
- `plot3.m` (converts MATLAB-style string colours such as `'[0, 0.4470, 0.7410]'` to RGB and
  forwards to Octave's plot3, copied at runtime by the demo as `__octave_plot3__`).

`docker/demo/run_demo.m` runs `opt.m` headless (gnuplot toolkit, invisible figures), then
re-evaluates the solution with `fwk.m`/`fwkeul_*.m`, prints tip position and orientation errors,
writes `actuation_x.csv`, `tip_fwk.csv` and figure PNGs to `$DEMO_OUT` (default `/out`), and ends
with `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain -t osrr/samlaipolyu__ncc_motion_planning:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_nccmp \
    -v "$PWD/out:/out" osrr/samlaipolyu__ncc_motion_planning:demo
```

CPU only; the full run takes a few minutes (about 90 s of optimisation for 121 via-points plus
the two animation passes).
