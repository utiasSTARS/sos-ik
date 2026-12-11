---
venue: ICRA
year: 2020
repo: utiasSTARS__sos-ik
url: https://github.com/utiasSTARS/sos-ik
commit: 6d328d8
paper: Inverse Kinematics for Serial Kinematic Chains via Sum of Squares Optimization
languages: MATLAB
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.m, docker/setup_paths.m, docker/octave_shims/fmincon.m, docker/octave_shims/optimoptions.m, docker/octave_shims/digits.m
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: synthetic (random feasible goals from the paper's seeded experiment scripts)
demo: runs the paper's 2D (6-dof planar) or 3D (10-dof spatial) IK solution-extraction experiment under GNU Octave (Sparse-BSOS relaxation solved with SDPT3, rank-1 solution extraction, local-solver baseline) and prints success statistics
run_command: docker build --progress=plain -t osrr/utiasstars__sos-ik:demo . && docker run --rm --name osrr_sosik -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 osrr/utiasstars__sos-ik:demo
result: success
result_detail: "2D, 100 problems: 96/100 rank-1, SOS-IK reaches 95/100 goals (mean err 2.7e-4), 0 limit violations; 3D paper setting (100 problems): 100/100 rank-1, 95/100 goals, 1 limit violation; default 20-problem run 19/20, RESULT: PASS"
fixes: Sparse_BSOS dependency cloned (pinned 7344fc6) and replacement_files applied; SDPT3 mex built with mkoctfile via stub matrix.h defining MX_API_VER (64-bit mwIndex); mexsmat.c mexCallMATLAB + -> plus; fmincon/optimoptions shims on Octave sqp; no-op digits() shim (Symbolic Toolbox); explicit path order SBSOSv2 before BSOS/SPUT duplicates; demo wall time measured outside the script (SDPT3 resets tic)
image_size: 4.3 GB
build_minutes: 1
work_minutes: 65
date: "2026-12-11"
---

## Summary

sos-ik formulates inverse kinematics of planar and spherical-joint spatial serial chains as a sparse polynomial
program in link-point positions and solves the Sparse-BSOS SDP relaxation with SDPT3, extracting the IK solution
from rank-1 moment matrices. The original is MATLAB R2018b code depending on the external Sparse_BSOS package. The
Docker image runs it unchanged on GNU Octave 9.4 (Sparse_BSOS cloned and patched only for Octave mex
compatibility; `fmincon`, `optimoptions` and `digits` shimmed). The paper's own experiment scripts run headless; in
the 3D paper setting (100 problems, 10 dof) all moment matrices were rank 1 and 95/100 goals were reached within
1e-2, in 2D 95/100. CPU only.

## Repository

- `examples/ik_solution_extraction_experiment_{2d,3d}.m`: paper experiments (2D: 1000 problems, 3D: 100), seeded.
- `utils/SBSOS/`: `Problem` classdef (polynomial constraints), `solveIKSBSOS`, `solver_sbsos` (calls Sparse_BSOS
  `gendata2` + `csol`), sparsity partitions, rank post-processing.
- `utils/local_solver/`: fmincon baselines; `analysis/analyze_sols*.m`: statistics and plots.
- `replacement_files/`: `sdpt3.m`, `csol.m` to overwrite in Sparse_BSOS.
- No Docker files, no ROS, no data (problems are generated).

## Steps

1. Read README and scripts: MATLAB R2018b + Optimization Toolbox (`fmincon`) + `parfor`; dependency
   https://github.com/tweisser/Sparse_BSOS (modified SDPT3 4.0 with C mex files). Code uses classdef, plain
   matrices; looked Octave-compatible, so went with GNU Octave (`gnuoctave/octave:9.4.0`).
2. Dockerfile: clone Sparse_BSOS at 7344fc6, copy `replacement_files/` over it, build the 15 SDPT3 mex files with
   `mkoctfile --mex`.
   - `fatal error: matrix.h: No such file or directory` -> stub `matrix.h` including `mex.h`.
   - `conflicting types for 'mwIndex'; have 'int'` (sources typedef int when `MX_API_VER` is undefined) -> stub also
     defines `MX_API_VER 0x07030000`, so Octave's 64-bit `mwIndex`/`mwSize` are used. All mex built without warnings.
3. First run (3 problems): `'digits' undefined` in Sparse_BSOS `compCoef.m` (Symbolic Toolbox; only sets vpa
   precision, no effect on doubles) -> no-op `digits.m` shim.
4. `feval: function '+' not found` from `mexsmat` -> `mexsmat.c` calls `mexCallMATLAB(..., "+")`; patched to
   `"plus"` with sed at build time.
5. `fmincon`/`optimoptions` (local baseline and analysis) -> shims in `docker/octave_shims/` wrapping Octave
   `sqp` (bounds, nonlinear `[c, ceq]` constraints, linear constraints folded in; exitflag mapped from sqp info).
6. Path order: Sparse_BSOS has differing duplicates of `evalpoly`, `monomials`, ... under BSOS/SPUT/SBSOSv2; sos-ik
   uses the SBSOS hierarchy, so `setup_paths.m` puts SBSOSv2 and `certificates/auxfun` first.
7. `docker/run_demo.m` reads the upstream example script, removes only `clear all; close all; clc;` and overrides
   `n_problems` (`DEMO_N`), runs it (Octave runs `parfor` serially), prints statistics. Figures are drawn invisibly
   with gnuplot. The script's own `T = toc` was meaningless (SDPT3 calls `tic` internally; MATLAB's parfor isolates
   it in workers), so the driver measures wall time itself.
8. Runs: 3 problems 2D/3D (PASS), 2D 100 problems (4 min), 3D 100 problems = paper setting (14 min), default 2D 20
   problems (56 s).

## Result

Default run (2D, 20 problems):

```
 average rank M(y) = 1.0
 minimal eigenvalue = -4.9118e-11
[demo] ===== results (2D, dof=6, 20 problems) =====
[demo] wall time (SBSOS + local solver + analysis): 55.6 s, 2.78 s/problem
[demo] rank-1 moment matrices (solution extracted directly): 19 / 20
[demo] relaxation gap < 0.1: 20 / 20
[demo] SOS-IK solutions within 1e-2 of goal: 19 / 20 (mean pos. error 3.86e-09)
[demo] local solver (fmincon->sqp) solutions within 1e-2: 10 / 20 (mean pos. error 1.88e-06)
[demo] SOS-IK joint-limit violations: 0, local solver: 0
[demo] RESULT: PASS
```

2D, 100 problems:

```
[demo] rank-1 moment matrices (solution extracted directly): 96 / 100
[demo] relaxation gap < 0.1: 100 / 100
[demo] SOS-IK solutions within 1e-2 of goal: 95 / 100 (mean pos. error 2.70e-04)
[demo] local solver (fmincon->sqp) solutions within 1e-2: 98 / 100 (mean pos. error 6.54e-06)
[demo] SOS-IK joint-limit violations: 0, local solver: 0
```

3D, 100 problems (the paper's 3D setting, 10-dof spatial chain):

```
[demo] wall time (SBSOS + local solver + analysis): 851.7 s, 8.52 s/problem
[demo] rank-1 moment matrices (solution extracted directly): 100 / 100
[demo] relaxation gap < 0.1: 100 / 100
[demo] SOS-IK solutions within 1e-2 of goal: 95 / 100 (mean pos. error 1.46e-04)
[demo] local solver (fmincon->sqp) solutions within 1e-2: 99 / 100 (mean pos. error 2.99e-04)
[demo] SOS-IK joint-limit violations: 1, local solver: 13
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/utiasSTARS__sos-ik.git
cd utiasSTARS__sos-ik
docker build --progress=plain -t osrr/utiasstars__sos-ik:demo .
# 2D experiment, 20 problems (~1 min)
docker run --rm --name osrr_sosik -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 osrr/utiasstars__sos-ik:demo
# paper settings: 2D with 1000 problems, 3D with 100 problems (~15 min)
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 -e DEMO_N=1000 osrr/utiasstars__sos-ik:demo
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 -e DEMO_DIM=3 -e DEMO_N=100 osrr/utiasstars__sos-ik:demo
```

The container exits with 0 on `[demo] RESULT: PASS` (SOS-IK reaches at least 80 % of the goals within 1e-2).

## Limitations / notes

- Runs on GNU Octave, not MATLAB R2018b; the full 1000-problem 2D experiment was not run (100 were). Exact paper
  numbers were not compared; the observed behaviour (near-all rank-1 relaxations, ~95 % of goals reached,
  near-zero joint-limit violations vs. 13 for the local solver in 3D) matches the paper's claims qualitatively.
- The local baseline uses an `sqp`-based `fmincon` shim, so its numbers are not those of MATLAB's interior-point
  `fmincon`. With a single start (`n_max_local = 1` upstream) its success depends on the random reference
  configuration `q0`, drawn after the goals, so it changes with `DEMO_N` (10/20 at N=20 vs 98/100 at N=100;
  failures end with sqp "step too small", fval ~150-200).
- `parfor` runs serially in Octave; the script's internal `T`/`T_local` timings are not valid under Octave (SDPT3
  calls `tic`), hence the driver's own wall-time line.
- A harmless `sh: 1: dvisvgm: not found` line comes from the LaTeX axis label of the invisible plots.
