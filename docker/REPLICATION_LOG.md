---
venue: IROS
year: 2022
repo: MengyaXu__activeSLAM-in-deformable-environments
url: https://github.com/MengyaXu/activeSLAM-in-deformable-environments
commit: 99f5467
paper: Active SLAM in 3D deformable environments (doi 10.1109/IROS47612.2022.9982224)
languages: MATLAB
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_case.m, docker/gen_noise.m, docker/summarize.m, docker/octave_shims/wrapToPi.m, docker/octave_shims/triangulation.m
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: bundled
demo: GNU Octave runs of the upstream EKF active-SLAM simulations (polygon and heart) with predetermined path, local, global and combined planners for 10 steps each, metrics table
run_command: docker build --progress=plain -t osrr/mengyaxu__activeslam-in-deformable-environments:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/mengyaxu__activeslam-in-deformable-environments:demo
result: partial
result_detail: "6 upstream runs completed in Octave (10 of 100/200 steps): polygon pose error 0.032 m predetermined vs 0.024 m local planner; heart 0.063/0.060/0.067/0.077 m predetermined/local/global/combined; RESULT: PASS; paper's full-length figures not reproduced"
fixes: Forge statistics pinned to 1.7.0 (latest needs Octave 11); wrapToPi shim; minimal triangulation classdef shim for point2trimesh.m; save_default_options -mat7-binary; record=0 (no VideoWriter in Octave); step_vis initialised for heart scripts; combined planner run as op=31 (README's op=22 has no code branch)
image_size: 4.33 GB
build_minutes: 2
work_minutes: 85
date: "2026-12-14"
---

## Summary

MATLAB-only repository (two simulation folders, no build). Runs in GNU Octave 9.4 in Docker with
two small shims for MATLAB-only functions (`wrapToPi` from the Mapping Toolbox and the built-in
`triangulation` class) plus Octave Forge `statistics` for `normrnd`. The default container runs
the upstream `EKF_main.m` (predetermined path `op=1`, local active planner `op=2`) on both
environments and `global_main.m` (global `op=21`, combined `op=31`) on the heart, 10 steps each,
and prints a table of pose/feature error and covariance trace, ending with `[demo] RESULT: PASS`
(21.5 min with `--cpus=3`). Marked **partial**: the runs are short (10 of the paper's 100/200
steps, because the planners take 40-80 s per step in Octave's interpreter), the noise is freshly
generated (no shipped noise files), and the paper's error/time plots were not regenerated.

Paper: not named in the repository; identified by web search as "Active SLAM in 3D deformable
environments", Mengya Xu, Liang Zhao, Shoudong Huang, Qi Hao, IROS 2022, pp. 7952-7958,
doi 10.1109/IROS47612.2022.9982224 (DBLP, OpenAlex, UTS repository; same first author, matching method).

## Repository

- `polygon environment/` (14 features) and `heart environment/` (43 features, `Heart.stl`): each a
  self-contained set of scripts + `.mat` data (MATLAB 5 format, readable by Octave).
- Entry points: `getNoise.m` (noise -> `noise/noise2`), `EKF_main.m`, `global_main.m` (heart only;
  polygon has `EKF_global.m`), `results.m` (plots from `result/*.mat`).
- Planners: `getV_trace.m` (grid of 6-DoF motions, collision filter with `point2trimesh.m`,
  objective `objFun2.m` = trace of updated covariance), `getV_global.m` (goals from `grid.mat`).
- Scripts communicate through `save data ... -append`/`load data`; no tests, no Docker.

## Steps

1. Read README and scripts. Found missing inputs: `noise/noise2.mat` must be generated
   (`getNoise.m`, needs a `noise/` folder); heart scripts default to `op_newNoise = 0` and load
   `noise/noiseEKF*.mat`, not shipped -> set `op_newNoise = 1`. `record = 1` needs `VideoWriter`
   (absent in Octave 9) -> `record = 0`. README's combined mode `op = 22` has no branch in
   `getV_global.m` (it handles 11, 21, 31) -> combined run as `op = 31`.
2. Approach: never edit upstream files; `docker/run_case.m` reads a main script, regex-replaces
   only the option lines (`op`, `N`, `record`, `op_newNoise`, `record_noise`, `op_newGoal`), appends
   a `save` of the metrics and a PNG print of figure 1, writes `<tag>_main.m` in a work copy of the
   environment folder and `run`s it.
3. Base image `gnuoctave/octave:9.4.0`. `pkg install -forge statistics` failed:
   `statistics needs octave >= 11.1.0` -> pinned the GitHub release 1.7.0 tarball.
4. First run: `noise/noise2.mat` not found after `getNoise.m` -> Octave `save noise/noise2` writes
   the file without `.mat` (and in text format); `load` finds it anyway. Set
   `save_default_options('-mat7-binary')` to keep MATLAB binary format.
5. `print` failed under gnuplot (`size: out of range`) because the script sets a normalized figure
   position -> set pixel position/paper position before printing.
6. Local planner: `'triangulation' undefined` in `point2trimesh.m` (MATLAB built-in class) ->
   added a minimal `triangulation` classdef shim (`ConnectivityList`, `Points`, `vertexAttachments`,
   `faceNormal`; point insertion not needed since `candidate.m` uses 2 outputs).
7. Heart runs: `'step_vis' undefined` at the end -> the heart scripts never initialise `step_vis`
   (only set once all features are seen), so it also fails in MATLAB on runs that do not see every
   feature; `run_case.m` inserts `step_vis = 0;` after `num_vis = 0;`.
8. Speed: profiler shows ~48 s per local-planner step on the polygon, dominated by >200k calls to
   `plucker`/`side` inside `visibility.m` (interpreter overhead). Default `N_STEPS=10`.
9. Container runs as non-root `demo` user; all runs with `--cpus=3` and
   `-e NVIDIA_VISIBLE_DEVICES=void` (no parallel build steps needed).

## Result

```
[demo] Octave 9.4.0, N_STEPS=10, SEED=1, OUT_DIR=/out
[demo] ===== polygon environment =====
[demo] EKF_main.m op=1 (polygon_predetermined) ...   done in 3 s
[demo] EKF_main.m op=2 (polygon_local) ...           done in 415 s
[demo] env      planner          steps    M  er_ave[m]  er_max[m]  ef_ave[m]   trace(P) sum trace(P)   num_vis all_seen
[demo] polygon  polygon_predetermined    10   14     0.0320     0.0530     0.0425     0.0220        0.272        58       no
[demo] polygon  polygon_local       10   14     0.0244     0.0364     0.0436     0.0219        0.260        61       no
[demo] ===== heart environment =====
[demo] EKF_main.m op=1 (heart_predetermined) ...     done in 8 s
[demo] EKF_main.m op=2 (heart_local) ...             done in 486 s
[demo] global_main.m op=21 (heart_global) ...        done in 51 s
[demo] global_main.m op=31 (heart_combined) ...      done in 292 s
[demo] heart    heart_predetermined    10   43     0.0631     0.1321     0.0645     0.5105        3.007        96       no
[demo] heart    heart_local         10   43     0.0602     0.0905     0.0626     0.4881        3.029       106       no
[demo] heart    heart_global        10   43     0.0672     0.1737     0.0579     0.4658        3.202        69       no
[demo] heart    heart_combined      10   43     0.0773     0.2084     0.0670     0.5737        3.526        41       no
[demo] RESULT: PASS
real 21m34s
```

The local active planner gives a lower final covariance trace and more feature observations than
the predetermined path in both environments; the global planner has the lowest final trace on the
heart. PNGs of the final 3D scene (robot trajectory, covariance ellipses, visible/occluded rays,
global goals) were saved per run and look as expected. PASS criterion: every run finishes with
finite errors/traces and at least one feature observation.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/MengyaXu__activeSLAM-in-deformable-environments.git
cd MengyaXu__activeSLAM-in-deformable-environments
docker build --progress=plain -t osrr/mengyaxu__activeslam-in-deformable-environments:demo .
docker run --rm --cpus=3 osrr/mengyaxu__activeslam-in-deformable-environments:demo
# options: -e N_STEPS=100  -e ENVS=polygon  -e RUN_GLOBAL=0  -e SEED=2
# keep results: mkdir -m 777 out && docker run --rm -e OUT_DIR=/out -v $PWD/out:/out osrr/mengyaxu__activeslam-in-deformable-environments:demo
```

## Limitations / notes

- Only 10 of the 100 (polygon) / 200 (heart) steps; full runs would take roughly 1.5 h (polygon
  local) to 4+ h (heart local) each in Octave. Numbers are therefore not comparable to the paper's plots.
- Noise is generated with the upstream `getNoise.m` and a fixed Octave seed; the authors' noise
  realisations (`noise/noiseEKF*.mat`) are not in the repository.
- MATLAB-only pieces replaced: `VideoWriter` (recording off), `wrapToPi` (shim), `triangulation`
  (shim), `normrnd` (Forge statistics). `randsrc` (Communications Toolbox, used by `gridinfo.m`) is
  not needed because the bundled `grid.mat` goals are used (`op_newGoal = 0`).
- Upstream issues found: README op=22 vs code op=31 for the combined planner; heart scripts leave
  `step_vis` undefined unless all features are observed; polygon `EKF_main.m` loads `sigma_level`,
  which is not in `sigma.mat` (harmless warning).
- `polygon environment/EKF_global.m` (global planner for the polygon) was not run.
