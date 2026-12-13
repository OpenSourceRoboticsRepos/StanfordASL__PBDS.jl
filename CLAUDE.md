# CLAUDE.md

## What this is

PBDS.jl is the Julia implementation of **Pullback Bundle Dynamical Systems** from
A. Bylard, R. Bonalli, M. Pavone, "Composable Geometric Motion Policies using Multi-Task
Pullback Bundle Dynamical Systems", ICRA 2021 (arXiv:2101.01297). PBDS composes
geometric second-order task policies (attractors, damping, collision avoidance, ...)
defined on non-Euclidean task manifolds (R^n, S^n, SO(3), products) and pulls them back to
the robot configuration manifold through a task tree, in a coordinate-free (chart-consistent)
way. An RMPflow implementation is included for comparison.

## Build

Pure Julia package (developed with Julia 1.5.3; no Manifest.toml tracked).

```
julia --project=. -e 'using Pkg; Pkg.instantiate()'
```

The examples/tests also need the `[extras]` packages (Makie, Plots, NBInclude, ...).

## Run

- Tests = the example notebooks run through NBInclude, with plotting disabled:
  `xvfb-run julia --project=. -e 'using Pkg; Pkg.test(test_args=["no_plots"])'`
  (what upstream CI does). The `no_plots` flag defines `Main.no_plots`, which the
  notebooks check before displaying/recording Makie scenes or opening MeshCat.
- Examples: `examples/PBDS/*.ipynb` (R1/R2/R3/S2/SO3 toy problems and the 7-DoF Franka
  Panda dynamic mug-grasping), `examples/RMPflow/*.ipynb` (RMPflow consistency comparison).

## Architecture

- `src/PBDS.jl` — module, exports, includes.
- `src/types.jl`, `src/manifolds.jl`, `src/manifolds/` — manifolds (R^n, S^n with
  stereographic charts, SO(3) with exponential-map charts, product manifolds) and charts.
- `src/tasks.jl`, `src/tasks/` — task maps (distances, coordinates, angular positions,
  link frames for arms via RigidBodyDynamics) and task types (Attractor, Damping,
  CollisionAvoidance, VelocityLimiter).
- `src/metrics.jl`, `src/forces.jl`, `src/connections.jl` — task metrics, potentials,
  dissipative forces, Levi-Civita connections.
- `src/pbds_tasks.jl`, `src/pbds_tb_tasks.jl` — PBDS acceleration computations
  (pullback to the configuration manifold, tangent-bundle tasks).
- `src/rmpflow_tasks.jl` — RMPflow baseline.
- `src/trees.jl` — task trees; `src/trajectory.jl` — RK4 propagation (`propagate_tasks`).
- `urdf/panda/` — Panda URDF/xacro with collision spheres for the arm example.

## Docker

`Dockerfile` (added for replication) builds on `julia:1.5.3`, resolves packages against a
snapshot of the General registry from 2021-02-23 (last upstream commit), adds Xvfb/Mesa
for GLMakie, and precompiles. Helper scripts live in `docker/`:

- `docker/setup_env.jl` — creates `/opt/pbds_env` = PBDS (dev) + its deps + test extras,
  with AbstractPlotting pinned to 0.14 (Makie 0.11.2): the notebooks use the pre-0.15 API
  (`scene[Axis]`).
- `docker/run_tests.jl` — same notebooks/assertions as `test/runtests.jl`, but each notebook
  in its own module (GeometryTypes vs Makie export clashes) and the R7 arm notebook's MeshCat
  visualization cells skipped (they need MeshCat <= 0.11, which cannot be co-installed).
- `docker/run_demo.sh` — default CMD; runs `docker/run_tests.jl` under Xvfb (or the unmodified
  `test/runtests.jl` with `-e PBDS_UPSTREAM_TESTS=1`) and prints `[demo] RESULT: PASS|FAIL`.
- `docker/run_notebook.sh <name>` — runs one notebook headless.

```
docker build -t pbds .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void pbds
docker run --rm pbds /opt/PBDS/docker/run_notebook.sh SO3_To_R1Attractor_SO3Damping
```
