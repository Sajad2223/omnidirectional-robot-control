# Omnidirectional Robot Control

Simulate a three-wheeled omnidirectional robot navigating static and moving obstacles. The controller combines nonlinear predictive control with stability and obstacle-clearance constraints, with separate dynamics, scenario and reporting functions.

## Getting started

MATLAB; Optimization Toolbox is recommended for fmincon. A penalty-search fallback exists for basic reproducibility checks and should not be treated as an equivalent optimization solver.

Run from the repository root:

```sh
matlab -batch "run_all"
```

## Project structure

`run_all.m` is the entry point. `matlab/dynamics`, `controllers`, `barriers`, `scenarios` and `utils` contain the implementation. Settings are in `matlab/config/default_config.m`.

## Configuration

Set robot, obstacle and solver parameters in `matlab/config/default_config.m`. The main run writes figures and numerical outputs to the paper-output folders.
