# Line-follower rover — starter kit (MR2025 final project)

MATLAB functions to run identification experiments and closed-loop tests on the
CoppeliaSim line-follower scene, and an **offline model** of the rover to test
everything before going to the simulator.

## 1. Setup

1. Install **CoppeliaSim Edu 4.1.0 (rev 1)**; newer versions are not guaranteed to work.
2. Put these files in **one folder**:
   - all the files of this kit;
   - from the course simulator folder: `remApi.m`, `remoteApiProto.m` and the scenes
     `line_tracer_remote*.ttt`;
   - the remote-API library for your computer, copied from
     `CoppeliaSim/programming/remoteApiBindings/lib/lib/<your OS>/`:
     `remoteApi.dll` (Windows), `remoteApi.dylib` (macOS) or `remoteApi.so` (Linux).
     MATLAB and the library must both be 64-bit.
3. In MATLAB, `cd` to that folder.

## 2. How a run works (synchronous mode)

1. Open the scene in CoppeliaSim. **Do not press Play.**
2. Run a kit function in MATLAB (for example `run_identification(0.02)`).
   The function connects on port 19997, starts the simulation, advances it one time
   step at a time and stops it at the end.
3. Every sample lasts exactly one scene time step (`rob.dt`, 50 ms by default), so two
   runs with the same controller give the same result.

If synchronous mode does not connect, set `cfg.sync = false` in `lf_config.m`. Then
press Play in CoppeliaSim *before* running MATLAB, and MATLAB will pace the loop with
the computer clock. Close other applications in this mode.

## 3. Files

| File | What it does |
|---|---|
| `lf_config.m` | All parameters: backend, speed, limits, track file, offline model. |
| `run_identification.m` | Open-loop step test in the wheel speed difference; saves `id_dvXXX.mat`. |
| `id_template.m` | **You complete it.** Identification of K, tau (and delay) and validation. |
| `design_template.m` | **You complete it.** Your two controllers and their checks. |
| `lf_check_design.m` | Margins, step response and curve error of the *sampled* loop (S1–S5). |
| `run_closed_loop.m` | Drives the rover around the track with your controller; saves `run_<name>.mat`. |
| `lf_metrics.m`, `lf_plot_run.m` | Track metrics (RMS / max lateral error, lap time, effort) and plots. |
| `lf_lateral_error.m`, `lf_path_load.m` | Lateral error from the rover position and the reference path. |
| `dctrl_create.m`, `dctrl_update.m` | Tustin discretization and difference-equation implementation of C(s). |
| `lf_open.m`, `lf_read.m`, `lf_drive.m`, `lf_next.m`, `lf_close.m` | Low-level interface (CoppeliaSim or offline model). |
| `path_bezier.csv` | Reference path of the scene. |

## 4. Quick test without CoppeliaSim

```matlab
cfg = lf_config();  cfg.backend = 'model';
run_identification(0.02, 1, 4, cfg);           % step test on the offline model
s = tf('s');  C = 2*(s + 1)/(s/20 + 1);         % ANY test controller (not a design!)
log = run_closed_loop(C, 'test', struct('laps', 1), cfg);
```

## 5. Sign conventions

- `dv = vR - vL`; `dv > 0` turns the rover **left** (counter-clockwise).
- `e > 0` means the rover is **left** of the path, looking in the direction of travel.
- The control law is `dv = C(z) [ r - e ]`. The plant from `dv` to `e` has positive gain.
