# Quadcopter control lab

An attitude-control simulation comparing cascaded PID and observer-based state feedback on a 2.344 kg quadcopter. The project includes three Simulink models, Bayesian tuning, a browser simulator and a paired experiment on nonlinear motion. It models rotation only. It does not model altitude, translation, flight safety or real-world flight performance.

**Try it locally** — Open [docs/index.html](docs/index.html) in a browser with its three JavaScript files alongside it. Choose the command scale, plant, disturbance and duration. Select **Run simulation**. No build, network or MATLAB installation is required for the browser lab.

![Controller sensitivity to maneuver size](validation/sweep.png)

## How much of PID's lead comes from nonlinearity?

At the nominal command, PID already leads on the hover approximation. In the largest maneuver, full rotational dynamics affect enhanced feedback much more strongly. The table reports mean absolute tracking error averaged over eight seconds, divided by each axis target and averaged equally across axes. Smaller is better.

| Scale | PID hover | PID full | Enhanced SF hover | Enhanced SF full |
|---|---:|---:|---:|---:|
| 2% | 3.67% | 3.66% | 5.66% | 5.66% |
| 17.5% | 3.70% | 3.64% | 6.14% | 6.14% |
| 50% | 4.17% | 4.03% | 7.16% | 7.17% |
| 100% | 5.94% | 5.61% | 8.73% | 8.75% |
| 140% | 7.68% | 7.17% | 9.98% | 10.40% |
| 175% | 9.34% | 8.61% | 11.07% | 22.38% |

The [Simulink sweep](validation/simulink_summary.csv) and [browser simulation](docs/sweep.csv) agree within 0.0005 percentage points on all 24 three-axis means. The Simulink CSV records the rounded MATLAB console values. The 24 simulations used six multipliers of [0.5, 0.3, 0.2] rad, zero disturbance and nominal thrust limits. No motor clipped. The hover approximation sets Euler derivatives equal to body rates and removes the angular velocity products in the rigid-body dynamics. Both controllers retain their nonlinear logic, motor dynamics, rate management and limits. The PID inverse Euler transformation stays in place on both plants. This measures sensitivity to replacing the plant at fixed controller settings.

### What drove the difference?

At the standard command, switching plants raised enhanced feedback error by only 0.0247 percentage points. At 175%, the increase was 11.307 points. [Per-axis Simulink results](validation/simulink_175.csv) show the greatest increase in yaw, from 8.88% to 26.87%. Neither controller clipped its motors in this case. The peak absolute body roll rate for enhanced feedback rose from 0.655 to 1.593 rad/s. A reference slew limiter does not impose a hard body-rate limit.

In a separate **browser-only** test at 175% (50.13°, 30.08°, 20.05°), enabling only the angular velocity products gave 11.07% for enhanced SF. Enabling only Euler kinematics gave 23.70%. With both enabled, the final second still had 11.18° RMS tracking error pooled across axes. This points to Euler coupling as the larger contributor in that case. Results held to two decimals with a 0.5 ms integration step and unchanged 1 ms reference updates. This finite test does not prove instability or establish an operating limit.

## Reproduce with MATLAB

Use MATLAB R2025a, Simulink and Control System Toolbox. For Bayesian tuning also install Statistics and Machine Learning Toolbox. Start in this repository's root with a fresh session, with other copies of the project off the path.

```matlab
main
report = final_quad_comparison;
disp(report.passed)
results = compare_nonlinearity;
disp(results.folder)
```

Keep the default use_optimized switch true. The main script clears workspace variables other than R and closes figures. It installs the saved gains, checks the augmented poles and initializes all models. The original 10-state design is a separate baseline. Changing the switch to false restores both original designs. To repeat tuning from the original gains, set it false, run main, then run R = tune_quad(20). Tuning outputs go to a new results directory. The existing saved gains take priority during initialization.

The comparison script checks six simulations against the recorded clean, torque-step and reduced-thrust cases over five seconds. The paired experiment runs for eight seconds with zero disturbance. Save the models before starting. The script creates disposable copies, bypasses their Euler maps and zeroes the rotational coupling gains. It leaves the original SLX files untouched. It writes sweep.csv, traces.csv and sensitivity.png to a timestamped RESULTS directory. Compare with [the browser sweep](docs/sweep.csv) by Controller, Scale and Axis. GapRMS_pct measures trajectory separation. Penalty_pp is full minus hover normalized tracking error in percentage points. Motor-seconds repeat across axes and must be counted once per run.

## Reproduce without MATLAB

From the root with Node.js 22 or later:

```sh
node tools/sweep.cjs
node tools/extreme.cjs
```

The commands regenerate docs/sweep.csv and validation/extreme.csv. The latter uses false for hover, rot for rotational products alone, kin for Euler kinematics alone and true for both. The JavaScript simulator uses fixed-step fourth-order Runge–Kutta at 1 ms, saved optimized gains, a fixed observer gain from the archived MATLAB comparison, 50 ms motor lag and torque steps of −0.01 N·m per axis at 2 s when selected. The cap test limits each motor to 6 N. The displayed targets precede command shaping.

## Validation and limitations

[Simulink reproduction](validation/reproduction.csv) recorded 18 matching rows for the selected gains. [Browser comparison](validation/engine_errors.csv) compares six full-model cases at 1 ms intervals against the original MATLAB trajectories, linearly interpolated to the common grid. Maximum differences were below 3.8e−7 rad in attitude, 6.2e−6 rad/s in body rates and 1.7e−5 N in motor commands. These checks cover the original command over five seconds. Run `python tools/check_sweep.py` to verify the extended sweep means and selected metrics for all six largest-maneuver axis rows. The sweep comparison checks summary metrics, not pointwise agreement over eight seconds. To repeat the browser check, install NumPy and SciPy, then run:

```sh
python tools/check_traces.py "RESULTS/final_RUN_ID/traces.mat"
```

Use the directory from report.folder. The original raw histories remain outside Git. The PID uses outer angle P and inner rate PI with zero derivative gains. Enhanced feedback uses a 10-state observer, three integrated errors, matrix anti-windup and reference slew limiting. The controllers manage rates differently. Scores are specific to these designs and test weights.

## Repository map

- **main.m** initializes the lab. **MATLAB/** contains controller designs, tuning and current comparisons.
- **MATLAB/experiments/** holds earlier analyses, anti-windup tests and the optional signal-logging setup. Logging already exists. The setup script edits model settings.
- **SIMULINK/** contains PID, original feedback and enhanced feedback models.
- **RESULTS/** tracks only the selected gain bundle. Historical machine paths have been redacted. Run paths are computed locally.
- **validation/** contains archived comparison metrics, trial scores, numerical checks and the figure.
- **docs/** is the static site. To host on GitHub Pages, use the main branch and /docs as the source. No secrets or server are needed.
- **tools/** contains the numerical checks and sweep runner.
