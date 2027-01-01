# Experiment 10 · Balanced roll tuning

## Run in MATLAB R2025a

From the project root save SIMULINK/Quadcopter_PIDPI_AW.slx, then run:

```matlab
main
R = tune_balanced_roll;
```

This tests baseline and candidate in 36 simulations on temporary model copies. It writes CSV and MAT files under RESULTS/balanced_<timestamp>. For a fresh search use `R = tune_balanced_roll(40);` after main. Each objective costs 18 simulations. Requires Simulink and, for search, Statistics and Machine Learning Toolbox. No automatic deployment. Check the model uses the eight workspace names in the CSV header and that its roll rate limit is ±0.5 rad/s. Clean values use the earlier rounded Kd=0.1 baseline. Lower score wins. Negative improvement means regression.

## What ran here

A C++ roll-only model with 1 ms RK4, four symmetric thrust commands reduced to a roll torque, 50 ms lag, inertia 0.02, damping 0.015, filtered derivative on angle and both anti-windup loops. Python uses a Gaussian process with a Matérn 5/2 kernel and expected improvement. Each search includes a baseline and 12 Latin hypercube samples. Reproduce from this folder under Linux with Python, NumPy 2+, scipy and scikit-learn:

```sh
g++ -std=c++17 -O3 -fPIC -shared roll.cpp -o roll.so
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python search.py
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python balanced.py
```

trials.csv and checks.csv cover the 80-evaluation single-target search. The reversed case regressed, so it became part of training. trials2.csv and checks2.csv cover 120 evaluations with three training scenarios. Candidate=0 is the baseline. Scenario IDs 3 and 4 were held out until the second candidate was selected. The baseline and candidate have identical random draws within each scenario. Python and MATLAB generate different draws and use different optimizers, so expect some variation. The noise runs use 8 s here versus 5 s in Experiment 9.

| ID | Roll (rad) | Stress cap (N) | Torque at 2 s (N m) | Noise seeds |
|---|---:|---:|---:|---|
|0|0.50|5.85|−0.010|27–28|
|1|−0.35|5.82|0.013|71–72|
|2|0.22|5.85|0.010|33–34|
|3|−0.42|5.84|−0.012|101–105|
|4|0.29|6.00|0.008|111–115|

Separate runs measure clean tracking, torque step, capped torque step, +1°/s gyro bias at level, and combined 100 Hz noise at level (angle SD 0.1°, gyro SD 0.5°/s). Nominal cap 11.497 N. Smaller caps deliberately induce clipping on roll alone. Scenario 4 had zero clipping for both. Test simultaneous axes, fresh disturbances and more seeds before adopting gains.

## Score

Divide each metric by the scale below, then average within each group. These scales are engineering preferences. They are editable in both scripts.

- 25% clean tracking. Rise 1 s, settling 2 s, overshoot 2%, absolute error integral 0.33 rad·s.
- 25% disturbance and bias. Peak disturbed versus clean difference 0.5°, integrated difference 0.01 rad·s, maximum absolute bias-run angle from 4 to 8 s 0.01°.
- 20% measured effect of noise on true roll. RMS 0.025°.
- 15% motor use. Noise command ripple 0.005 N and clean command RMS above hover 0.02 N.
- 15% stress. Capped tracking error integral 0.35 rad·s and summed motor clipping time 0.2 motor-seconds.
- Add 3 × max(0, clean peak body rate / 0.6 − 1). Rates in rad/s. The 0.6 is a soft scoring threshold for actual rotation. Requested rate is limited to 0.5.

The selected derivative gain was zero. Its filter time constant has no effect. Outer P and I and inner I reached their upper search bounds. This candidate is conditional on these bounds and weights. No claim of global optimality or full flight validation.
