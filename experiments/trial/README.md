# Quadcopter reference and observer experiment
Run node run.cjs to regenerate results.csv and the four 175% logs. The engine is a local experimental version. The deployed website bundles its own code in index.html. No site changes are needed.
Run python check.py with pandas, numpy and matplotlib to compare with original.csv and plot the observer experiment.
 
8 s, 1 ms RK4, zero initial conditions, no disturbance, fixed optimized gains. Scale = percent of [0.5,0.3,0.2] rad. PID_step and SF_ramp reproduce original.csv. PID_ramp uses the SF ramp (0.665616 rad/s per axis). PID retains its body rate request limits. SF_truth substitutes all ten simulated states for estimates in feedback only. The observer still runs. Use truth only as a diagnostic.
 
MAE is trapezoidal mean absolute angle error divided by final target magnitude for each axis, times 100. Target uses the final step. Demand uses the command supplied at that instant. Average axes equally. Saturation sums clipped time across four motors, repeated per axis. Count once per run. Nominal cap 11.49732 N, stress cap 6 N.
 
Logs give actual minus estimated errors. deltaF is relative to hover. Requested, limited and actual thrust are absolute. Integral units are rad times seconds. The 6 N test changes the cap only. Results are from the JavaScript model. No new Simulink runs or controller retuning.
