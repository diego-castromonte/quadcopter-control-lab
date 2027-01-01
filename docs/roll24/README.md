# Roll estimation and sampled feedback
Diego Castromonte · MATLAB and Simulink · Experiment 24

I selected **1000 Hz calibrated feedback** for simulated roll. The observer still estimates all four states for logging. On the same 500 draws, moving from 500 to 1000 Hz recovered 20 passes and lost none with calibration alone.

| Hz | Feedback | Random passes | 95% Wilson interval | Corners | Late | Unsettled at 8 s |
|---:|---|---:|---:|---:|---:|---:|
| 500 | Calibrated | 474/500 (94.8%) | 92.49–96.43% | 8/12 | 26 | 2 |
| 500 | Kalman | 469/500 (93.8%) | 91.33–95.60% | 7/12 | 31 | 2 |
| 1000 | **Calibrated** | **494/500 (98.8%)** | **97.41–99.45%** | **9/12** | **6** | **0** |
| 1000 | Kalman | 492/500 (98.4%) | 96.87–99.19% | 8/12 | 8 | 0 |

Unsettled runs count among late runs. Every random run satisfied the 2° overshoot limit. At 1000 Hz, switching to Kalman feedback recovered three passes and lost five. Two net passes are weak evidence for preferring either feedback method in general.

## How the design changed

Experiment 18 passed 474/500 clean draws. All 26 misses were overshoots. Experiments 19 and 20 led to angle Kp 4.34615 and rate Kp 0.38118. Those gains passed 500/500 fresh clean draws. Experiment 21 added noise and biases and passed 232/500 under combined stress. Calibration gave the largest improvement in Experiment 22. In Experiment 23, Bayesian tuning recovered nine passes and lost four relative to the original filter on fresh draws. Calibration alone still led. The studies used different test conditions, so their percentages cannot isolate the effect of any one change.

## Experiment log

### 24A · Can I estimate motor torque without measuring it?

I modeled roll angle, roll rate, delivered torque and gyro bias. The sensors provide angle and rate plus bias. The motors take time to deliver the torque I request.

A 0.1 N·m step produced 0.01813 N·m after 10 ms and 0.06321 N·m after 50 ms. Controllability rank was 3 and observability rank was 4.

The motors cannot change the sensor offset. I can infer it by comparing the gyro with motion implied by angle. The torque state represents the combined roll effect of four motors.

### 24B · How does one Kalman update work?

Every 10 ms I predicted the state using the previous command, then corrected it with the current angle and gyro readings.

The first correction reduced modeled angle variance by 50.1%, rate variance by 55.8%, torque variance by 11.2% and bias variance by just 0.044%.

The minus superscript on P means before the measurement. Smaller variance means the filter expects less uncertainty. I still have to compare estimates with simulation truth.

### 24C · How long does gyro bias take to converge?

I extended the eight-second test to 120 seconds across 100 noise seeds.

For a true bias of 0.01581°/s, the mean estimate rose from 0.00712°/s at 8 s to 0.01554°/s at 120 s. Across-seed RMSE fell from 0.01179 to 0.00525°/s.

The average approached the true offset while individual runs still wandered. Extra time helped identify a persistent offset. Sampling faster asks a different question.

### 24D · Why does the observer need the previous torque?

I sampled angle and gyro rate in Simulink. TorqueHold keeps the command constant between updates. PreviousTorque stores the command that acted during the interval I just measured.

The clean 6.3° step at 100 Hz overshot by 2.1113° with calibrated feedback and 2.3137° with Kalman feedback. Both missed the 2° limit.

I fixed a replay check that read torque and bias before angle and rate. Once I aligned the logged states by name, all 20 runs matched the MATLAB replay.

### 24E · How much overshoot comes from sampling?

I held gains fixed, disabled Kalman feedback and removed sensor errors. I varied the sensor and command update rate together.

On the high-inertia, slow-motor case, extra roll fell from 2.3283° at 50 Hz to 1.9612° at 500 Hz and 1.9439° at 1000 Hz. The original wiring gave 1.9268°.

500 Hz was the first tested rate to pass. I scored true angle on the same 1 ms grid at every frequency so a slow sensor could not hide the peak.

### 24F · Does better estimation improve control?

I paired calibrated and Kalman feedback at four rates with clean and noisy sensors. I recalculated the discrete model at each rate.

Across 64 runs, median stressed angle estimation RMSE with Kalman feedback fell from 0.0222° at 100 Hz to 0.0075° at 1000 Hz. Yet the stressed 6.3° case still overshot by 2.0653° at 1000 Hz.

I suspected the assumed 50 ms motor response and nominal inertia were affecting the peak. I tested this by changing the observer while keeping the simulated vehicle fixed.

### 24G · Which feedback should I use for roll?

I ran 2,060 simulations. I compared the same 500 random draws at 500 and 1000 Hz with calibration alone and with Kalman feedback. I scored corners and model matching separately.

At 1000 Hz with calibrated feedback, 494/500 passed (98.8%). All six misses were late settling on steps below 1.42°. Nine of twelve corners passed. Matching the model reduced stressed Kalman overshoot from 2.0653° to 1.9530° at 1000 Hz.

I chose 1000 Hz calibrated feedback for simulation and kept the Kalman observer running for diagnostics. Each 1° step has only ±0.02° of tolerance. Three of four such corners missed. Flight performance remains untested.

## Observer reference

The four states are angle, rate, delivered torque and gyro bias in radians, seconds and N·m. The controller requests torque u. After calibration the angle sensor measures roll and the gyro measures rate plus residual bias.

~~~
d(angle)/dt  = rate
d(rate)/dt   = (torque - 0.015 rate) / Jx
d(torque)/dt = (u - torque) / tau_m
d(bias)/dt   = 0

M = expm([A B; zeros(1,5)] * Ts)
F = M(1:4,1:4)
G = M(1:4,5)
x_pred = F*x + G*u_previous
P_pred = F*P*F' + Q
K = (P_pred*C') / (C*P_pred*C' + R)
x = x_pred + K*(measurement - C*x_pred)
D = eye(4) - K*C
P = D*P_pred*D' + K*R*K'
~~~

The nominal model assumes 0.020 kg·m² inertia and 50 ms lag. Process covariance scales approximately with the sample period. Measurement variance stays fixed per sample. The angle and gyro noise standard deviations are 0.1° and 0.5°/s.

## Validation protocol

Seed 2407 generates 500 independent uniform draws over inertia 0.016–0.024 kg·m², motor lag 25–100 ms and positive roll steps 1–15°. The four configurations share each case and noise values at common timestamps. A 1000-sample calibration cancels constant bias with residual sampling error. Drift, colored noise and hardware timing remain untested. More independent readings per second can make the faster rate look better than a bandwidth-limited physical sensor would.

I scored true roll every millisecond over eight seconds. A pass requires at most 2° extra roll and entry by 3 s into a ±2% band with no later exit. More than 92% requires at least 461 passes. The intervals describe each configuration under the sampled distribution. They exclude the 48 corner runs and 12 diagnostic runs. No clipping or Kalman replay discrepancy was logged.

## Case 17 and remaining failures

I changed only the observer inertia and lag to 0.024 kg·m² and 100 ms in the matched diagnostic. Under sensor stress the extra angle was as follows.

| Hz | Calibration | Nominal KF | Matched KF |
|---:|---:|---:|---:|
| 500 | 1.9616° | 2.1130° | 1.9679° |
| 1000 | 1.9485° | 2.0653° | 1.9530° |

Matching both parameters restored a pass at both rates for this case. This test cannot separate their individual effects. The matched observer had access to the true simulated parameters, so I excluded it from selection.

The selected configuration passed all 6° and 15° corners. The six random misses were as follows.

| Case ID | Target (°) | Settling (s) | Extra (°) |
|---:|---:|---:|---:|
| 48 | 1.0926 | 7.453 | 0.1874 |
| 112 | 1.0487 | 5.035 | 0.2071 |
| 199 | 1.1469 | 6.447 | 0.2107 |
| 226 | 1.0068 | 4.926 | 0.1855 |
| 460 | 1.4163 | 7.907 | 0.2739 |
| 462 | 1.2342 | 3.271 | 0.2254 |

## Reproduction

Use the existing project root with the original Simulink source and Experiment 21 results. In MATLAB R2025a run these in order. Retain the four 24F models beside roll24f.mat. For a completed 24F run, only main and the last command are needed.

~~~matlab
main
R24D = build_roll24d_fixed;
R24E = run_roll24e;
R24F = run_roll24f_fixed;
R24G = run_roll24g;
~~~

24G resumes its checkpoint for the same 24F folder. Use a fresh 24F folder if changing the model. KF=0 sends calibrated measurements to the controllers. In 24G, Group Boundary with CaseID 1 corresponds to the earlier Case 17. Random IDs start at 14. The 24E CSV is a rounded console transcription. Remaining CSVs are exported results.

[24c-bias](data/24c-bias.csv) · [24c-states](data/24c-states.csv) · [24d-feedback](data/24d-feedback.csv) · [24e-case17](data/24e-case17.csv) · [24f-summary](data/24f-summary.csv) · [24f-trials](data/24f-trials.csv) · [24g-boundary](data/24g-boundary.csv) · [24g-summary](data/24g-summary.csv) · [24g-trials](data/24g-trials.csv)
