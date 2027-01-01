# Quadcopter Control Lab

**[Open the interactive simulator](https://diego-castromonte.github.io/quadcopter-control-lab/)** · Runs in your browser without MATLAB

How does a drone turn when it’s already tilted? Give two controllers the same maneuver and see how closely each follows it. This lab models the **orientation** of a 2.344 kg quadcopter. It leaves altitude and horizontal position for future work.

## Roll validation · Experiment 24

At 1000 Hz, calibrated feedback passed **494 of 500** simulated roll steps and **9 of 12** corners. The six random misses were small commands that took too long to settle. I kept the Kalman observer for diagnostics.

[Engineering report and data](docs/roll24/README.md) · [Lab notebook](Lab-Notebook.md)

## Why I built this

I wanted to put what I learned in System Theory (ECE 5101) and Controls Laboratory (ECE 4122) to work as I learn guidance, navigation, and control (GNC). I thought the hard part would be getting the drone to follow a command. What took me longer was figuring out **why the same controller could look great in one simulation and struggle in another**.

I built this as a reference I can come back to. If you’re learning alongside me, start with the graphs. You can try the experiment before digging into the math.

## Try this first

**Roll** tilts the drone left or right. **Pitch** tips its nose up or down. **Yaw** changes its heading. On each graph, time runs left to right and the vertical axis shows the angle. The dashed line is the target. A larger vertical gap means a larger tracking error.

1. Choose **Full rotational model**, **Clean tracking**, **8 seconds** and **100%**. Click **Run simulation**. Which curve reaches the dashed line first? Which stays close?
2. Raise **Target scale** to **175%** and run again. This asks for about 50° of roll, 30° of pitch and 20° of yaw together. Follow the orange yaw curve to the end. Check **Motor-s** to see whether the motors hit their limits.
3. Keep the same targets and switch only the **Plant** to **Hover approximation**. Run again. How much did the orange curve change?

The *plant* is the simulated drone. Changing the plant lets us test the same controller against different descriptions of how the drone moves.

## What surprised me

Near level hover, I could treat the three body rotation rates as approximately equal to the rates of change of roll, pitch and yaw. Once the drone tilted, that shortcut mattered. A rotation about the drone’s pitch axis could also change its heading.

At 175%, enhanced state feedback’s average tracking error went from **11.07% to 22.38%** when I switched from the hover approximation to the full equations. The motors stayed within their limits. At 100%, the same switch barely changed the result.

![Average tracking error versus maneuver size. The two state feedback curves separate sharply at the largest command.](validation/sweep.png)

**Try isolating the cause.** At 175%, compare **Euler coupling only** with **Inertia coupling only**. The first changes how body rotation becomes angle changes. The second changes how rotation about one axis affects acceleration about another. Which one brings back more of the motion you saw in the full model?

## How the two controllers work

- **Cascaded PID (blue)** uses two loops. The outer loop turns an angle error into a requested rotation rate. The inner loop compares that request with the measured rate and asks for torque. A mixer converts the torque requests and hover thrust into four motor commands. This version uses proportional angle control and proportional-integral rate control.
- **Enhanced state feedback (orange)** uses an observer to estimate ten states from motor commands and six measurements. It combines those estimates with the accumulated angle errors to command all four motors. I added integral action to reduce persistent errors after a disturbance.

Both controllers use anti-windup to limit how much error builds up when motors hit their limits. Try **Torque step + 6 N cap**. Each motor needs about 5.75 N just to hover level, leaving only 0.25 N of extra thrust per motor.

## Why I automated tuning

I like automating repetitive work, and changing gains by hand made it hard to keep track of which trade-offs I was making. I used Bayesian optimization to choose which settings to simulate next based on earlier trials. I still had to decide what counted as a good response and test the candidates on a reversed maneuver and a different thrust limit.

In the [five-second comparisons](validation/comparison.csv), PID settled faster on all three axes in the clean test. With a sustained disturbance, enhanced state feedback finished closer to the roll and yaw targets. A controller can finish closer while accumulating more error along the way.

## What I want to explore next

I’d like visitors to enter their own drone parameters, watch a 3D model move alongside the plots and see notes explaining what to look for as the curves change. One question I still have is whether adjusting the feedback gains as the drone tilts could improve large turns without sacrificing near-hover performance.

These results apply to the simulated vehicle and controller settings below. I haven’t tested either controller in flight.

## Study guide

Start with a question you can answer from the graph. Open a section to check your reasoning against the equations. Sections 1–3 cover the physical drone and PID. Sections 4–6 explain state feedback, feedforward and the observer. Section 7 connects the math to the test results.

<details>
<summary>1. If all four motors speed up equally, which attitude graph moves?</summary>

**None of them**, assuming a symmetric vehicle starting level at rest with no disturbance. Equal thrust changes cancel in the three torques. A real drone would initially accelerate upward. This model has no altitude state to show that motion.

| State group | Symbols | Units | Physical meaning |
|---|---|---|---|
| Orientation | $\phi,\theta,\psi$ | rad | Roll, pitch and yaw angles |
| Body rates | $p,q,r$ | rad/s | Rotation about the drone’s own x, y and z axes |
| Motor states | $\Delta F_1,\ldots,\Delta F_4$ | N | Actual thrust of each motor relative to hover |

The four motor **commands** are inputs. The four actual thrusts are states because a motor takes time to respond. For an absolute thrust command, the first-order motor model is

| Quantity | Formula |
|---|---|
| Motor response | $\dot F_i=\frac{\mathrm{sat}(F_{i,\mathrm{cmd}})-F_i}{\tau_m}$ |
| Motor time constant | $\tau_m=0.05\ \mathrm{s}$ |

After 50 ms a motor has covered about 63% of a step toward its new attainable thrust. Saturation clips the request to the motor limits. Lag determines how fast the motor gets there.

| Quantity | Equation in this motor layout |
|---|---|
| Total thrust | $T=F_1+F_2+F_3+F_4$ |
| Roll torque | $\tau_x=d(F_1-F_2-F_3+F_4)$ |
| Pitch torque | $\tau_y=d(F_1+F_2-F_3-F_4)$ |
| Yaw torque | $\tau_z=\kappa(F_1-F_2+F_3-F_4)$ |

Here $d=0.25/\sqrt{2}$ m is the projected moment arm and $\kappa=0.02$ m relates thrust to reaction torque. Try adding 1 N to each term. Total thrust rises by 4 N, while every torque change sums to zero.

</details>

<details>
<summary>2. The drone reaches 10° but is still turning. Which loop applies the brakes?</summary>

Picture time on the horizontal axis and roll angle on the vertical axis. At the instant the curve crosses the target, the gap is zero. Its slope can still be steep.

| Action | What to look for on an error graph | Contribution |
|---|---|---|
| Proportional | Current signed height | $K_p e(t)$ |
| Integral | Signed area accumulated so far | $K_i\int_0^t e(s) ds$ |
| Derivative | Current slope | $K_d\frac{de}{dt}$ |

**Which error?** The outer P loop sees angle error. The inner PI loop sees rate error. The D gain is zero in this project. For a near-level, roll-only example with limits inactive,

| Quantity | Formula |
|---|---|
| Requested roll rate | $p_{\mathrm{ref}}=K_a(\phi_{\mathrm{ref}}-\phi)$ |
| Roll rate error | $e_p=p_{\mathrm{ref}}-p$ |
| Requested roll torque | $\tau_x=K_p e_p+I_p$ |

At the target, the outer loop requests zero rate. If the drone is still rolling at +20°/s, the rate error is −20°/s, or −0.349 rad/s. With the saved roll rate gain of 0.21577, the **proportional part** asks for about −0.075 N·m. The stored integral can change the total torque. That negative rate feedback explains how the drone can brake with the derivative gain set to zero.

The full PID implementation converts the three requested Euler rates into body rates and limits each body-rate request to ±0.5 rad/s. Actual rates can exceed that request.

**Why keep integrating?** A sustained wind torque may require a steady opposing torque. Once the rate error reaches zero, the integrator can hold its previous value. If the wind stops, that stored torque can briefly turn the drone the other way.

With back-calculation, the PID integral contribution follows

| Quantity | Formula |
|---|---|
| Integral correction | $\dot I_p=K_i e_p+K_{aw}(\tau_{\mathrm{limited}}-\tau_{\mathrm{requested}})$ |

The mixer maps the clipped motor commands back to torque. If the motors can supply only 0.3 N·m of a requested 0.5 N·m, the correction uses −0.2 N·m. It slows or reverses accumulation while the request exceeds what the motors can deliver.

</details>

<details>
<summary>3. Does more integral gain make oscillations die out faster?</summary>

For a simplified roll-rate loop, ignore the outer loop, motor lag, limits and coupling. Let $J$ be roll inertia and $b$ rotational damping. Start with $J\dot p+bp=\tau_x$. Closing the PI rate loop gives the characteristic equation

| Quantity | Formula |
|---|---|
| Rate loop poles | $s^2+\frac{b+K_p}{J}s+\frac{K_i}{J}=0$ |

Match coefficients with $s^2+2\zeta\omega_n s+\omega_n^2=0$.

| Quantity | Formula |
|---|---|
| Natural frequency | $\omega_n=\sqrt{K_i/J}$ |
| Damping ratio | $\zeta=\frac{b+K_p}{2\sqrt{JK_i}}$ |

| Change one gain | What changes in this example |
|---|---|
| Raise angle P | The outer loop requests a faster turn for the same angle error, until limited |
| Raise rate P | More torque per unit rate error and a higher simplified damping ratio |
| Raise rate I | Higher natural frequency and lower simplified damping ratio, so overshoot can grow |
| Remove rate I | Rate feedback still brakes rotation. A constant external torque can leave an angle offset |

**Try the original gains.** With $J=0.02$, $b=0.015$, $K_p=0.2$ and $K_i=0.2$, the damping ratio is about 1.70. Raising only $K_i$ to 2 gives 0.5375. These are teaching examples using the earlier gains.

For a standard underdamped second-order step response,

| Quantity | Formula |
|---|---|
| Complex pole pair | $s_{1,2}=-\zeta\omega_n\pm j\omega_n\sqrt{1-\zeta^2}$ |
| Approximate 2% settling time | $T_s\approx\frac{4}{\zeta\omega_n}$ |

At fixed damping ratio, changing $\omega_n$ from 4 to 10 squeezes the response horizontally by a factor of 2.5. It reaches the same percentage overshoot sooner. The full quadcopter has additional poles, limits and coupling, so this shortcut cannot predict its settling time by itself.

</details>

<details>
<summary>4. Is B the desired angle? Follow one command through the matrices</summary>

The pilot supplies three desired angles. The plant receives four motor commands. The controller connects them. Here $x$ and $u$ are deviations from level hover and $r_{\mathrm{ref}}$ is the angle reference. The body yaw rate uses the separate symbol $r$.

| Quantity | Formula |
|---|---|
| Plant dynamics | $\dot x=Ax+Bu$ |
| Measurements | $y=Cx+Du$ |

| Matrix | Size | Question it answers |
|---|---|---|
| $A$ | 10 × 10 | How do current angles, rates and motor thrusts evolve with zero input deviation? |
| $B$ | 10 × 4 | How do the four motor command deviations enter the state derivatives? |
| $C$ | 6 × 10 | Which states do we measure? Here the first six are angles and rates |
| $D$ | 6 × 4 | Can a command instantly change a measurement? This matrix is zero |
| $C_r$ | 3 × 10 | Which states should follow the reference? The three angles |
| $K_x$ | 4 × 10 | How should the estimated states change each motor command? |
| $K_i$ | 4 × 3 | How do accumulated angle errors affect the four motors? |
| $N$ | 4 × 3 | What motor command contribution comes directly from the desired angles? |
| $L$ | 10 × 6 | How do six measurement discrepancies correct ten state estimates? |

For the original design with exact state feedback, $u=-Kx+Nr_{\mathrm{ref}}$. Substitution gives

| Quantity | Formula |
|---|---|
| Original closed loop | $\dot x=(A-BK)x+BNr_{\mathrm{ref}}$ |

The feedback gain changes the poles through $A-BK$. The reference enters through $BN$. For the enhanced controller, define $z$ as the three integrated angle errors. With saturation inactive and exact state estimates, the coupled equations are

| Quantity | Formula |
|---|---|
| Ten plant states | $\dot x=(A-BK_x)x-BK_i z+BNr_{\mathrm{ref}}$ |
| Three integral states | $\dot z=r_{\mathrm{ref}}-C_r x$ |
| 13-state closed-loop matrix in MATLAB | `[A-B*Kx_int, -B*Ki_int; -Cr, zeros(3)]` |

The selected poles are three pairs at $-8.3894\pm1.1683j$, three at $-3.8257$ and four at $-30.7461$. The slowest group sits at $-3.8257$. The complex pair alone cannot describe the entire response. Observer dynamics add ten more states to the simulated loop.

</details>

<details>
<summary>5. What does feedforward do, and should we turn it up?</summary>

The enhanced controller uses the **rate-limited** reference in both the feedforward and integral paths. Its absolute motor command is

| Quantity | Formula |
|---|---|
| Motor command | $u_{\mathrm{cmd}}=u_0+Nr_{\mathrm{ref}}-K_x\hat x-K_i z$ |

| Term | What it contributes |
|---|---|
| $u_0$ | About 5.749 N per motor to balance weight at level hover |
| $Nr_{\mathrm{ref}}$ | A response to the requested orientation as soon as the reference moves |
| $-K_x\hat x$ | A correction based on the estimated present state |
| $-K_i z$ | A correction based on the history of angle errors |

**A numerical example.** When the shaped reference reaches 0.1 rad of roll with zero pitch and yaw, the first column of the saved $N$ contributes approximately $[+0.095,-0.095,-0.095,+0.095]$ N. The four increments sum to zero but produce roll torque. This is just the feedforward contribution. Feedback and the integrator act at the same time.

[The original design](MATLAB/state_feedback.m) computes the closed-loop steady-state map and its pseudoinverse.

| Quantity | Formula |
|---|---|
| Steady-state map | $G_0=-C_r(A-BK)^{-1}B$ |
| Feedforward gain | $N=G_0^\dagger$ |

For a stable original loop with full row rank in $G_0$, the product $G_0N=I_3$ gives nominal constant-reference tracking. The [enhanced tuner](MATLAB/tune_quad.m) kept that original $N$ fixed while changing the feedback gains. The enhanced integrators can remove constant offsets when the loop settles with sufficient actuator authority. That leaves room to study how $N$ shapes the path to the target.

### Experiment with one multiplier

Replace $N$ by $\beta N$ in a temporary copy. Keep the observer, feedback gains, reference limiter and motor limits fixed. Each run below uses the full browser model for eight seconds, starting at rest without a disturbance. Error is the three-axis mean normalized absolute error. Peak roll rate is the maximum absolute body rate $p$.

| Multiplier | Error at 100% | Error at 175% | Peak roll rate at 175% (rad/s) | Motor-seconds at 175% |
|---:|---:|---:|---:|---:|
| 0 | 9.75% | 22.70% | 1.542 | 0 |
| 0.5 | 9.25% | 22.43% | 1.549 | 0 |
| **1 (saved)** | **8.75%** | **22.38%** | **1.593** | **0** |
| 1.5 | 8.25% | 22.83% | 1.720 | 0 |
| 2 | 7.76% | 24.15% | 1.981 | 0 |
| 3 | 6.86% | 28.93% | 2.972 | 0.877 |

**What to notice.** Doubling the feedforward improved ordinary tracking but increased the error and peak roll rate on the large maneuver. At zero feedforward, the reference still reaches the integrators. Changing the multiplier leaves the linear feedback poles unchanged, yet the trajectory can change considerably. These extra runs use the JavaScript engine only. The saved gains remain unchanged.

To repeat the sweep, run this PowerShell block from the repository root with Node.js installed. It reads the existing scripts and changes gains only in memory.

```powershell
$experiment = @'
const original = gains.SF_opt.N;
for (const scale of [1, 1.75]) {
  const ref = [0.5, 0.3, 0.2].map(v => v * scale);
  for (const beta of [0, 0.5, 1, 1.5, 2, 3]) {
    gains.SF_opt.N = original.map(row => row.map(v => v * beta));
    const {points, sat} = simulate(true, true, ref);
    const last = points.length - 1;
    let sum = 0, peak = 0;
    points.forEach((p, i) => {
      const weight = (i === 0 || i === last) ? 0.5 : 1;
      ref.forEach((v, j) => sum += weight * Math.abs(1 - p[j+1] / v));
      peak = Math.max(peak, Math.abs(p[4]));
    });
    console.log({scale, beta, errorPct: 100 * sum / (3 * last), peak, sat});
  }
}
'@
$code = (Get-Content -Raw docs/gains.js) + "`n" + (Get-Content -Raw docs/engine.js) + "`n" + $experiment
$code | node
```

</details>

<details>
<summary>6. How can an observer work when the observability rank is only 9?</summary>

The observer predicts motion from the model and the motor commands after clipping. It then uses the difference between the measured and predicted angles and rates to correct the estimate.

| Quantity | Formula |
|---|---|
| Observer dynamics | $\dot{\hat x}=A\hat x+Bu_{\mathrm{sat}}+L(y-C\hat x)$ |

| Property | Lab result | Meaning |
|---|---|---|
| Controllability | 10/10 | The four inputs can steer the linear plant through all ten state directions over time |
| Observability | 9/10 | One combination of initial states leaves no signature in the six measurements |
| Detectability | Yes | That hidden direction has stable error dynamics |
| Integral-augmented controllability | 13/13 | The three additional integrated errors can be included in pole placement |

Remember the equal motor increments in section 1? A common initial thrust error on all four motors produces no torque. Even with known commands, attitude sensors cannot distinguish that error. With identical 0.05 s motor time constants, its nominal error decays as $e^{-20t}$. A persistent unknown thrust bias could still go undetected.

[The observer design](MATLAB/observer_design.m) places nine observable poles and leaves the hidden pole at −20. In the nominal model, the estimation error obeys $\dot{e}_x=(A-LC)e_x$. An unmodeled external torque adds a forcing term, so a stable observer can still show a persistent rate estimation error during a disturbance.

</details>

<details>
<summary>7. How can one controller finish closer but track worse overall?</summary>

| Metric | How to read the graph |
|---|---|
| Rise time | Time from 10% to 90% of the requested change |
| Settling time | Time until the trace enters and stays in the specified band, here ±2% |
| Overshoot | Furthest excursion past the target as a percentage of the step size |
| Integrated absolute error (IAE) | Total unsigned area between the angle and target, in rad·s |
| Final absolute error | Vertical gap at the last sample, in radians |
| Motor-seconds | Add each motor’s clipped duration once. Two motors clipping for 0.5 s together count as 1 motor-second |

| Quantity | Formula |
|---|---|
| Integrated absolute error | $\mathrm{IAE}=\int_0^T \lvert r_{\mathrm{target}}(t)-y(t)\rvert dt$ |
| Final absolute error | $e_{\mathrm{final}}=\lvert r_{\mathrm{target}}(T)-y(T)\rvert$ |

In the [five-second torque-step test](validation/comparison.csv), PID accumulated 0.29849 rad·s of roll error and enhanced feedback accumulated 0.41911 rad·s. At the last sample, enhanced feedback was closer by about a factor of eleven (0.0000544 versus 0.000594 rad). Imagine shading the entire gap between two curves, then measuring only the last vertical slice.

The two controllers shape commands differently. The browser scores against the original targets, so deliberate smoothing contributes to the measured error. For disturbance rejection alone, compare disturbed and clean trajectories at matching times.

</details>

## Engineering reference

<details>
<summary>Why yaw changes when the drone pitches</summary>

For the roll–pitch–yaw convention used here, the body rates are $p,q,r$. The heading rate is

| Quantity | Formula |
|---|---|
| Euler yaw rate | $\dot{\psi}=\frac{q\sin\phi+r\cos\phi}{\cos\theta}$ |

Near level hover, $\dot{\psi}\approx r$. At 50° roll and 30° pitch, $\dot{\psi}\approx 0.885q+0.742r$. The rates themselves can vary throughout the maneuver.

</details>

<details>
<summary>All six maneuver sizes and the coupling tests</summary>

Each entry is the eight-second mean absolute angle error divided by that axis’s target magnitude, expressed as a percentage and averaged equally across the three axes. Lower is better.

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

</details>

## Run locally

Extract the repository ZIP and open [docs/index.html](docs/index.html) with the three JavaScript files beside it.

<details>
<summary>MATLAB, Simulink, browser checks and project folders</summary>

### Reproduce with MATLAB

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

### Reproduce without MATLAB

From the root with Node.js 22 or later:

```sh
node tools/sweep.cjs
node tools/extreme.cjs
```

The commands regenerate docs/sweep.csv and validation/extreme.csv. The latter uses false for hover, rot for rotational products alone, kin for Euler kinematics alone and true for both. The JavaScript simulator uses fixed-step fourth-order Runge–Kutta at 1 ms, saved optimized gains, a fixed observer gain from the archived MATLAB comparison, 50 ms motor lag and torque steps of −0.01 N·m per axis at 2 s when selected. The cap test limits each motor to 6 N. The displayed targets precede command shaping.

### Validation and limitations

[Simulink reproduction](validation/reproduction.csv) recorded 18 matching rows for the selected gains. [Browser comparison](validation/engine_errors.csv) compares six full-model cases at 1 ms intervals against the original MATLAB trajectories, linearly interpolated to the common grid. Maximum differences were below 3.8e−7 rad in attitude, 6.2e−6 rad/s in body rates and 1.7e−5 N in motor commands. These checks cover the original command over five seconds. Run `python tools/check_sweep.py` to verify the extended sweep means and selected metrics for all six largest-maneuver axis rows. The sweep comparison checks summary metrics, not pointwise agreement over eight seconds. To repeat the browser check, install NumPy and SciPy, then run:

```sh
python tools/check_traces.py "RESULTS/final_RUN_ID/traces.mat"
```

Use the directory from report.folder. The original raw histories remain outside Git. The PID uses outer angle P and inner rate PI with zero derivative gains. Enhanced feedback uses a 10-state observer, three integrated errors, matrix anti-windup and reference slew limiting. The controllers manage rates differently. Scores are specific to these designs and test weights.

### Repository map

- **main.m** initializes the lab. **MATLAB/** contains controller designs, tuning and current comparisons.
- **MATLAB/experiments/** holds earlier analyses, anti-windup tests and the optional signal-logging setup. Logging already exists. The setup script edits model settings.
- **SIMULINK/** contains PID, original feedback and enhanced feedback models.
- **RESULTS/** tracks only the selected gain bundle. Historical machine paths have been redacted. Run paths are computed locally.
- **validation/** contains archived comparison metrics, trial scores, numerical checks and the figure.
- **docs/** is the static site. To host on GitHub Pages, use the main branch and /docs as the source. No secrets or server are needed.
- **tools/** contains the numerical checks and sweep runner.

</details>
