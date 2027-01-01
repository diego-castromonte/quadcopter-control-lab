# Quadcopter Control Lab

Search with Ctrl+F.

## Reading the simulation

### What did I build?

A virtual quadcopter that turns in place. I give two controllers the same final angles and compare their motion and motor thrust. This model leaves out position and altitude.

### Roll, pitch and yaw

Roll tips one side down. Pitch lifts or lowers the nose. Yaw changes which way the nose points.

### Angle vs. rate

On an angle graph, height tells you the angle. Slope tells you how fast that angle changes. A flat line at 10° means the drone is tilted and holding still.

### Reading the simulation · attitude and rates

The drone rotates in place. Near level, the body rates p, q and r are close to the slopes of the roll, pitch and yaw graphs. At large tilts, pitching about the drone’s own axis can also change its heading.

## PID

### Reading the simulation · Cascaded PID

The outer P loop asks for a rotation rate. The inner PI loop uses the current and accumulated rate error to request torque. The derivative gains are zero. Rate feedback can still brake the drone.

### Try it · watch roll and p

Pause halfway through a roll. Look at the blue roll curve, then select p at the same instant. Near level, the curve flattens as the roll rate approaches zero.

### How do the two loops turn the drone?

The outer P loop sees a 10° target and a 6° roll. It turns the 4° gap into a requested roll rate. The faster inner PI loop compares that request with the measured rate and asks for torque.

### What makes it brake?

At the target, the outer loop asks for zero roll rate. If the drone is still rolling at +20°/s, the inner loop sees −20°/s of error. Its proportional term pushes back even though D is zero.

### Integral · I

This PI loop adds up rate error over time. If a steady disturbance keeps pushing the drone, the stored correction can keep pushing back even after the error reaches zero.

### Saturation and anti-windup

A 6 N motor limit clips a 7 N request to 6 N. The controller estimates how much torque the motors can deliver and uses the difference to unwind the stored correction.

### Damping · zeta · ζ

Watch the peaks after the drone crosses the target. In a simple second-order response, more damping reduces ringing. Raising integral gain can increase ringing.

### Derivative · D · driving with my foot on the brake

Think of driving toward a stop sign. A little braking helps me stop smoothly. Too much feels like driving with my foot on the brake the whole way. I might still get there, but it takes longer.

**When does it brake?** As soon as the measured angle changes. At a steady +20°/s, the same derivative gain gives the same braking at 5° and 28°. The P term knows how far I am from the target. The D term responds to how fast I am turning.

**What if a gust hits?** Braking can reduce the first swing away from level. It can also slow the turn back. Measure both peak deviation and recovery time.

**Damping ratio ζ** describes a mode of the system. The derivative gain can change damping. Doubling the gain does not necessarily double ζ.

**Anti-windup** limits stored integral action when a command clips. Derivative feedback can act even when nothing clips.

### Natural frequency · wn · ωn

Hold damping fixed and increase natural frequency. The standard second-order response squeezes horizontally and reaches the target sooner. Motor lag and limits can slow the real response.

### Roll equations near hover

Requested rate = Angle P × (target angle − measured angle). Rate error = requested rate − measured rate. Requested torque = Rate P × rate error + I. The I term changes at Rate I × rate error + anti-windup gain × (limited torque − requested torque).

## State feedback

### Reading the simulation · Enhanced state feedback

The observer estimates three angles, three body rates and four thrust changes from hover. Feedforward uses the ramped target. Feedback uses the estimated motion to correct the motor commands. Integrated angle error helps counter a steady torque.

### Try it · watch disturbance recovery

Select the torque step at 2 s. Watch the orange angle curve move away from the dashed target and recover. Switch to Motor thrust to see how the motors compensate.

### SF · What does the controller use?

Ten states describe the drone at each instant. Three angles tell us its orientation, three body rates tell us how it turns, and four motor thrusts tell us what the motors are producing relative to hover.

### State space · A, B, C, D

A describes how the states evolve. B tells us how four motor commands change them. C selects the six measured angles and rates. D is zero because the motors take time to respond.

### K, N and the target

N uses the requested angles to start the turn. K uses the estimated state to correct it. For example, a high roll rate can call for braking even before the target is reached.

### Controllability · rank 10 of 10

Can the four motor commands steer all ten state directions over time? Yes, in the linear hover model. That lets us choose all ten feedback poles in the ideal model. Real thrust limits still restrict how quickly we can move.

### Observability · rank 9 of 10

Can we reconstruct the starting state from known commands and a history of angles and rates? Only nine independent directions. Different thrusts can create visible rotation. One equal change across all four motors stays hidden.

### What does adding 1 N to every motor do?

Imagine each actual thrust rises from 5.75 N to 6.75 N. Total thrust rises from 23 N to 27 N. The extra twisting effects cancel, so the drone can stay level. A free, level drone would accelerate upward. Our rotation-only model has no altitude to display.

### Why is that change hidden?

We know the motor commands. Imagine two drones receiving identical commands, but one starts with 1 N more actual thrust per motor. Their angle and rate readings match as the extra thrust fades. Those readings alone cannot tell which drone started higher in thrust.

### Detectability · why −20?

The hidden thrust error fades on its own. That makes the hover model detectable. The motor time constant is 0.05 s, so the hidden pole is −1/0.05 = −20 per second. After 0.05 s about 37% of that error remains.

### Pole placement · what can we change?

Controllability lets K move controller poles. The observer gain L can move the nine visible observer poles. The hidden observer pole stays at −20. Detectability means that fixed pole is already stable.

### Integral · Ki

We add up roll, pitch and yaw angle errors separately. These three memories take the controller design from 10 to 13 states. They help cancel steady disturbances.

### Saturation and anti-windup

A motor asked for 7 N can deliver only 6 N under the stress cap. The anti-windup gain maps the four motor shortfalls into corrections for the three angle integrators.

### Damping · zeta · ζ

When we pick a pair of feedback poles, damping controls how much that mode rings. More damping usually reduces overshoot for a simple second-order response. Other poles also affect the drone.

### Natural frequency · wn · ωn

At fixed damping, a larger natural frequency makes that pole pair respond faster. Faster poles can demand more thrust. The reference ramp also affects settling time.

### Control equation

Δu = N r − Kₓ x̂ − Kᵢ z. The motor command above hover combines the ramped target r, estimated state x̂ and accumulated angle error z.

### Integral equation

dz/dt = r − angles + Kₐw (limited command − requested command). When the motors can deliver the request, the last term is zero.

## Observer

### What does an observer do?

It estimates what the drone is doing right now. Every update, it predicts the next state from the motor commands, checks that prediction against the sensors, then corrects the estimate.

### Example · the motor is still speeding up

You request 7 N from a motor producing 5 N. With no clipping, the model predicts about 6.26 N after 0.05 s. The observer uses that prediction because the command alone cannot tell us the current thrust.

### Where does L come in?

Suppose the observer predicts 8° roll and the sensor reads 10°. The difference is +2°. L tells the observer how that difference should change its estimates. K then uses those estimates to command the motors.

### Why estimate measured angles?

Our ideal simulation supplies exact angle and rate readings. We can use them directly. With noisy sensors, an observer can combine predictions and measurements. A poor prediction can also make the estimate worse.

### 175% experiment · same ramp

In the clean 8 s simulation, the hover observer gave 22.38% mean tracking error. Using exact angles alone gave 11.85%. The nonlinear observer gave 11.96%. These are tracking errors across three axes.

### Why did the nonlinear observer help?

It accounts for how tilt changes the connection between body rates and angle changes. With matching dynamics, identical starting states and no noise or disturbance, the prediction can follow the simulated drone exactly.

### Kalman filter · noise and bias

Noise makes readings bounce around. Bias shifts them consistently. A Kalman filter weighs the prediction and measurements using their uncertainty. Bias may need its own state and an independent measurement.

### Motor time constant

The motor time constant is 50 ms. After that time, thrust has covered about 63% of the gap to a steady, achievable command.

## Rotations

### Euler angles · three turns

Imagine holding a toy drone. Point its nose east, tilt the nose up, then roll it onto its side. Yaw, pitch and roll describe those ordered turns. The three numbers describe how the drone is oriented now.

### Why do body rates differ from angle rates?

Imagine rolling onto your side by 90°. The axis through the roof now points sideways. Turning around that axis tips the nose up or down. The same body rotation would change heading if you were level.

### Gimbal lock · nose straight up

Point the nose straight up. Rolling around the nose and turning around the world’s vertical axis now use the same line. Several roll and yaw pairs describe the same pose. The drone can still rotate.

### Quaternion · one turn

Imagine getting from level to the same final pose with one turn around a tilted stick. A unit quaternion packs that axis and turn angle into four numbers. Together they describe one orientation.

### Why use a quaternion?

The simulator can update those four numbers even when the nose points straight up. We can still display Euler angles for easy reading, but those labels can jump near vertical.

### Did gimbal lock cause our 175% result?

The simulated pitch peaked near 47°, far from 90°. Our observer improved when we kept Euler angles and changed how it predicted motion.

### Yaw rate equation

Yaw rate = (q sin φ + r cos φ) / cos θ. Here q and r are body rates, φ is roll and θ is pitch. At level hover, yaw rate equals r. At 90° pitch the denominator reaches zero.

## Earlier simulator comparisons

### Reference ramp

A step requests 30° immediately. A ramp at 10°/s takes three seconds to request 30°. The lab scores against the final angle throughout. Select Shared ramp to give both controllers the same moving command.

### MAE vs. GapRMS

MAE measures distance from the target. GapRMS measures how much two simulations disagree. They can agree perfectly while both missing the target.

### Which controller won?

With a shared ramp at 175% and the original gains, PID averaged 10.00% tracking error and SF averaged 22.38% with the hover observer. Neither clipped in that clean test.

### Bayesian optimization

The optimizer uses earlier scores to choose which gains to test next. We also tested the selected gains on a reversed maneuver and a different motor limit.

### Try the observer test

Open Experiments in the top menu and choose Observer test. Change SF feedback from Hover observer to Nonlinear observer. Compare the pitch traces and mean errors.

## Experiments

### 01 · Why does a level drone tilt?

**What changed**  
Held roll at 0° and injected either gyro noise or a steady +1°/s measurement bias. The angle measurement stayed accurate.

**What we measured**  
After 5 s of bias, PID held −0.267°. State feedback (SF) returned essentially to 0°. The original outer P gain predicts −1/3.7406 = −0.267°.

**What it led to**  
The rate loop can read zero error while the drone is tilted. Try integrating angle error too.

### 02 · Can an outer integrator fix it?

**What changed**  
Added an integral gain of 4 in the roll angle loop. The inner rate PI stayed the same. We call this PI-PI.

**What we measured**  
Final roll under bias fell from −0.26732° to −0.000031°. The gyro still reported an extra 1°/s.

**What it led to**  
The stored correction compensates for the bias while the angle reading is reliable. Check what happens in a large turn.

### 03 · What did that correction cost?

**What changed**  
Commanded roll, pitch and yaw together at 0.5, 0.3 and 0.2 rad. No sensor errors or disturbance.

**What we measured**  
Roll overshoot rose from 0% to 47.908%. The drone reached about 42.37° on a 28.65° command. Settling rose from 1.157 to 3.804 s.

**What it led to**  
A large request exceeds the rate limit. The integrator can keep accumulating while the command is clipped. Test anti-windup.

### 04 · Which way should anti-windup push?

**What changed**  
Fed the limited roll rate minus the requested rate back before the outer integrator. Tested the sign by setting the gain to zero, then reversing it.

**What we measured**  
The wrong direction gave 699.31% overshoot. Zero gain reproduced 47.908%. Corrected wiring with gain +4 gave 0.0537% and 1.930 s settling.

**What it led to**  
Positive clipping needs a negative correction. The original PID still settled faster. Recheck bias rejection.

### 05 · Did the bias fix survive?

**What changed**  
Repeated the level-hold test with and without outer anti-windup.

**What we measured**  
Both PI-PI versions peaked at 0.24092° under bias and ended at −0.000031°. Noise peaks matched at 0.040703° for this seed.

**What it led to**  
That matches what we expect below the rate limit. Next, push the drone with real simulated torque.

### 06 · How much did the torque step move it?

**What changed**  
Applied a sustained torque at 2 s and compared each response with its own clean run. Recovery means staying within 2% of the target.

**What we measured**  
Roll recovery took 0.529 s for SF, 0.580 s for PI-PI with anti-windup and 0.651 s for PID. Plain PI-PI missed the target by up to 9.64°, yet its disturbed and clean traces differed by only 0.676° at most.

**What it led to**  
The original maneuver was still settling. Separate tracking error from the effect of the disturbance. Then restrict motor thrust.

### 07 · How much thrust is left?

**What changed**  
Reduced the maximum per motor to 6 N. Hover uses about 5.749 N, leaving 0.251 N of upward margin per motor.

**What we measured**  
SF recovered roll in 0.570 s, PI-PI with anti-windup in 0.668 s and PID in 0.747 s. SF accumulated 1.5012 motor-seconds of clipping versus 1.3122 for each PID variant.

**What it led to**  
Two motors clipping for 0.5 s each count as one motor-second. Faster recovery can coexist with more clipping. Next, try extra braking.

### 08 · Does more braking help?

**What changed**  
Swept outer derivative gain from 0 to 2 for roll alone. Used a 0.02 s filter on measured angle. Think of driving with your foot on the brake the whole way. It resists motion even far from the stop sign.

**What we measured**  
At Kd = 0.25, settling improved from 1.987 to 1.489 s but overshoot rose from 0.049% to 1.588%. At 2, disturbance peak fell to 0.232° while settling reached 6.339 s.

**What it led to**  
In the ideal rate-tracking approximation, ζ = Kp / (2√(Ki(1 + Kd))). Extra braking can lower this damping ratio. Check how the derivative reacts to noise.

### 09 · Can steady roll hide noisy commands?

**What changed**  
Compared Kd = 0, 0.1 and 0.25 with five matched noise seeds. Used 0.1° angle noise and 0.5°/s gyro noise at 100 Hz, separately and together.

**What we measured**  
With both sensors noisy, increasing Kd from 0 to 0.25 lowered roll RMS from 0.02318° to 0.02059°. Command ripple rose from 0.00356 to 0.00879 N.

**What it led to**  
The drone held level more closely while its commands fluctuated more. Ripple does not measure battery consumption. Include both in the tuning score.

### 10 · Which gains balance the tradeoffs?

**What changed**  
Ran Bayesian optimization on a separate roll-only model. Scored tracking 25%, disturbance and bias 25%, noise 20%, effort 15% and thrust limits 15%, plus a peak-rate penalty. Lower scores are better.

**What we measured**  
The first search lost on a reversed turn. The second trained on three sizes and chose Kd = 0 alongside new PI gains. On two fresh tests, mean score fell from 0.793 to 0.690, down 12.9%.

**What it led to**  
On −0.42 rad, settling slowed from 1.380 to 1.883 s. On +0.29 rad it improved from 2.199 to 1.252 s. Noise RMS rose in both. See 10B for the Simulink results. The browser simulator still uses its original controllers.

### 10A · Why did eight sensor samples fail?

**What changed**  
Checked the recorded measurement minus the true signal against the scheduled noise halfway through every 10 ms hold.

**What we measured**  
Eight of 800 angle samples matched the previous value. The failures repeated every 0.25 s from 4.145 to 5.895 s. That pattern suggested a timestamp boundary issue.

**What it led to**  
Built time vectors from integer ticks and moved positive workspace noise timestamps 1 ns earlier. Kept the 100 Hz source and original tolerance. All 36 validation runs completed.

### 10B · Did the gains transfer to Simulink?

**What changed**  
Compared the original Kd = 0.1 configuration and the new Kd = 0 candidate across two roll scenarios. Several other gains changed too. Each configuration ran nine simulations per scenario.

**What we measured**  
At −0.42 rad, the score improved 2.52% but settling slowed from 1.380 to 1.883 s. At +0.29 rad, the score improved 22.99% and settling shortened from 2.199 to 1.252 s. Mean score fell from 0.78692 to 0.69077, a 12.22% reduction.

**What it led to**  
Overshoot and command ripple fell in both scenarios. True roll RMS under combined sensor noise rose about 14–16%. Keep the baseline for comparison. Run the native MATLAB search next and reserve fresh scenarios for a final check.

| Target | Gains | Score | Settling (s) | Overshoot (%) | Noise RMS (°) | Ripple (N) |
|---|---|---:|---:|---:|---:|---:|
| −0.42 | Baseline | 0.82809 | 1.380 | 0.64065 | 0.026922 | 0.0051484 |
| −0.42 | Candidate | 0.80726 | 1.883 | 0.01067 | 0.030743 | 0.0044420 |
| +0.29 | Baseline | 0.74574 | 2.199 | 4.0928 | 0.024981 | 0.0051508 |
| +0.29 | Candidate | 0.57427 | 1.252 | 0.093468 | 0.028951 | 0.0044694 |

Noise and ripple come from separate level-hold runs using different seed sets for the two scenarios. The reported score reduction compares means, with equal weight for both scenarios. Source run `balanced_20261231_171057_496`.

### 11 · Did MATLAB keep the derivative?

**What changed**  
MATLAB tuned eight roll parameters together, starting with the baseline and the earlier zero-D candidate. We used the same two Simulink validation cases as in 10B. Lower scores are better.

**What we measured**  
MATLAB kept a small Kd of 0.026225. The mean score fell from 0.78692 to 0.69320 (11.91%). The earlier zero-D set scored 0.69077. Compared with baseline, peak disturbance deviation fell about 23% in both cases, but roll noise RMS rose 10–12%.

**What it led to**  
The −0.42 rad turn took 0.519 s longer to settle. The +0.29 rad turn settled 0.866 s sooner. To isolate the effect of braking, keep the new settings fixed and switch only Kd to zero. Then compare on fresh commands and noise seeds.

| Roll target | Baseline | Earlier zero-D set | MATLAB set |
|---|---:|---:|---:|
| −0.42 rad | 0.82809 | 0.80726 | 0.80657 |
| +0.29 rad | 0.74574 | 0.57427 | 0.57982 |

The estimated training objective of 0.76673 is separate from these validation scores. We compared the mean of the two scores with the baseline mean. These cases have been reused, so this comparison is preliminary.

| MATLAB setting | Outer angle | Inner rate |
|---|---:|---:|
| Kp | 4.8291 | 0.25412 |
| Ki | 5.9294 | 0.43446 |
| Kd | 0.026225 | 0 |
| Kaw | 4.9582 | 1.7616 |

Outer filter time constant 0.052179 s. Values rounded as displayed. Keep the saved MAT file for full precision.

### 12 · Is the extra braking worth keeping?

**What changed**  
Switched only the outer roll derivative gain from 0.026225 to 0. The other seven settings stayed fixed. In these 36 simulations, Baseline means D on and Candidate means D off.

**What we measured**  
Without D, settling took 51 ms longer at −0.42 rad and 84 ms longer at +0.29 rad. Motor command ripple fell about 4.4% in both. Overshoot fell too, from already below 0.1%. Mean score rose from 0.69320 to 0.69704, a 0.55% penalty.

**What it led to**  
The extra braking helped roll settle sooner and reduced peak disturbance deviation by about 1.4%. Both score changes stayed within our 1% guideline. Carry PI-PI with anti-windup forward as the simpler option and compare it with D on during simultaneous roll, pitch and yaw. These tests reused two roll cases.

| Target (rad) | D | Score ↓ | Settling (s) | Overshoot (%) | Roll noise RMS (°) | Command ripple (N) |
|---|---|---:|---:|---:|---:|---:|
| −0.42 | On | 0.80657 | 1.899 | 0.020923 | 0.029704 | 0.0047786 |
| −0.42 | Off | 0.81191 | 1.950 | 0.013918 | 0.030157 | 0.0045690 |
| +0.29 | On | 0.57982 | 1.333 | 0.089249 | 0.028097 | 0.0048107 |
| +0.29 | Off | 0.58216 | 1.417 | 0.054257 | 0.028410 | 0.0045968 |

A smoother motor command did not guarantee a steadier angle. Roll noise RMS rose slightly in both matched seed sets. The peak body rate and cumulative motor clipping duration were unchanged at the displayed precision. Source run `balanced_20261231_173340_829`.

### 13 · Does roll still need D when pitch and yaw move?

**What changed**  
Commanded all three angles together. Two maneuvers × four conditions × three controllers gave 24 runs of 8 s each. We tested clean tracking, a sustained torque step at 2 s, a 6 N motor cap, and both together. Only the roll controller changed.

**What we measured**  
All three ended inside the 2% band on every axis. Original PID had the lowest mean error (6.7227%). The tuned roll loop without D had the smallest worst torque gap (0.67154°). Switching D on reduced mean error by just 0.0155 percentage points and raised worst overshoot from 0.0210% to 0.0289%.

**What it led to**  
Keep original PID as the tracking benchmark. Carry the simpler tuned PI-PI roll loop with anti-windup into the hover stability check. The torque gap compares each disturbed trace with its own undisturbed run at the same cap. These tests did not include sensor bias, position control or flight hardware.

| Controller | Mean error (%) | Worst overshoot (%) | Worst torque gap (°) | Cap + torque (motor-seconds) | Misses |
|---|---:|---:|---:|---:|---:|
| Original PID | 6.7227 | 0.000648 | 0.72683 | 1.2130 | 0 |
| Tuned roll with D | 6.9741 | 0.028904 | 0.67182 | 1.2250 | 0 |
| Tuned roll without D | 6.9896 | 0.021005 | 0.67154 | 1.2245 | 0 |

Mean error averages time-integrated absolute tracking error normalized by run length and target magnitude. Worst overshoot covers the undisturbed runs. A miss means the last sample was outside the 2% band. Zero misses alone cannot establish stability. Both tuned variants retained the original pitch and yaw control. Source run `three_axis_20261231_174856_847`.

### 14 · Where do the five roll poles come from?

**Count the states**  
Near level hover, count five things that carry history. The drone has an angle and a rotation rate. The motors take time to develop torque. The two PI loops each remember an accumulated correction.

**What the math predicts**  
Prediction with D off and no clipping. The five poles are −6.835, −5.337 ± 10.401j and −1.620 ± 0.365j per second. The real parts are negative. A 1° command can still peak at 1.24° before returning to 1°.

**Simulink check**  
Simulink matched the prediction to within 8 × 10⁻¹⁴ degrees for both +1° and −1°. No motor clipped. PeakGap compares two traces. Overshoot compares roll with the target. Both traces can agree while both exceed the target. The rate command first reaches its limit near a 5.70° step.

#### Cheat sheet · five states, five rows

| State | What it remembers | Unit |
|---|---|---|
| $\phi$ | How far the drone has rolled | rad |
| $p$ | How fast the body is rolling | rad/s |
| $\tau$ | Roll torque the motors actually deliver | N·m |
| $z_p$ | Inner PI correction to torque | N·m |
| $z_\phi$ | Outer PI correction to requested rate | rad/s |

All four motors contribute. With the same first-order time constant and no clipping, their roll-producing combination follows one first-order equation. This is a reduced roll model. Collective thrust, pitch, yaw and the unused derivative filter are omitted.

**Read one equation at a time.** Let $r$ be the target roll here. $P,I$ are angle gains. $K,H$ are rate gains. Each integral state already includes its gain.

| Step | Formula |
|---|---|
| Angle error | $e=r-\phi$ |
| Requested roll rate | $p_c=P e+z_\phi$ |
| Rate error | $e_p=p_c-p$ |
| Requested torque | $u=K e_p+z_p$ |

| Row | State derivative |
|---|---|
| 1 · motion | $\dot\phi=p$ |
| 2 · rotation | $\dot p=(\tau-bp)/J$ |
| 3 · motor lag | $\dot\tau=(u-\tau)/T$ |
| 4 · rate memory | $\dot z_p=H e_p$ |
| 5 · angle memory | $\dot z_\phi=I e$ |

**How to reconstruct A.** Substitute the commands into the five rows. Group terms in state order. The coefficients multiplying the target go in B. For example, row 2 is $[0,-b/J,1/J,0,0]$. The MATLAB check shows all five rows. The closed-loop matrix already includes feedback, so use eig(A) directly.

**What if the peak looks high?** A 0.24° excursion above a 1° target is 24% overshoot. The earlier large maneuver hit the rate limiter and activated anti-windup. The small command is designed to stay below that limit. Stable describes decay over time, not a promise about the peak.

**Troubleshooting.** Check that the saved Experiment 11 gain row is Candidate, outer Kd is forced to zero, angles are in radians inside the model, and MaxMotorClip_N is zero. This test checks a local response. It cannot prove stability of the entire nonlinear aircraft.

#### What the simulation confirmed

| Target | Final angle | Peak difference from model | Motor clipping |
|---|---|---|---|
| +1° | +1° | 6.6195 × 10⁻¹⁴° | 0 N |
| −1° | −1° | 7.7526 × 10⁻¹⁴° | 0 N |

For pure roll from rest, pitch and yaw remain zero. The rotational cross terms vanish. With no clipping, the matching equations explain the close agreement. This checks the implementation under these conditions. It does not measure hardware accuracy.

#### Why can a small turn have more percent overshoot?

The model requests a peak rate of 0.087734 rad/s per degree of step while the limiter is inactive. Divide 0.5 by 0.087734 to get about 5.70°. Above this step size, the controller clips the requested rate and anti-windup changes the stored correction. That limit is separate from motor thrust clipping.

A separate roll-only numerical sweep using rounded gains, a 1 ms step and the same rate limit predicted these responses. Only the ±1° traces were checked against Simulink in this experiment.

| Step | Peak angle | Overshoot |
|---|---|---|
| 1° | 1.241° | 24.10% |
| 5° | 6.205° | 24.10% |
| 6° | 7.369° | 22.81% |
| 10° | 10.370° | 3.70% |
| 15° | 15.016° | 0.11% |

For small path corrections, review the extra angle in degrees alongside percent overshoot. A 5° command can miss by more degrees than a 10° command.


### 15 · Which roll step overshot the most?

**What changed** Kept the tuned PI–PI roll gains and anti-windup fixed, with D off. Tested 12 positive roll steps from level. For each one, subtract the target from the highest angle reached.

**What we measured** The 6° step peaked at 7.3685°, the biggest extra angle in this sweep. The 1° and 5° steps both overshot by 24.1%, but that means 0.241° and 1.205° respectively. PeakGap grew to 26.743° at 30°. All 12 finished at their targets to the precision shown.

**What it led to** Keep 1°, 6° and 15° as checks before retuning. They cover a small correction, the transition into rate limiting and a larger turn. For path following, check the extra degrees and how long they last.

Seven warnings. The unrestricted model requests about 0.087734 rad/s per degree. Divide the 0.5 rad/s command limit by that number to get 5.70°. Seven steps crossed it, starting at 6°. The limiter caps the requested rate and anti-windup adjusts the integral. Motor clipping stayed at 0 N throughout.

PeakGap means the largest separation between the two roll traces at the same instant. At 30°, the traces were up to 26.743° apart during the turn, yet Simulink peaked only about 0.003° above target.

| Target | Overshoot | Extra roll (approx.) |
|---:|---:|---:|
| 0.5° | 24.101% | 0.1205° |
| 1° | 24.101% | 0.2410° |
| 2° | 24.101% | 0.4820° |
| 3° | 24.101% | 0.7230° |
| 5° | 24.101% | 1.2050° |
| 6° | 22.808% | 1.3685° |
| 8° | 11.767% | 0.9414° |
| 10° | 3.6985% | 0.3699° |
| 15° | 0.10661% | 0.0160° |
| 20° | 0.023258% | 0.0047° |
| 25° | 0.012866% | 0.0032° |
| 30° | 0.0096285% | 0.0029° |


### 16 · Does the same controller work with different roll inertia?

**What changed** Moving mass away from the roll axis makes it harder to start and stop rotation. We varied roll inertia Jx by ±20% around 0.020 kg·m² in Simulink. We held the PI–PI gains fixed, kept D off and tested 1°, 6° and 15° steps.

**What we measured** All nine runs settled. At 6°, extra roll more than doubled from 0.880° to 1.817° across the inertia range, while settling stayed near 2.12 s. At 15°, extra roll stayed below 0.025° but settling took 0.306 s longer. All three 1° traces matched the reduced model within 1.2 × 10⁻¹³°.

**What it led to** Check both peak angle and settling time. A larger inertia means the same braking torque slows rotation less quickly. The 15° turn also hits the rate limit, so small-step behavior alone cannot predict it. Keep these nine runs as a baseline when testing motor lag. 

**Repeat the test** Run `main`, then `R16 = compare_roll_inertia;`. Settling means entering and staying within ±2% of the target through 8 s. Compare times for the same target because the band widens with step size.

| Target | Jx (kg·m²) | Extra roll | Overshoot | Settling |
|---:|---:|---:|---:|---:|
| 1° | 0.016 | 0.15405° | 15.405% | 2.136 s |
| 1° | 0.020 | 0.24101° | 24.101% | 2.137 s |
| 1° | 0.024 | 0.31923° | 31.923% | 2.143 s |
| 6° | 0.016 | 0.87991° | 14.665% | 2.122 s |
| 6° | 0.020 | 1.3685° | 22.808% | 2.118 s |
| 6° | 0.024 | 1.817° | 30.283% | 2.120 s |
| 15° | 0.016 | 0.024684° | 0.16456% | 1.040 s |
| 15° | 0.020 | 0.015992° | 0.10661% | 1.199 s |
| 15° | 0.024 | 0.014251° | 0.095008% | 1.346 s |

**Model check** Maximum differences at 1° in ascending inertia order were 1.1335e−13°, 6.6169e−14° and 6.0174e−14°. These measure agreement between models. The 31.923% overshoot measures agreement with the target. Both models can predict the same overshoot.

The ±20% range is a sensitivity test. Hardware uncertainty and acceptable tracking limits still need to be established.


### 17 · What if the motors respond more slowly?

**What changed** Held roll inertia at 0.020 kg·m² and kept the same PI–PI gains. Tested 1°, 6° and 15° steps at four motor time constants. At one time constant, a first-order motor has made about 63% of a commanded thrust change.

**What we measured** All 12 Simulink runs settled. Doubling the motor time constant from 50 to 100 ms raised the 6° peak from 7.37° to 8.60°. The motors take longer to reduce torque when the controller asks them to brake. At 15°, overshoot stayed below 1.2% across all four cases.

**What it led to** Check the full set of poles. From 50 to 75 ms, the rightmost real part barely changed, yet 1° overshoot rose from 24.1% to 34.4%. A faster oscillation was losing damping. At 100 ms it became the slowest to decay. Next, vary motor lag and inertia together with the same gains.

**Repeat** Run `main`, then `R17 = compare_motor_lag;`. Settling uses a ±2% band through 8 s.

| Motor time constant | Target | Extra roll | Overshoot | Settling |
|---:|---:|---:|---:|---:|
| 25 ms | 1° | 0.21093° | 21.093% | 2.130 s |
| 25 ms | 6° | 1.2243° | 20.405% | 2.117 s |
| 25 ms | 15° | 0.017869° | 0.11913% | 1.147 s |
| 50 ms | 1° | 0.24101° | 24.101% | 2.137 s |
| 50 ms | 6° | 1.3685° | 22.808% | 2.118 s |
| 50 ms | 15° | 0.015992° | 0.10661% | 1.199 s |
| 75 ms | 1° | 0.3442° | 34.42% | 2.154 s |
| 75 ms | 6° | 1.9384° | 32.307% | 2.044 s |
| 75 ms | 15° | 0.01428° | 0.095203% | 1.151 s |
| 100 ms | 1° | 0.46338° | 46.338% | 2.539 s |
| 100 ms | 6° | 2.6031° | 43.385% | 2.539 s |
| 100 ms | 15° | 0.17619° | 1.1746% | 1.653 s |

**Why look at all five poles?** Each pair can decay at a different speed. The rightmost real part tells us which mode fades last. It cannot tell us how high the first peak will be. In the reduced model, the higher-frequency pair moved closer to the imaginary axis and lost damping.

| Time constant | Motor pole (1/s) | Rightmost real part (1/s) | Higher-frequency pair (approx., 1/s) | Damping ratio of that pair |
|---:|---:|---:|---:|---:|
| 25 ms | −40 | −1.6128 | −7.20 ± 5.44i | 0.798 |
| 50 ms | −20 | −1.6201 | −5.34 ± 10.40i | 0.457 |
| 75 ms | −13.333 | −1.6279 | −2.66 ± 10.25i | 0.251 |
| 100 ms | −10 | −1.3127 | −1.31 ± 9.63i | 0.135 |

The pair and damping estimates use rounded gains. Check the original poles in `R17.poles`, one column per time constant. For a pole p, damping ratio is −real(p)/abs(p).

**Verification** The four 1° peak model gaps in degrees were 2.6864e−13, 6.6169e−14, 9.0816e−14 and 2.4536e−13. Agreement checks the simulations. It does not establish the time constant of a physical motor.

### 18 · How often does the roll controller meet both limits?

I varied roll inertia from 0.016 to 0.024 kg·m², motor lag from 25 to 100 ms and the roll step from 1° to 15°. I used 500 independent uniform draws with seed 18. The provisional limits were 2° of extra roll and 3 s to enter and stay within ±2% of the target through 8 s.

474 of 500 passed (94.8%). All 26 misses exceeded the angle limit. All random draws settled on time. Only 9 of 12 corners passed. At the highest inertia and lag, a 6° step peaked at 9.111° and settled in 3.474 s.

All three missed corners had 100 ms motor lag. At 6°, changing lag across its range changed extra roll by 1.288° on average, versus 0.812° for inertia. I kept both uncertainties in the tuning set. The largest checked MATLAB–Simulink gap was 0.000039°.

### 19 · Can I reduce overshoot without slowing the roll response?

I tested 15 gain pairs on the same 500 draws. Candidate 8 reduced angle Kp by 10% to 4.34615 and raised rate Kp by 10% to 0.279534. Integrators and anti-windup stayed fixed, with both derivatives off.

Candidates 7 and 8 each passed 490/500 and 11/12 corners with a median rise time of 227 ms. Candidate 8 had the smaller worst extra angle (2.338° versus 2.379°). On fresh seed 19 draws it recovered 11 cases and lost none. Median rise time increased by 0.5 ms and median settling time by 40.5 ms.

All 14 remaining misses exceeded the 2° limit. The last failed corner had 0.024 kg·m² inertia and 100 ms lag. A 6° request peaked at 8.792° and settled in 2.088 s. The best rate gains were at the top of the search range, so I will hold the angle loop fixed and study rate gain, poles and torque together.

| Seed 19 validation | Original | Candidate 8 |
| --- | ---: | ---: |
| Random passes | 475/500 (95.0%) | 486/500 (97.2%) |
| Corners | 9/12 | 11/12 |
| Nominal | 3/3 | 3/3 |
| Median rise | 228 ms | 228.5 ms |
| Median settling | 1.9285 s | 1.969 s |
| Worst extra roll | 2.620° | 2.486° |

These rates describe simulated steps from rest under the chosen input ranges. Flight reliability remains unmeasured. The 92% goal applies to random draws only. The original controller missed both limits on one validation draw, which counts as one failure.

### 20 · Why keep raising the gain after 500 passes?

I held angle Kp at 4.34615 and tested 18 rate gains relative to Experiment 18. At 1.25× all 500 tuning draws passed, yet the 6° command at high inertia and lag overshot by 2.3884°. Even 1.40× missed by 0.0507°.

At 1.50× (rate Kp ≈ 0.38118), all 12 corners and 3 nominal steps passed for the first time in the sweep. On 500 fresh draws I recovered 21 misses at a cost of 9.5 ms in median rise time and 35.5% more peak torque demand.

I kept 1.50× as the simulation baseline. At 10× the pass count stayed the same while peak demand rose to 1.2707 N·m. The next test should check whether sensor noise and delay consume the small remaining overshoot margin.

| Seed 20 comparison | Candidate 8 | Selected |
| --- | ---: | ---: |
| Fresh passes | 479/500 | 500/500 |
| Corners | 11/12 | 12/12 |
| Median rise | 221 ms | 230.5 ms |
| Median settling | 1.9625 s | 1.998 s |
| Worst random extra roll | 2.6842° | 1.7227° |
| Peak torque demand | 0.14127 N·m | 0.19139 N·m |
| Median RMS torque | 0.014304 N·m | 0.016602 N·m |
| Rate command limited | 323/515 | 321/515 |

The closest call came at 6.30° on the 0.05° grid with inertia 0.024 kg·m² and lag 100 ms. Roll peaked at 8.2268° and settled in 2.175 s. That leaves 0.0732° under the 2° limit. The rate command was limited for 58 ms. This is distinct from motor clipping.

Why can the peak improve while a pole moves right? A pole tells me how fast one mode decays. Its contribution to the peak also depends on how strongly the step excites that mode and how it appears in roll. The worst sampled real part moved from −1.531 to −1.1449 per second. Those local, unsaturated poles cannot predict the whole rate-limited response.

All 18 Simulink trace checks completed. The largest roll difference was 0.0000433912°. The pass counts describe this simulation sample with provisional limits of 2° extra roll and 3 s to settle within ±2%. Hardware performance remains unverified.

![MATLAB gain sweep and boundary test](RESULTS/roll20_console/sensitivity.webp)

The accompanying CSVs preserve the displayed console precision from run roll20_20261231_191424_093. Full precision remains in the local MATLAB output folder.

### 21 · When does a steady roll miss the target?

I froze the Experiment 20 gains and tested seven sensor conditions on the same 500 new draws. I added noise at 100 Hz with standard deviations of 0.1° and 0.5°/s. Bias magnitudes were 0.1° and 1°/s. These are assumed levels.

Clean feedback passed 500/500. With noise and both biases, 232/500 passed. All 268 misses violated the settling deadline. Two also exceeded 2° of extra roll. The 138 outside the band at 8 s are included in the 268.

I kept the gains as the simulation baseline. The next question is how to detect angle bias using calibration or an independent attitude reference.

| Condition | Passes | Rate | Time misses | Corners |
| --- | --- | --- | --- | --- |
| Clean | 500/500 | 100% | 0 | 12/12 |
| Gyro noise | 437/500 | 87.4% | 63 | 8/12 |
| Angle noise | 445/500 | 89% | 55 | 8/12 |
| Both noise | 402/500 | 80.4% | 98 | 8/12 |
| Gyro bias | 500/500 | 100% | 0 | 12/12 |
| Angle bias | 340/500 | 68% | 160 | 8/12 |
| Noise + both biases | 232/500 | 46.4% | 268 | 4/12 |

The settling rule requires true roll to enter ±2% by 3 s and stay there through 8 s. At 1° the tolerance is ±0.02°. A persistent 0.1° offset exceeds the band for commands below 5°. Noise can also push roll back outside after it first enters.

At 6.3° with +0.1° angle bias alone, mean measured roll over 6–8 s was 6.30002° while true roll averaged 6.20002°. The controller corrected the error it could see. With −1°/s gyro bias alone the same step overshot by 2.1575° even though all 500 random gyro-bias trials passed.

Only clean feedback and gyro bias alone exceeded the 92% random-draw goal. All 14 Simulink boundary checks agreed with the reduced model within 0.0000284886°. Agreement verifies the implementation. Performance under combined errors remains below goal.

Run roll21_20261231_213227_982. The summary contains selected columns at console precision. The original MAT file and individual runs remain local.

![Sensor results](RESULTS/roll21_console/sensors.webp)

### 22 · Does a better estimate improve tracking?

I replayed the same 500 random cases per condition with frozen gains and unchanged limits. Calibration averages 1,000 simulated readings over 10 seconds at rest on a known level surface. The observer estimates roll and residual gyro bias.

With both sensors noisy and biased, calibration alone recovered 167 cases and lost none. Median true roll RMS error over 6–8 s fell from 0.1031° to 0.0290°. All 101 remaining misses were settling misses. Of those, 100 involved commands below 5°.

Adding the Kalman filter reduced angle estimation RMS and torque ripple, but 19 fewer runs passed overall than with calibration alone. I kept calibration as the tracking benchmark. No method cleared 92% under combined stress. These are reduced-model results.

| Method | Passes | Rate | True RMS | Estimate RMS |
| --- | --- | --- | --- | --- |
| Raw | 232/500 | 46.4% | 0.1031° | 0.1405° |
| Kalman only | 217/500 | 43.4% | 0.1044° | 0.1017° |
| Calibration only | 399/500 | 79.8% | 0.0290° | 0.0998° |
| Calibration + fixed observer | 377/500 | 75.4% | 0.0342° | 0.0235° |
| Calibration + Kalman | 380/500 | 76% | 0.0328° | 0.0217° |

Both RMS columns report medians over the final two seconds. True RMS measures the drone’s deviation from the command. Estimate RMS measures the observer or sensor reading against the drone’s actual angle. A 1° step permits only ±0.02° through the end of the run.

![Matched feedback comparison](RESULTS/estimation22/comparison.webp)

### 23 · Did Bayesian tuning improve roll accuracy?

I held the controller, simulated sensor errors and scoring rules fixed. I searched 30 combinations of assumed noise and initial uncertainty on the Experiment 22 cases. Trial 30 minimized the weighted training loss. The selected filter passed 78.4% in training versus 76.0% for the original filter.

On 500 fresh draws the selected filter recovered nine original misses and lost four passes. Calibration alone still led by ten passes. The original filter had the lowest estimation error and torque ripple.

I kept calibration alone as the tracking benchmark. With the tuned filter, 44 of 162 commands below 5° passed versus 335 of 338 larger commands. All 121 failures missed the settling deadline. None exceeded 2° of extra roll.

| Fresh draws | Passes | Rate | True RMS | Estimate RMS | Ripple (mN·m) |
| --- | --- | --- | --- | --- |
| Calibration only | 389/500 | 77.8% | 0.0287° | 0.0998° | 4.744 |
| Original KF | 374/500 | 74.8% | 0.0321° | 0.0213° | 3.652 |
| Selected KF | 379/500 | 75.8% | 0.0309° | 0.0276° | 3.767 |

All three methods used level calibration and passed 8/12 corners and 2/2 boundary tests. RMS and ripple are medians over the last two seconds. The selected filter assumed 0.7512°/s gyro noise and 0.05247° angle noise. Its initial angle and bias standard deviations were 0.00197° and 0.000978°/s. This strong prior needs testing with uncertain initial attitude. These are reduced-model results.




## Experiment 24 · Roll estimation and sampled feedback

I selected **1000 Hz calibrated feedback** for simulated roll. The observer still estimates all four states for logging. On the same 500 draws, moving from 500 to 1000 Hz recovered 20 passes and lost none with calibration alone.

| Hz | Feedback | Random passes | 95% Wilson interval | Corners | Late | Unsettled at 8 s |
|---:|---|---:|---:|---:|---:|---:|
| 500 | Calibrated | 474/500 (94.8%) | 92.49–96.43% | 8/12 | 26 | 2 |
| 500 | Kalman | 469/500 (93.8%) | 91.33–95.60% | 7/12 | 31 | 2 |
| 1000 | **Calibrated** | **494/500 (98.8%)** | **97.41–99.45%** | **9/12** | **6** | **0** |
| 1000 | Kalman | 492/500 (98.4%) | 96.87–99.19% | 8/12 | 8 | 0 |

Unsettled runs count among late runs. Every random run satisfied the 2° overshoot limit. At 1000 Hz, switching to Kalman feedback recovered three passes and lost five. Two net passes are weak evidence for preferring either feedback method in general.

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
