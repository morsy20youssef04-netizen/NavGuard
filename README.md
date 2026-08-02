# NavGuard

**GNSS spoofing detection and resilient navigation for a fixed-wing UAV.**

A UAV flying a waypoint mission comes under GPS attack. NavGuard detects it, rejects the corrupted position solution, coasts on inertial navigation, and returns home — instead of being quietly flown to wherever the attacker chose.

Built in MATLAB. Base MATLAB only, no toolboxes. Also runs unmodified in GNU Octave.

---

## Headline results

Measured across **500 Monte Carlo trials** — 300 attacked, 200 clean:

| Metric | Value |
|---|---|
| Detection rate | **0.917** |
| False alarm rate | **0.020** |
| Median time to detect | 38.8 s |
| Median position error at detection | 44.8 m |

By attack type:
![Silent hijack vs detect-and-return](results/stage5_response.png)

*Under smooth spoofing: the undefended aircraft (red) is flown off toward the
attacker's chosen point. The defended aircraft (blue) detects the attack at the
yellow marker and returns home.*

| Attack | Detection rate |
|---|---|
| Jamming | 1.000 |
| Replay | 1.000 |
| Smooth spoofing | ~0.80 |

All missed detections are smooth-spoofing attacks below 1 m/s pull-off rate. At that rate the injected error grows 0.1 m between GPS fixes against 2–6 m of ranging noise — below the detectable floor for this window length. **It is a calculable sensitivity limit, not an unpredictable failure.**

---

## Why this problem

GNSS spoofing is not a textbook exercise. Aircraft operating across the Gulf and the wider Middle East deal with GPS interference and spoofing routinely.

The failure mode that matters is not the loud one. **Jamming is obvious** — the receiver drops out and the aircraft knows it has a problem. **Smooth spoofing is the dangerous case**: a counterfeit position that drifts away slowly enough that a conventional navigation filter tracks it happily, all the way to the attacker's chosen point.

The numbers that make this concrete, measured in this project:

- The spoofer moves the fake position at 1.5 m/s. Between GPS fixes 0.2 s apart, **the lie grows by 0.3 m**.
- GPS ranging noise is 2–6 m depending on satellite elevation.
- **0.3 m of malice is statistically invisible inside 3 m of ordinary noise.**

Under attack, the filter's own health check — normalised innovation squared — reads **3.65**, against a nominal **3.72**. Every conventional check says the system is healthy while the aircraft is flown 150 m off course.

---

## How it's detected

No single measurement catches every attack. Measured detector responses:

| Attack | C/N₀ | Clock | RAIM | Innovation | Innovation bias |
|---|---|---|---|---|---|
| Jamming | **fires** | — | — | *falls* | — |
| Replay | — | — | — | **fires** | **fires** |
| Smooth spoofing | — | — | — | — | **fires** |

Three results worth noting:

**Innovation monitoring is actively misleading under jamming.** NIS *falls* to 0.68 from a 3.72 baseline, because the measurement noise covariance grows so the filter expects more disagreement. A detector built on innovation alone would report better-than-normal health while the aircraft drifts 145 m off course.

**RAIM does not detect coherent spoofing.** It sits at exactly its baseline during a successful 150 m hijack. RAIM detects a *faulty satellite* — a spoofer transmitting self-consistent fake ranges produces small residuals by construction. It is the wrong question.

**Only innovation-bias monitoring catches smooth spoofing.** Per sample the attack is invisible, but the innovation carries a persistent bias in the pull direction because the filter always lags the moving lie. Over N samples the mean of a normalised innovation is N(0, 1/N), so `sqrt(N)·|mean|` is a standard normal statistic. Averaging pulls a signal far below the per-sample noise floor into view.

Five detector scores are smoothed, fused into a single confidence, and gated with two-threshold hysteresis and a dwell time.

---

## Stages

| Stage | Content | Key verification |
|---|---|---|
| 1 | Aircraft dynamics, L1 guidance, waypoint mission | 25 tests; load factor matches `g/cos φ` to 1.8e-15; RK4 convergence ratio 16.000 |
| 2 | Plant rebuilt in Simulink, constructed programmatically | Cross-verified against the `.m` implementation to **1e-12 m** over a 6.4 km mission |
| 3 | IMU and GNSS models, 15-state error-state INS/GNSS EKF | Free-inertial drift matches `½bt²` to 0.3%; RAIM statistic matches chi-square exactly; NIS mean 3.71 against 3 |
| 4 | Attack injection — jamming, replay, smooth spoofing | Silent hijack: 150 m error, NIS unchanged |
| 5 | Five-detector integrity monitor, GPS ejection, return-to-home | All three attacks detected; spoof caught in 16 s at 26 m error |
| 6 | Monte Carlo campaign and ROC curve | 500 trials, Pd 0.917 at Pfa 0.020 |

Detailed design notes for each stage, including the reasoning behind each
choice and the failure modes found along the way, are available on request.

The [verification report](results/verification_report.md) contains the campaign definition, metrics, and known limits.

---

## Running it

```matlab
>> startup_navguard          % adds source folders to the path
>> navguard_selftest         % 25 verification tests
>> stage1_baseline_flight    % baseline mission, perfect navigation
>> stage3_closed_loop        % flying on the EKF estimate
>> stage4_silent_hijack      % the undetected attack
>> stage5_response           % detection and return-to-home
```

The Monte Carlo campaign takes about 28 minutes:

```matlab
>> R = mc_run(300, 200);
>> [roc, best] = mc_roc(R);
>> mc_breakdown(R, best.thr);
>> mc_report(R, best.thr);
```

Base MATLAB only — no Navigation, Aerospace or Statistics toolbox. That is deliberate: the EKF, the DCM utilities, the chi-square thresholds and the ROC sweep are all written from scratch rather than called from a toolbox, because implementing them is the point of the project. It also means anyone can clone and run this, including in free GNU Octave.

---

## How this was verified

Every result is checked against something derived by an **independent route** — a closed-form relation, a numerical derivative, a convergence order, or a statistical distribution. Never against a previously recorded output, which only tells you the code still does whatever it did last time.

The tests that carry the most weight:

**Load factor.** In a steady coordinated turn, `|f_b| = g/cos φ`, and the specific force has no lateral component. Matches to 1.8e-15. This is a textbook aerodynamic relation the code reaches through rotation matrices and vector calculus — two entirely different routes to the same number. It validates the DCM, the turn-rate law and the acceleration derivation simultaneously.

**Strapdown closure.** `R'·f + g = a_ned` to 2.2e-15 across banked and climbing conditions. This is the equation the EKF propagates.

**RK4 convergence order.** Halving the integration step reduces the error by a factor of **16.000** — fourth order exactly.

**Cross-implementation agreement.** The Simulink plant and the MATLAB derivative function agree to **1e-12 m** over a 400-second, 6.4 km mission. For the first 45 seconds — straight and level — they are bit-for-bit identical.

**Filter consistency.** NIS follows chi-square with 3 degrees of freedom, mean 3.71 against a theoretical 3. This caught a real bug: an early version had mixed body-frame and NED-frame conventions for the attitude error, giving a filter that ran cleanly, kept `P` symmetric and positive definite, and was completely wrong. NIS read 13,813.

---

## Known limitations

Stated here rather than left to be discovered.

**Bias observability is partial.** Vertical accelerometer bias converges reliably because gravity provides a constant reference. Horizontal accelerometer and gyro biases require manoeuvring to become observable, and this mission has only five turns in 300 seconds. Some bias estimates are still drifting at the end of a run.

**First-order mechanization error during manoeuvres.** In straight flight the strapdown mechanization is essentially exact (1e-6 degrees over 40 seconds), but each turn adds about 0.25 degrees of attitude error at 100 Hz. Confirmed as discretization by halving the step and observing the error halve. Real IMUs avoid this by outputting integrated delta angles rather than instantaneous rates.

**Attacks are non-adaptive.** The spoofer pulls at a constant rate in a fixed direction. A real attacker would vary the rate to stay below a suspected threshold, or match the aircraft's expected trajectory.

**No wind, no multipath.** Both would raise the false alarm rate of the IMU-versus-GNSS consistency detector, which is the detector carrying the smooth-spoofing case. Real-world false alarm rate would be worse than 0.020.

**Static satellite geometry.** Fixed across all trials, so DOP dependence is not exercised by the campaign.

**Coasting is a budget, not a mode.** After GPS rejection the aircraft returned from 2451 m to 309 m of home over 114 seconds — but its navigation error had grown to 509 m by then. **The error exceeded the distance.** It arrived approximately home, partly by luck. A real system would land or fall back to another aid rather than loiter indefinitely on inertial.

**Single-attack scenarios only.** No combined jamming-then-spoofing, which is a realistic sequence.

**Three independent rate settings.** `cfg.sim.dt`, `cfg.imu.rate` and `cfg.ekf.rate` must agree, and nothing enforces it. Changing one alone produces a silently inconsistent filter. These should be derived rather than set independently.

---

## Bugs worth recording

Three failures that took real work to find, kept here because they are more instructive than the successes.

**The detector that adapted to its own attack.** The signal-quality detector averaged C/N₀ across *tracked* satellites. As a jammer knocks out the weakest satellites, the survivors are the strongest — so the average *rises*. The test statistic peaked at 3.6 during the jammer's ramp and collapsed to **0.00** while the attack was still running. Compounded by using the sample standard deviation, which inflated as the ramp entered the buffer. Fixed by adding satellite count as its own feature, using the median and a fixed spec sigma, and freezing the baseline once anomalous.

**The attitude error frame convention.** The state transition matrix was written for a NED-frame attitude error and the correction step for a body-frame error. The filter ran, kept `P` symmetric and positive definite, and produced 300 m of position error with bias estimates 20× too large. Caught by NIS, not by inspection.

**Fusion that accumulated its own noise.** Probabilistic (noisy-OR) fusion of five detectors each idling at 0.2 baseline gives 0.67 — above threshold with no attack present. Replaced with strongest-detector-plus-partial-credit-for-the-second.

---

## Structure

```
config/       ng_config.m              all tunable parameters, one file
src/
  dynamics/   coordinated-turn UAV model, IMU truth observables
  control/    L1 guidance, orbit guidance, mission manager, autopilot
  sensors/    IMU error model, GNSS constellation, pseudoranges, LS fix
  nav/        15-state error-state EKF
  attack/     jamming, replay, smooth spoofing
  integrity/  five detectors, fusion, hysteresis
  sim/        RK4 integrator, closed-loop simulation
  mc/         Monte Carlo campaign, ROC, reporting
models/       navguard_plant.slx       Simulink plant (built by script)
scripts/      demos and the self-test suite
results/      verification report
```

The Simulink model is built by [`scripts/build_navguard_plant.m`](scripts/build_navguard_plant.m) rather than by hand. `.slx` files are binary, so git cannot diff them — a build script is text, reviewable, and lets the model be rebuilt from nothing in one command.

---

## How this project was built

This was built with substantial AI assistance (Claude), over several weeks, as a structured learning project.

**What I own:** the architecture decisions, the staged build approach, the choice to construct the Simulink model programmatically rather than by hand, the verification strategy, and the interpretation of every result. I can explain what each component does, why it is designed that way, and where it fails.

**What I am still working on:** re-implementing the core files from their specifications without assistance, and building up Kalman filtering from a scalar filter to properly own the estimator. That work is in progress.

I am stating this because a portfolio project that implies solo authorship it does not have is worth less than an honest one. The engineering judgement, the verification discipline and the understanding of the limitations are real. The typing was not all mine.

---

## References

- Park, Deyst & How, *A New Nonlinear Guidance Logic for Trajectory Tracking*, AIAA GNC 2004
- Beard & McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton, 2012
- Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*, 2nd ed.
