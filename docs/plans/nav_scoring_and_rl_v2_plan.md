# Navigation scoring and RL v2

**Goal.** Mr Stabs Mk2 should get under the sides and back of Mrs Buff Mk3, hold pins and spend
very little time in front of the spinner. The test is a human driving Mk3 against the autonomous
Mk2 in the 1.5 m box. The driver should prefer the new controller without knowing which one ran.

The **policy** is the neural network that drives Mk2. It learns through reinforcement
learning (RL). It practises in simulated fights, gets feedback on what worked and adjusts
its decisions. We use real fights to check whether the lessons carry over.

**The first job is to fix what happens between a decision and the wheels.** In October, Mk2
sometimes asked for strong reverse and barely moved. If we retrain before we understand why,
we risk teaching the new driver to compensate for a fault we intend to remove.

[How we score a fight](#phase-2-score-a-fight) · [What the robot learns](#phase-5-teach-one-skill-at-a-time) · [Final test](#how-we-pick-the-winner) · [Engineering checks](#engineering-checks) · [Forgejo issue drafts](#forgejo-issue-drafts)

## The plan in one minute

| Phase | What we do | What lets us move on |
|---|---|---|
| [0. Bench](#phase-0-explain-the-failures) | Explain weak reverse, nose lift and motor heating. | We know which limits the robot needs and can reproduce them in simulation. |
| [1. Baseline](#phase-1-give-the-current-driver-a-fair-test) | Fix the controls and sensors. Run the current policy unchanged. | We have rated real fights for three controllers. |
| [2. Scoring](#phase-2-score-a-fight) | Teach one scorer to recognize hits, wedges, pins and stalls. | It agrees with human labels on unseen footage. |
| [3. Repeatable tests](#phase-3-give-every-controller-the-same-test) | Give each driver the same starts, opponents and conditions. | We know how much a score can move by chance. |
| [4. Simulator](#phase-4-check-the-simulator-against-the-robot) | Check motion, sensing and controller rankings against the real robot. | We know which model to trust and where it fails. |
| [5. Training](#phase-5-teach-one-skill-at-a-time) | Improve driving, memory, contact and recovery in separate steps. | Each change earns its place. The winner still has to beat the baseline in blind fights. |

Work on scoring and repeatable tests can start alongside the bench work. Wait for the baseline
and simulator checks before spending training time. After each field session, investigate where
simulation disagreed with the driver or the recordings. Keep the final test data separate.

### Where we stand on 28 December 2026

- **Baseline** means `mr_stabs_mk2_nav_v1.09_mostly_pursuit` (`v1.09` below), logged as
  `rl_nav_p4`. Keep the weights fixed throughout. Compare bundle hashes when old and new names
  appear together.
- **Available now** are the reverse test, step-test analysis tool, thermal cutoff code,
  [PerformanceMonitor](../reference/control/performance_monitor.md) and the local test-box
  package. The package passed a training-environment smoke test. We still need independent
  measurements before adopting its models.
- **Next** are the operator's pitch and temperature measurements, a check of the turn-rate
  estimate and a rated baseline session. The shared scoring tests, new training runs and final
  field verdict remain open.

## Phase 0. Explain the failures

**0.1 Weak reverse.** The [October replay experiment](../experiments/control/nav_eval/repro_1025.md)
compared four runs with the same starts. It switched the acceleration limit and the motor
protection scale on and off independently. In sustained reverse the field median was −12.5%
wheel command. With both limits and the originally assumed 0.48 scale, simulation gave −25.1%.
At the 0.30 scale observed during those reverses, it gave −14.4%. With neither limit, it gave
−51.1%. The motor guard explains most of the lost power. The acceleration limit also affected
how often the policy kept asking for reverse.

**0.2 Nose lift.** The acceleration limit controls how fast a command can change. Use the
[forward step test](../experiments/control/nav_eval/2026-11-15_forward_step_test.md) to compare
real and simulated pitch at 50%, 60% and 70% commands. If the nose rises more than about 30°
at 60%, keep the least restrictive tested limit that controls the lift. Match the chosen
setting in training, evaluation and the robot.

**0.3 Heat.** The [motor guard](../reference/robot_link/motor_guard.md) can reduce power or
cut drive until disarm. The trip threshold still needs calibration. Compare measured motor
temperature after a three-minute driven session with both logged temperature estimates.
Verify the cutoff and its telemetry before changing the scaling limits. A trip ends the bout.

## Phase 1. Give the current driver a fair test

Fix the inputs and controls while keeping the neural network unchanged.

1. Apply the bench decision on acceleration. Check that the calibrated guard leaves full
   command authority for at least 99% of autonomous time. Record any intervention.
2. Use the onboard gyro to estimate how fast Mk2 turns. Check it against heading changes seen
   by the camera. Test any change to the filter's motion model separately.
3. Confirm the firmware version, radio timeout, manual fallback and command settings. Check
   that a mismatched policy cannot load. Log tracking gaps, bad field calibration, phantom
   robots, command limiting and link faults. Flag older bundles without a settings record.
4. Run short, interleaved bouts with the baseline, `mr_stabs_mk2_nav_v1.05_no_idling`
   (formerly `rl_nav_d_v2_8k`) and MotionProfile. Confirm each has a working Mk2 profile.
   Record starts, voltage, warnings and driver ratings. Rescore the bouts when Phase 2 is ready.

The other two controllers give us a way to check the simulator. If it puts them in the
wrong order compared with real fights, it could also choose the wrong new policy.

## Phase 2. Score a fight

Use one scoring function for recordings and simulation. It sees the robots' tracked positions,
our commands and our telemetry. The simulator knows when bodies touch and what the opponent
intended. Reserve that extra information for training rewards and checking the scorer.

### Two scores decide the result

| Score | How it works | Better |
|---|---|---|
| Net exchange per minute | Add seconds of side or back wedging and seconds of pinning. Subtract a penalty for every hit taken. Divide by active minutes. | Higher |
| Weapon exposure | Measure the fraction of active time Mk2 spends in the spinner's front arc. | Lower |

For example, in a one-minute bout, 15 wedge seconds plus 8 pin seconds minus 3 hits at
3 seconds each gives **14 points per minute**. The pin earns extra credit while the wedge
is engaged. Stop both the pin and wedge credit 10 seconds into a pin. Calibrate the hit penalty against baseline
driver ratings. Three seconds is the initial estimate.

In one October bout sequence Mk2 spent 14% of autonomous time inside the front arc.
The goal is about 1%. Set the acceptance ceiling after measuring the corrected baseline.
Separate scores prevent a policy from hiding reckless approaches behind a few long pins.
Track time stuck, flips, hazard entries and long periods of avoiding the opponent as well.

### Check the scorer against video

Show overhead video, an overhead drawing of both robots and an event timeline together.
The reviewer corrects proposed events, adds missed ones and approves each roughly ten-second
segment. Only reviewed segments count. Verify which end of Mk3 carries the spinner first.

Use the team's field-label sessions, separate from the nine test-box renders. Tune on
00-49 and confirm on 00-28. Include a deliberately staged pin session because the first
recording contains few pins. Compare the event rules with simulator contact records.
For each event used to pass or fail a policy,
at least 80% of reported events must be correct and at least 80% of true events must be found
on held-out data. Report unsupported events separately. If a headline depends on an unverified
event, collect more labels before declaring a winner.

Freeze the scoring rules, penalty, absolute targets and allowed regressions before testing
candidates. A later rule change gets a new version and a rescore of every comparison.

## Phase 3. Give every controller the same test

| Job | What runs | Why |
|---|---|---|
| Learn to drive | MuJoCo Warp on the GPU, with many fights in parallel | The policy needs practice across thousands of situations. |
| Evaluate a policy | CPU MuJoCo and the real compiled navigation program advancing together in lockstep | This exercises the software we plan to run on Mk2. |
| Decide what to keep | Matched fights in the real box | A simulator can miss something the driver notices immediately. |

Start both controllers from the same scenario with the same random seed. Test **open floor,
near a wall, corners, a wedge trapped under a rail, unseen human driving and low battery**.
Use a dedicated Mk3 driving session kept out of training for the human replay test. Report
other situations as diagnostics so the pass criteria stay fixed.

Run the same baseline twice first. If it appears to beat itself, fix the test. Then compare
each candidate with the baseline one scenario at a time. Resample those pairs to estimate
a 95% confidence interval, the range of differences consistent with the test results.
If that range spans both a gain and a loss, the test has not established an improvement.

To claim a simulation win, both overall scores must improve with the full interval on the
better side of zero. No required situation or secondary measure may regress beyond its
agreed tolerance. An early stage can answer a narrower question, such as which drive mode to
use, without qualifying the controller for replacement. Record failed tests too.

## Phase 4. Check the simulator against the robot

Imagine Mk2 reversing, turning and stopping near a wall. The physics model decides how far it
slides and how much the nose lifts. The sensor model decides where the camera reports it a
moment later. The estimator combines those reports with the gyro and sent commands. The policy
has to drive from that estimate.

### What the test-box handoff gives us

The local October 25 package covers **nine recordings and 35,470 camera exposures**.
Each has a reconstructed path, an uninterrupted physics run and a synchronized comparison.
Only 22-09-22 and 22-28-12 have Mk2 commands. Both helped select the model. The other seven
runs use zero drive and can check the scene, timing and visibility. They cannot tell us how
well the robot follows commands.

| Part | Existing training environment | What to test from the package |
|---|---|---|
| Motion | Wheel and floor friction set at reset, geared motors and a firmware steering loop | Grip changes separately at each wheel as it slips. Add delayed gyro feedback, motor response lag and braking when a wheel outruns its command. |
| Camera | Configurable pose noise, flips, delays and missing detections | Fit errors to YOLO and DeepLab on the rendered videos. Let errors persist across frames. Test simultaneous loss of both tracks separately. |
| Our position | Add simulated filter error to the known pose and predict through gaps | The adapter holds the last measured pose. For evaluation, run the same estimator as the robot on timestamped measurements. |
| Training conditions | Broad variation in physical settings, opponents and arenas | Draw one of ten fitted combinations per robot. Keep the wider curriculum and test how much extra variation helps. |

**Why the existing model stays for now.** In ten usable one-second tests the new model's
median position error was 7.7 cm versus 8.5 cm for the earlier test-box model. Five starts
lacked an endpoint measurement. At 0.4 s the 90th percentile of position error rose from
8.82 to 9.40 cm.

Across eight uninterrupted runs per drive, the median root-mean-square position error
was 66.5 cm on 22-09-22 and 47.5 cm on 22-28-12. The main braking lift was about 4°
against 16° on camera. These trials have yet to establish a win over the installed model.

The new sensor sampler matched the rendered detectors' delivery rate more closely. The
average mismatch fell from 15.37 to 1.45 percentage points. It still missed long outages.
For one opponent sequence, the detector's 95th-percentile gap was 1.016 seconds and the
sampler averaged 0.019 seconds. We need fresh field measurements to establish real accuracy.

### Decide which changes to keep

Check four things before trusting simulator scores.

1. **Commands.** The same request passes through the same limits, radio, steering and motor settings.
2. **Motion.** With recorded commands, compare wheel speeds, response delay, position and heading
   on independent drives. Check straight runs, reversing and spinning separately.
3. **Behaviour.** Compare speed, turn rate, weapon exposure, wall contact and stuck time for
   the same controller in simulation and in the box.
4. **Ranking.** Compare all three baseline controllers. Where real fights show a clear winner,
   the simulator must put them in the same order on both scores.

Test the old and new physics with both the old and new sensing. Those four combinations let
us see whether either change helps on its own. Accept each independently. If the imported
physics fails, keep the installed model and its randomizer, skip the hybrid experiment and
evaluate sensing separately. Change the simulator between training stages and rerun the
baseline every time.

## Phase 5. Teach one skill at a time

Every 20 milliseconds, the policy gets a new estimate of the situation and chooses two numbers
to send to the drive system.

```text
Camera + gyro → position and speed estimates → policy → wheel commands
     ↑                                                        ↓
     └────────────── updated view of the fight ← robot motion ─┘
```

| What the policy sees | What it can learn |
|---|---|
| Speed, gyro turn rate, battery voltage, last command sent and any override | Whether the robot responded as expected |
| Opponent position, movement, heading and tracking quality | Where to approach and how much to trust a prediction |
| Walls, corners and hazards relative to the estimated pose | When a turn will trap the wedge |

We keep the existing training method, Proximal Policy Optimization (PPO). The **actor** chooses
the commands. A second network, the **critic**, estimates how promising the situation is.
The critic can use the simulator's true state during training. Only the actor drives Mk2.
The actor never gets the true grip, an opponent's future moves or advance warning of a change.

PPO runs fights, scores the actions and updates the actor to favour choices that worked.
If a skill stalls, a scripted teacher can demonstrate a flank or a wall escape in the relevant
starts. Reduce its influence to zero so the policy can improve on the demonstration.

### R1. Pick how to steer

Keep the flat walls and the original opponent motion. Train one policy that asks for forward
motion and a turn rate through the firmware yaw loop. Train another that controls left and
right wheel power directly. First reproduce the minimum motor output and explain why the yaw
loop sometimes drove only one wheel at the wall.

Use identical scenarios, action bounds and training budgets. Check that the new inputs and
drive software can match the baseline. Choose the drive mode using both lockstep and blind
field pairs. Carry the winning mode through the later stages.

### R1b. Decide whether memory helps

The current network sees eight decisions, or 160 ms of history. Compare a feed-forward
network (MLP) with 32 decisions of history, or 640 ms, against a recurrent network (GRU)
that carries memory across the bout. Also run the trained GRU with its memory erased every
half second.

For example, make one side weaker partway through a fight. Can the policy notice that its
last few straight commands curved right and compensate? Run every test again without the
change. Keep the GRU only if it beats both alternatives after a change and preserves ordinary
driving. Otherwise continue with the MLP.

### R2. Learn to push, pin and recover

Give Mk3 mass, friction and a measured limit on pushing force. The old opponent followed a
path even when Mk2 got in the way. One test-box run showed 27 mm of overlap, so rewarding
pins there would teach the wrong lesson.

Teach Mk2 to wedge, move the opponent and hold it against a wall. Let a replayed opponent
try to escape on contact and rejoin its path. Include a range of hit reactions so Mk2
practises recovery. Require more back-wedge and pin time than R1 with no worse exposure.

### R3. Escape the wall and cope with changing conditions

Model the rounded rail and gap where the wedge catches. Give Mk2 enough starts there to
learn to back out before turning. Include battery sag, missing camera observations and
more starts near walls and corners. Run about 70% of episodes in 1.4–1.6 m arenas and the
rest across 1.5–2.5 m. This arena mix is independent of the physics experiment below.

Require less time trapped in the gap than R2 and no regression in the six required
situations. This is the first full candidate for the box after the earlier steering trials.

### R4. Add a harder opponent only if needed

If R3 misses its field exposure target, train an Mk3 opponent to exploit the current Mk2.
Freeze that opponent, then train Mk2 against a mix of it, recorded human driving and scripted
pursuers. Keep about 30% scripted pursuit. Require less exposure than R3 against unseen
human driving. Skip R4 if R3 already meets the target.

## How we pick the winner

The driver controls Mk3 and does not know which Mk2 policy is running. Run adjacent pairs
of 60-second bouts with the same starting positions, randomizing which controller goes first.
Rotate starts, keep the opponent brief consistent, and record starting voltage, warnings,
a 1–5 rating after each bout and the driver's preference for each pair.

Pool complete pairs across sessions. Record exclusions and their reasons. A thermal trip ends
a bout. Exclude bouts with red warnings by default and replace incomplete pairs. Until there
are **at least ten valid pairs for the same comparison**, report provisional numbers only.

The final candidate replaces `v1.09` only when all of these hold.

- Net exchange is higher and weapon exposure is lower, with paired 95% intervals clear of zero.
- Exposure is below the agreed ceiling. Hits taken and stuck seconds per minute are at or
  below baseline, and all absolute limits set in Phase 2 hold.
- The driver's median rating is at least 4 out of 5 and the driver prefers the candidate
  in more than half the pairs.

A failed test leaves the current policy in place. Use a fresh set of bouts to judge the
next candidate. Keep wheel damage and navigation for Mk3 and Mk4 as later projects.

## Engineering checks

Use these checks when implementing or reviewing a phase. The [issue drafts](#forgejo-issue-drafts)
below split the work into changes that can be tested separately.

<details>
<summary>Phases 1–3 · Inputs, event definitions and reproducible comparisons</summary>

- Check the transmitted action after all overrides, each received stick value, mixed duty
  after saturation and the final guard scale. Compare the gyro with the tracked heading
  derivative independently of the filter that uses it. Target correlation at least 0.7 on
  the three October driving replays, with the 99th percentile inside the gyro range.
- Keep the [v1 bundle tests](../reference/control/rl_policy_bundle.md). The v1 measurement-age
  fix for #218 is in `88d95cb4`. Verify the running binary has it. In v2, include exposure
  age, validity and uncertainty only where Python and C++ can supply matching values. Use
  a bounded missing value before the first fix. Keep wheel speed for offline checks.
- Infer a hit when Mk2 closes inside Mk3's calibrated weapon arc at contact distance.
  Count a back wedge when Mk2's wedge reaches the side or rear. A pin requires that contact
  for over one second with Mk3 stopped or moving with the push. A stall requires low speed
  near a wall for over one second. Mark rail traps separately. Record disengagement after
  15 seconds without engagement. Set geometry, speeds and event merging from reviewed data.
- Score autonomous intervals only. Split at arming, disarming and autonomy changes. Report
  event precision and recall, missed events and support by recording. Preserve exclusions.
- Version `nav_suite_v1` by content. Store scenario IDs, seeds, opponent, start, arena,
  voltage, surface, sensing, mode and train/evaluation/holdout split. Append results to
  Parquet. Query with DuckDB and generate the report in `docs/experiments/control/nav_eval/`.
- Record code, bundle, suite and simulator hashes, metric version and drive mode. Include
  geometry, solver, fitted rows, timing, sensor tables, estimator and opponent code in
  `sim_hash`. Pair policy scores only on matching suite, simulator and metric versions.
  Keep deliberate cross-simulator fidelity studies separate.
- Bootstrap whole scenarios or complete bout pairs, never frames. Recompute rates as ratios
  of totals per resample. In the baseline-against-itself test, both intervals must contain
  zero and be narrow enough to detect the target effect. Publish the half-widths. Run a
  short 64–128 episode check in under five minutes and the full suite before field trials.

</details>

<details>
<summary>Phase 4 · Import the test-box package and decide whether to adopt it</summary>

Use the local A34 handoff in `usd_generation/handoff/navigation-a34/`. Inspect video only in
the original local player under `handoff/corpus/`. Keep recordings, private tracks and
telemetry off training workers and out of source control, CI and exported policy bundles.

1. Verify both ZIP indexes. Extract `auto-battlebot.zip` outside the checkout. Validate
   the relative MuJoCo meshes, `load_fit_params`, `SensingModelFile.load`, names, bounds,
   units and interface versions. Run the seeded adapter on the receiving revision. The
   handoff was tested against `1b36002d`. Recheck changed interfaces before integration.
2. Join `corpus-data.zip` trajectories, optional telemetry, exposure poses and detector
   residuals by recording ID and corrected capture time. Of 35,470 stamps, 651 are estimated.
   Preserve the 22-03-03 clock repair. Fit motion only on directly timed, valid tag solves
   below 2.5 px reprojection error with complete command history. Split windows at gaps,
   resets, handling and prescribed-object contacts. Publish counts by rejection reason.
3. Hold out at least three independent AprilTag driving sessions. Freeze comparisons before
   opening them. On the same non-overlapping windows compare the installed fit, the mapped
   parameters alone, the full control model and a training-only refit. Use measured guard
   histories. Start received-stick replay after transport. Mixed-wheel replay bypasses the
   mixer and any applied guard and is diagnostic only.
4. At **0.4 and 1.0 seconds**, require lower median position and absolute wrapped heading
   errors, with paired 95% intervals excluding zero and improvement in each session.
   Resample windows in blocks by manoeuvre. Neither 90th percentile may worsen by more
   than 5%. Check forward, reverse and spin separately for adverse intervals. Require no
   worse wheel-speed error or command-to-motion latency. Report lift and penetration too.
   Insufficient evidence means no change. Never fit on a failed holdout.
5. Use the six training and three reserved render sequences to check the sampler. Its
   normal fit retained 16,468 of 28,817 training exposures with field-centre error at most
   10 cm. Validate detections and estimator output separately on independent real labels.
   Test shared tracking loss with `field_stress=True`. Measure how often it happens before
   adding it to normal training. Include confidently misplaced fields in separate tests.

The adapter assumes armed operation, full guard and no upstream rate limit in training.
It cannot certify the deployed command path. Port the motor and signed-slip equations to
both solvers. Preserve the two geared rotors without counting their inertia again. Check
the motor output floor against the bench. Fit remaining errors only for wheel response
and perception where supported. The footage supplies no force measurements.

</details>

<details>
<summary>Phases 4–5 · Follow one decision from camera to wheels</summary>

| Clock | Proposed reference | What to check |
|---|---|---|
| Physics | 1 ms, 1,000 Hz | Update each wheel's grip before solving contact. Warp currently defaults to 2 ms. |
| Steering | 10 ms, 100 Hz | The selected model delays gyro feedback 21 ms and filters rate with a 12.81 ms time constant. |
| Camera | 60 Hz, polled every 5 ms | Use actual exposure times in replay. Keep fractional frame spacing in simulation. The 25 ms delivery delay is an assumption. |
| Estimator | On delivery, predict to each decision | Apply each timestamped detection and gyro sample once. Keep the 150 ms own-track stop independent of the policy. |
| Policy | 20 ms, 50 Hz | Hold each action for five 250 Hz control ticks. The 99th percentile of inference time must stay under 4 ms with perception running. |
| Radio | Update delay per decision | Estimate one way as half the measured round trip. Median 4.04 ms, fixed test 4 ms. |
| Motor | 3 ms delay | The 3.71 ms filter time constant controls gradual response. |

A frame captured at 100 ms and delivered at 125 ms can affect the 140 ms decision.
It cannot affect the decision at 120 ms. An immediate send at 140 ms with 4 ms transport
reaches the receiver at 144 ms. A command mixed then exits the drive delay at 147 ms.

Log sequence IDs and every timestamp from exposure to applied voltage. Test gaps, late
frames, out-of-order arrival and a reset of one world. Keep the original plan's 43 ms
median pipeline measurement separate until the endpoints match. Replace the old combined
40–80 ms command budget when using measured transport plus drive delay. Avoid counting
the same filter error, latency or dropout twice.

</details>

<details>
<summary>Phase 5 · Randomization, memory and the cost of each change</summary>

**Vary the conditions.** In the proposed hybrid training experiment, draw one complete
fitted row per world at reset. Keep correlated motor and traction parameters together.
Disable overlapping independent draws. Start half the episodes at fitted conditions. In
the other half sample a common surface multiplier of 0.6–1.5 for peak tire and skid grip
and a starting voltage of 14.0–16.4 V. These are stress ranges from the trainer. The
50/50 split is a proposed experiment. We have yet to measure field frequencies.

Keep rail friction separate. Apply measured per-wheel wear factors to peak grip before
the slip calculation. Default to 1 until measured. Log seeds, final values and rejected
draws. Ordinary settings stay fixed within a bout. R1b adds only bounded grip or strength
changes. R3 separately adds load-dependent voltage sag. Preserve unrelated worlds on reset.

**Compare memory fairly.** Feed both actors the same deployable information. Give the GRU
each new tick once. Use a 128-unit input layer, a 128-unit GRU, then a 64-unit hidden layer
and a two-action Gaussian head. Use ELU after the linear hidden layers.
Train on contiguous sequences with initial
hidden states, burn-in and per-world reset masks. Preserve memory across rollout boundaries
and short opponent gaps. Clear it on episode start, rearm, own-track stop or confirmed
target replacement. On replacement retain the real command history and clear opponent
history. Test those sequences in C++ and Python before training.

Use at least three matched training seeds per arm with equal decision budgets. Compare R1b
from the change to bout end, and on unchanged twins. Both scores must beat both controls
with 95% intervals clear of zero, without worse results in ordinary driving or a required
scenario group. Keep the same drive mode, observations, opponents, reward and reference
policy for training. Never expose the future change schedule to the critic.

**Measure cost and benefit.** Start with the four physics/sensing combinations. Then test
one change at a time on development data. Keep the policy fixed for prediction checks.
Retrain matched policies for shortlisted changes and score both on one frozen simulator.

| Change to isolate | Evidence |
|---|---|
| 1 vs 2 ms physics at a common 10 ms poll, then 5 vs 10 ms polling at 1 ms physics | Exactly 20 ms elapsed per decision, timing rounding, penetration, solver capacity and speed |
| Slip, motor floor, motor filter, neutral braking, overrun braking | Per-wheel response, reverse pivot, stopping distance and lift |
| Gyro lag, smoothing, radio jitter | Turn onset, overshoot and delay where send times exist |
| Detector tables, persistence, gaps, shared outages and estimator | Tail error, consecutive error correlation, simultaneous losses and recovery |
| Installed ranges, fitted rows, surface alone, voltage alone and both | Ordinary and stress scores, with the same evaluation mix |

Record each seed, score interval, peak GPU memory, decisions per second with and without
PPO, GPU-hours per million decisions and time to the same target score. Use the same GPU
type, world count, precision and rollout length. Time compilation separately. One decision
advances one world by one policy tick. Predeclare the primary comparison, minimum useful
effect, budget and treatment of multiple comparisons. A field test of several changes at
once establishes only their combined effect.

</details>

## Forgejo issue drafts

These are proposed issues. The WP codes identify work in this plan. Check for an existing
ticket before filing. Use the title, one-sentence problem and each check in **Done when**
as the Forgejo issue brief. Link dependencies by their real issue numbers when filed.

**Start with WP-02, WP-03 and WP-05.** WP-08, WP-12, WP-13 and WP-23 can proceed in
parallel. WP-01 already has a [reverse report](../experiments/control/nav_eval/repro_1025.md)
and WP-07 shipped the monitor. The follow-ups below address the remaining work.

### Phase 0 issues · Bench evidence

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| WP-02 · Calibrate the Mk2 thermal trip | The cutoff still uses a placeholder. | Operator temperature measurements | The report compares both estimates with measured rise. A controlled test shows drive cuts, stays off until disarm and logs the trip. |
| WP-03 · Decide how fast Mk2 can accelerate | We lack the pitch measurements needed to choose the command rate limit. | Operator step recordings | The existing analysis reports lift at each step, checks rotor inertia and gives a keep-or-remove decision with a tested setting. |

### Phase 1 issues · Baseline

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| WP-04 · Match drive limits on the robot and in simulation | The same policy request can reach the wheels differently. | WP-02, WP-03 | A test trace agrees through rate limiting, mixing and protection. Log the full-power fraction for WP-27. |
| WP-05 · Correct Mk2 turn-rate estimates | Camera-only motion estimates misrepresent fast turns. | Timed gyro and track samples | The independent correlation and range checks pass. C++ and Python agree on the same test inputs. |
| WP-06 · Test the fitted motion model in the estimator | A new predictor may worsen position estimates during gaps. | WP-05, WP-14, validated fit | Paired lockstep results record a keep-or-defer decision. Leave it out of the baseline if unproven. |
| WP-07a · Finish preflight and replay checks | A configuration mismatch or bad field alignment can invalidate a bout. | WP-07, test recordings | Mismatches name the differing keys. Known calibration and phantom tracks trigger recorded diagnostics. Red bouts are identifiable. |
| WP-27 · Record a rated three-controller baseline | We cannot compare real and simulated rankings from one policy. | WP-04, WP-05, WP-07a, driver | All three controllers have interleaved rated bouts with profile, voltage, start, warnings and bundle identity. Report the 99% guard check and preserve logs for rescoring. |

### Phase 2 issues · Scoring

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| WP-08 · Score simulated and recorded bouts with one library | Two scorers can disagree about the same encounter. | Mk3 weapon orientation | Both callers use `auto_battlebot/eval/nav/` and return identical events for identical inputs. Tests cover pin caps and gaps. |
| WP-09 · Review events against synchronized video | Reviewers cannot easily spot missed or mistimed events. | WP-08 event schema | Video, tracks and timeline seek together. Edits and segment approval survive a restart. |
| WP-10 · Validate the scorer and freeze the Mk2 profile | Unchecked thresholds can favour the wrong driver. | WP-09, WP-14, WP-27, reviewed bouts and pins | Publish precision, recall and support per event. Apply the 80% rule. Freeze the penalty, limits and tolerances and rescore the baseline. |
| WP-11 · Schedule blind pairs and split field bouts | Start position and test order can bias the verdict. | WP-08, WP-13 | A synthetic session tests random order, arm and autonomy boundaries, warning exclusions, ratings, pair matching and the ten-pair rule. |

### Phase 3 issues · Repeatable tests

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| WP-12 · Version the six scenario groups | Changing starts or reusing training footage makes scores incomparable. | Dedicated Mk3 replay for the held-out group | A content hash identifies the manifest. Tests detect overlap across splits. Each required group has coverage before a full verdict. |
| WP-13 · Store paired results and generate reports | An aggregate score hides uncertainty and regressions. | Metric and scenario schemas | Round-trip the Parquet rows, reject incompatible pairs and reproduce the paired intervals and per-group report from the store. |
| WP-14 · Run the deployed controller in lockstep | We lack a measured noise floor for comparing controllers. | WP-08, WP-12, WP-13 | Run the baseline against itself, publish interval widths and meet the five-minute smoke target. Repeat after WP-10 freezes the profile. |

### Phase 4 issues · Simulator and handoff

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| WP-23 · Import the local Mk2 package | Loading the fit alone omits motor, grip and sensing behaviour. | A34 packet | A synthetic CI fixture loads after relocation, rejects invalid units and held-out inputs, and verifies forward, reverse, spin, disarm and partial guard. |
| WP-28 · Trace one decision from exposure to motor voltage | Different clocks can apply a delay twice or pass future data to a controller. | WP-23, WP-14 | CPU and Warp pass the 100–147 ms example, late-frame and reset tests. Every decision advances the world by exactly 20 ms. |
| WP-29 · Reproduce the full drive response in both solvers | The two backends can disagree on reverse grip and braking. | WP-23, WP-28 | Identical tapes exercise signed slip, braking, the delayed gyro and the time-varying guard. Report per-wheel error, lift and command latency. |
| WP-24 · Accept or reject the imported dynamics | Both available drives influenced the fit. | WP-29, three sealed sessions, verified wheel telemetry | Report all four candidates against the frozen Phase 4 tests. Record a verdict by manoeuvre and keep the installed fit on failure or insufficient evidence. |
| WP-15 · Check whether simulation ranks real drivers correctly | A simulator can reproduce speeds and still choose the wrong policy. | WP-10, WP-11, WP-14, WP-27 | Publish command, response, behaviour and ranking checks for all three controllers. Repeat after any accepted model change. |
| WP-16 · Measure remaining wheel and camera errors | The current sampler misses long outages and the wheel telemetry has uncertain timing. | WP-15, timestamped wheel data, new labels | Report telemetry rate, delay, quantization and CRC errors. Test wheel residuals and camera errors separately on unseen data. Retain only verified improvements. |
| WP-30 · Match training and deployed perception | The held camera pose and the real filter can recover differently after tracking loss. | WP-05, WP-16, WP-28 | Identical delivery traces give matching estimates, rejection reasons, coasting and recovery. A test catches a second noise or latency draw. |
| WP-31 · Attribute accuracy gains and compute cost | Changing every model at once hides which change helped. | WP-14, WP-23, WP-29, WP-30 | Report the four physics and sensing combinations, individual component comparisons and throughput. Identify which changes merit matched training runs. |

### Phase 5 issues · Training and the final test

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| WP-17 · Freeze the v2 policy inputs | The actor can learn from values the robot cannot supply. | WP-05, WP-30 | Version the ordered fields, clipping, missing values and history. Python and C++ agree on sequences with gaps, overrides and resets. Legacy bundles still load. |
| WP-18 · Compare yaw control and direct wheel control | The motor output floor and wall-turn fault can bias the steering comparison. | WP-02, WP-29, operator wall test | Reproduce the low-command plateau near 280 rad/s and explain the wall fault. Both modes pass lockstep. Firmware, monitor and bundle agree on mode. Human control retains the yaw loop. |
| WP-25 · Train and export a policy with memory | Independent one-frame tests cannot verify recurrent state. | WP-17 | Recurrent PPO solves a memory task. A random-weight GRU passes a multi-step C++ self-test. Time the probe export and keep v1 bundles working. |
| WP-26 · Test adaptation within a bout | A fixed episode cannot tell us whether the policy adapts to a change. | WP-12, WP-29 | CPU and Warp reproduce hidden changes and unchanged twins from the same seed. Disabling changes recovers the original world. |
| WP-19 · Make Mk3 pushable | A prescribed opponent cannot resist a pin realistically. | Measured Mk2 and Mk3 push forces | A scripted test demonstrates a push, pin, escape and recovery from a hit. An idle Mk2 remains stable without an impact. |
| WP-20 · Recreate rail traps, tracking loss and battery sag | The usual starts omit the failures seen in the box. | Rail measurements, fresh gap and battery logs, WP-30 | Turning in place sticks and backing out escapes in the rail fixture. Separate tests match the gap and voltage traces. |
| WP-32 · Compare fitted and broader training conditions | One floor and two drives give a narrow range of grip. | WP-24 acceptance, WP-26 | Compare fitted rows, surface-only, voltage-only and combined draws with the installed randomizer. Verify partial resets and report ordinary and stress performance separately. |
| WP-21 · Run and record the training stages | A combined retrain gives no way to identify a regression. | Frozen scoring, Phase 4 verdicts and the relevant stage issues | Submit one stage at a time. Record the inputs, seeds, budget, exported bundle, baseline rerun and pass or stop decision for each stage below. |
| WP-22 · Train an Mk3 opponent if R3 needs it | Scripted pursuit may leave predictable weaknesses untested. | WP-19, R3 field exposure miss | Mk3 lands more hits on the frozen R3 policy with the paired interval above zero. Freeze that opponent before R4. |
| WP-33 · Decide whether to replace `v1.09` | A simulated improvement may disappear in the box. | WP-11, WP-21, driver | Publish at least ten complete blind pairs, exclusions, paired intervals, limits, ratings and preferences. Apply every final criterion and name the policy to keep. |

Split WP-21 into separate experiment issues as each stage becomes eligible.

| Experiment title | Ready when | Decision to publish |
|---|---|---|
| R1 · Choose the drive mode | WP-17 and WP-18 pass | Compare both modes against `v1.09` with flat walls and the original opponent. Require no headline clearly worse for integration. Use lockstep and field pairs to select the mode. |
| R1b · Test memory | R1, WP-25 and WP-26 pass | Compare the MLP, GRU and reset GRU on changed and unchanged scenarios. Check the trained export against 4 ms. Choose the MLP if the GRU fails. |
| R2 · Test physical contact | R1b has a decision and WP-19 passes | Measure wedge and pin gains over R1 and check exposure. |
| R3 · Test wall recovery | R2 and WP-20 pass | Compare rail stalls with R2, run the full suite and record the field verdict. |
| R4 · Test the opponent league | R3 misses the exposure target and WP-22 passes | Compare exposure with R3 on unseen human driving and repeat the blind test for the finalist. |

### Working agreements

- Use one Forgejo issue and worktree per independent change. Coordinate edits to
  `warp_nav.py` and `lockstep_world.py` in stage order. Run `scripts/lint` and
  `scripts/verify --changed`. Cap builds at `-j6`. Update Python mirrors and shared test
  inputs with C++ changes.
- The operator handles driving, flashing, physical measurements, manual labels and ratings.
  Software tasks prepare the tools. Never send drive commands from an agent or change
  files under `data/`. Keep private recordings local.
- Route training through WP-21 and `training/gpu_queue.py` with `--work` and `--profile`.
  Record results in `docs/experiments/control/nav_eval/`. Keep a failed check visible.
- This revision incorporates the A26–A34 test-box proposals. The earlier decisions Q1–Q57,
  amendments A1–A25 and original work assignments remain available with
  `git show 88d95cb4:docs/plans/nav_scoring_and_rl_v2_plan.md`.
