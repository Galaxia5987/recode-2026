# DESIGN: Swerve pose estimator

Status: proposal, no code changed yet. Written 2026-12-10.

**Decision: wrap WPILib's `SwerveDrivePoseEstimator` behind our own small interface. Do not write a custom Kalman filter now.**
Most of the accuracy we can gain is outside the filter core: section 0 lists defects in today's pipeline that matter more than the choice of filter.

What this is based on:

- `REPO_MAP.md` (971's y2025 and y2024 estimators), plus the 971 source at the same commit (`fce615bd`) for the y2025 localizer, `kf.h`, `velocity_ekf.h` and the `hybrid_ekf.h` header. Other statements about 971 come from the map.
- Our code as of `90d74a5`, read but not run.
- The `wpimath` and `commandsv3` 2027.0.0-alpha-8 sources (the versions in `build.gradle`), read to confirm how the WPILib estimator and the scheduler behave.
- Every number below is a starting value to tune from logs, not a measured result.

Conventions used throughout: poses are in the WPILib blue-origin field frame on both alliances; x forward, y left, yaw counter-clockwise positive; metres, radians, seconds.

## 0. What exists today, and what has to change first

`BetterPoseEstimator` (copied from 6328) already implements the same constant-gain filter WPILib uses, including the odometry buffer. So the filter core is not what is holding us back. These are:

| # | Where | Problem | Effect |
|---|---|---|---|
| 1 | `Vision.kt:111-117` | With more than 2 tags, the pose is hard-reset to the vision pose every 2.5 s through `drive::resetOdometry`. | Bypasses the filter, clears the pose buffer, and in sim teleports the simulated robot. |
| 2 | `VisionIOPhotonVision.kt:42-115` | `inputs.estimatedPose` persists between loops. A loop with no new frame fuses the previous frame again. | One measurement is counted several times. |
| 3 | same | Only the last frame of a loop is kept. `observation!!` (line 111) throws if a single visible tag is not in the layout. `tagIds` is never filled, and `tagIdsToFilter` and `botRotation` are unused. | Lost frames, possible crash, no tag filtering. |
| 4 | `BetterPoseEstimator.java:27` | State std devs are (0.3, 0.3, 0.01). With our vision std devs the gain is about 0.9 at 1 m and 0.4 at 4 m (section 3). | The estimate follows each vision frame almost entirely, so it jitters. |
| 5 | `Vision.kt:93-98` | The std dev is divided by tag count twice (d²/n²). | Far multi-tag poses are trusted as much as close ones. Probably unintended. |
| 6 | `Robot.kt:137-149` | `simulationPeriodic` feeds the true maple-sim pose into the estimator every loop with 1 cm std dev. | Sim cannot show any estimator bug. |
| 7 | `Initializer.kt:89` | The PhotonVision sim camera is placed at `drive.pose`, the estimate, not at the true pose. | Sim vision only confirms the estimate and can never correct drift. |
| 8 | `Initializer.kt:92`, `Vision.kt:74` | Replay mode creates no vision IOs, and the log key is built from an input field (`inputs[i].name`). | Vision cannot be replayed, which blocks the tuning method in section 3. |
| 9 | `DriveCommands.java:89-93, 101-107` | `resetOdometry` absorbs the gyro offset, then `resetGyro` also calls `pigeon.setYaw`. By my trace the heading ends at 2·reset − oldYaw, correct only if the raw yaw already equalled the reset value. | Wrong heading after a reset; item 1 and item 6 currently hide it. Confirm with unit test U6. |
| 10 | `BetterPoseEstimator.java:43, 183` | First odometry sample is differenced against zeroed wheel positions. A vision timestamp in the future is silently clamped to the newest sample. | Pose jump at boot after a code restart; a wrong time base goes unnoticed. |
| 11 | `Drive.java:268-274` | When the gyro reconnects, heading snaps from the wheel-integrated value back to the raw gyro value. | Heading jump. |
| 12 | `GyroIOSim.java:21-22` | A value already in rad/s is passed through `degreesToRadians`. | Sim yaw rate is 57× too small. |
| 13 | `Drive.java:105` vs `TunerConstants.java:114` | Sim physics uses a 2.00 in wheel; odometry uses 2.04 in. | 2 % odometry scale error in sim. Useful as a drift test, but it should be deliberate. |

Items 2, 6, 7 and 8 must be fixed before any tuning, because until then neither sim nor replay tells the truth.

## 1. Recommendation: wrap WPILib, no custom Kalman filter

**Why wrapping fits our robot**

- **The problem collapses to what WPILib already solves.** Our odometry (four modules sampled at up to 250 Hz, plus a Pigeon 2) gives accurate short-term displacement. PhotonVision gives a full field pose. With odometry as the process input and vision measuring the pose directly, a Kalman filter reduces to a per-axis blend between the two. That is exactly what `SwerveDrivePoseEstimator` implements.
- **Latency compensation comes with it** and is exact for this model (section 4).
- **The reference repo does not argue for a custom filter.** 971's deployed y2025 filter runs with Q = 1 and R = I defaults, ignores capture time and ignores auto init. Their replay binary builds a different estimator. The carefully engineered parts of 971 are the rejection rules, the noise scaling and the history buffer in y2024, and all of those sit outside the filter core. We take those.
- **What a custom filter would add, we can get more cheaply:**

| Custom filter feature | Our substitute |
|---|---|
| Covariance that grows without vision | Time since last accepted measurement widens the jump gate (section 5) and is published as a confidence signal. |
| Velocity states | Module velocities through kinematics, with yaw rate from the gyro. Measured, not estimated. |
| Mahalanobis gating | Fixed gates on the innovation at capture time. |
| Accelerometer fusion | Not used. 971 has it wired in with weight 0.0. |

**Wrap WPILib or keep `BetterPoseEstimator`'s math?** They are the same filter. I recommend delegating to WPILib and keeping a facade with our API.

| | `BetterPoseEstimator` | WPILib alpha-8 |
|---|---|---|
| Gain formula | q / (q + √(q·r)) | identical |
| Rotation inside the odometry twist | from wheels, heading then overwritten by gyro | gyro delta |
| Vision arriving out of timestamp order | applied to the current estimate | later updates are discarded |
| Buffer length | 2.0 s | 1.5 s |
| Tests | none in this repo | upstream |

The WPILib behaviour on out-of-order measurements is the one real drawback. It costs one camera's correction now and then when two cameras have different latency. Sorting each loop's measurements by timestamp removes most cases; we log the rest (`OutOfOrderCount`).

**Would an EKF be better?** In theory it can do more. For this robot, this season, I do not expect it to be more accurate, and 971's code does not show that it is.

- **971's swerve pose filter is not an EKF.** `y2025/localizer/kalman_filter_localizer.cc` is a linear constant-velocity Kalman filter. The robot config starts it with no tuning flags, so Q is the default 1.0, and it discards the capture time (`(void)capture_time`).
- **971's two EKFs do other jobs.** `VelocityEkf` estimates swerve velocity from a dynamics model driven by motor currents; the localizer reads it only behind `--use_swerve_extended_kalman_filter`, which is off. `HybridEkf` is the 12-state tank-drive filter used through y2024.

What an EKF would add over the WPILib wrap, and what that is worth to us:

| EKF feature | Worth to us |
|---|---|
| Gain that follows the covariance: large after a blind stretch, small once converged | Modest. The widening jump gate and the per-frame gain cover most of it. |
| Coupling between heading error and position error, so position fixes also correct heading | Small. The Pigeon keeps heading error small, and multi-tag corrects it directly. |
| Innovation gating from the covariance | Small. Fixed gates do the same job with less to tune. |
| Extra states: wheel slip, wheel-radius scale, gyro scale, camera time offset | The real long-term gain. It needs a dynamics model and much more tuning. |

What it costs: a state-and-covariance history with replay for latency (971's `HybridEkf` ships with full rewind turned off to save CPU), keeping P well-conditioned, a Q with real units to tune, and tests. 971's own source carries TODOs for covariance initialisation and for missing filter tests.

**When to revisit.** Build a custom filter if either of these holds after section 0 is fixed and the wrap is tuned:

- Logs show the constant gain cannot meet both targets at once: stationary jitter under 1 cm at shooting range, and recovery from a 0.3 m disturbance within 1 s.
- Wheel slip (defence, bumps) is the dominant error and the skid detector with odometry distrust (section 3) does not contain it. That is the case for slip states, and the one an EKF genuinely solves better.

The interface in section 6 lets a second implementation run in shadow and be compared in replay.

## 2. State, process model, measurement models

**State.** `[x, y, θ]`: field pose of the robot centre. Internally it is two things: the odometry pose, and a vision correction (an SE(2) offset) that maps odometry onto the field. The filter in effect estimates slow odometry drift.

Not in the state: velocity, gyro bias (absorbed by the θ correction), module angles.

**Process model.** For each odometry sample k with timestamp t_k:

1. Per module, distance delta Δd_i = (drive position in rad) × wheel radius, at the module's steer angle.
2. Inverse kinematics turns the four module displacements into a twist (dx, dy).
3. dθ = yaw_k − yaw_(k−1) from the gyro. If the gyro is disconnected, use the wheel-derived dθ.
4. odom_k = odom_(k−1) ⊕ exp(twist), a constant-curvature arc.
5. estimate_k = correction ∘ odom_k.

**Velocity output**, outside the filter: robot-relative velocity from module velocities through kinematics, with ω replaced by the gyro yaw rate when connected. Field-relative velocity rotates that by the estimated heading.

**Vision measurement model.** z = `[x, y, θ]` + noise, H = I. The pose comes from the PnP solve upstream:

- Multi-tag: the coprocessor solves `field→camera` over all tag corners. Then `field→robot = field→camera · (robot→camera)⁻¹`.
- Single tag: `field→robot = field→tag · (camera→tag)⁻¹ · (robot→camera)⁻¹`. Only x and y are fused; θ gets an effectively infinite std dev.

**Update at capture time t**, as WPILib does it:

1. e = estimate(t)⁻¹ ∘ z, a transform in the robot frame at time t.
2. Scale each component: (k_x·e_x, k_y·e_y, k_θ·e_θ), with k = σ_q / (σ_q + σ_r) per axis. This is WPILib's q / (q + √(q·r)) simplified.
3. Apply the scaled transform to estimate(t), then re-apply the odometry motion since t.

Two consequences:

- **σ_x must equal σ_y.** The gains are applied in the robot frame at capture time, not the field frame, so unequal values would rotate with the robot.
- **Angle wrapping is handled by `Rotation2d`.** e_θ is always in (−π, π], so the correction takes the short way round. We never hold θ as a bare `double` inside the estimator.

**If we ever go custom**, the shape would be an error-state filter on `[x, y, θ]` with the odometry twist as input, P grown by Q scaled with distance travelled rather than time, a chi-square gate on the innovation, and measurement replay from a state history for latency. Not planned.

## 3. Choosing Q and R

**How the gain behaves.** k = σ_q / (σ_q + σ_r), applied once per accepted frame.

- Only the ratio matters. σ_q is a trust knob, not a physical process noise, so measure R and then choose Q for the response you want.
- The gain is per measurement, not per second. After n frames the remaining error is (1 − k)ⁿ. A second camera or a higher frame rate converges faster and jitters more.

| k | Frames to remove 95 % of an error | Time constant at 30 accepted frames/s |
|---|---|---|
| 0.02 | 148 | 1.65 s |
| 0.05 | 58 | 0.65 s |
| 0.1 | 28 | 0.32 s |
| 0.2 | 13 | 0.15 s |
| 0.5 | 4 | 0.05 s |
| 0.9 | 1.3 | 0.01 s |

**Q, starting values.** State std devs (0.02 m, 0.02 m, 0.005 rad), replacing (0.3, 0.3, 0.01).

**R, starting model.** A pure function of one observation:

```
d = mean camera-to-tag distance (m)      n = tags used

multi-tag (n >= 2):  sigma_xy = 0.02 * d^2 / n   [m]     sigma_theta = 0.06 * d^2 / n   [rad]
single tag:          sigma_xy = 0.05 * d^2       [m]     sigma_theta = 1e6 (heading not fused)

then multiply sigma_xy and sigma_theta by:
  ambiguity factor (single tag only) = 1 + ambiguity / 0.1
  motion factor                      = 1 + |v| / (2 m/s) + |omega| / (2 rad/s)
  camera factor                      = CameraConfig.stddevFactor (default 1.0)
clamp sigma_xy to [0.01, 5.0]
```

- **Distance.** PnP depth error for a fixed-size tag grows roughly with d². Check the exponent with test R3 instead of trusting it.
- **Tag count.** Divide by n once. Multi-tag also removes the single-tag pose ambiguity, which is why its base value is lower.
- **Ambiguity.** PhotonVision's `poseAmbiguity` only means something for a single tag. A value of −1 means invalid. For multi-tag, ignore it.
- **Motion.** Taken from 971's y2024 `(1 + |robot speed|)`. Blur and timestamp error both grow with speed.
- **Heading.** Only multi-tag corrects heading, slowly. The gyro is far better short-term, and a single tag's yaw is the least reliable part of its pose.

Resulting gains with the starting values, robot stationary:

| Case | σ_xy | k_xy | k_θ |
|---|---|---|---|
| Multi-tag, 2 tags, 1.5 m | 0.023 m | 0.47 | 0.07 |
| Multi-tag, 2 tags, 3 m | 0.090 m | 0.18 | 0.02 |
| Multi-tag, 3 tags, 5 m | 0.167 m | 0.11 | 0.01 |
| Single tag, 1 m | 0.050 m | 0.29 | 0 |
| Single tag, 2 m | 0.200 m | 0.09 | 0 |
| Single tag, 2 m, ambiguity 0.1 | 0.400 m | 0.05 | 0 |
| Single tag, 4 m | 0.800 m | 0.02 | 0 |

For comparison, today's values give k_xy = 0.91 for a single tag at 1 m, 0.38 at 4 m, and 0.91 for three tags at 3 m.

**Odometry distrust (phase 2).** WPILib fixes Q at construction, but dividing σ_r by c is equivalent to multiplying σ_q by c. After a detected skid, collision or tilt, use c = 4 for 0.5 s. First validate the existing skid detector on logs; its output is logged today but unused. Never drop odometry samples on a skid: wheel positions are absolute, and dropping samples loses nothing but timing.

**Tuning procedure**

1. Run wheel radius characterization (already in `DriveCommands`). A wrong radius looks like vision noise.
2. Measure R (test R3). Fit the base values and the distance exponent. A non-zero mean error is a calibration or camera-mount error: fix that, do not inflate R.
3. Choose σ_q in replay: re-run one log with several values and compare stationary jitter with recovery time. This is our version of 971's "tuning values are flags you can change in replay".
4. Fit the motion factor from driving logs: innovation size against speed and yaw rate.

## 4. Latency compensation

**Mechanism**, confirmed in the alpha-8 source of `PoseEstimator`:

1. Every odometry sample is stored as (timestamp → odometry pose) in a 1.5 s buffer.
2. A vision measurement with capture time t looks up the odometry pose at t, interpolating between samples.
3. It looks up the estimate at t: the most recent vision correction at or before t, applied to that odometry pose.
4. The correction is computed and scaled at t (section 2), and stored keyed by t.
5. Vision corrections with a timestamp later than t are discarded.
6. The current estimate is the corrected pose at t plus the odometry motion from t to now.

So the measurement is compared with where we believed the robot was when the image was taken, and everything the wheels and gyro saw since is kept.

**What WPILib does silently, so we must check it ourselves**

- A timestamp newer than the newest odometry sample is clamped to it. A future timestamp is therefore accepted with no compensation.
- A measurement older than 1.5 s is dropped with no signal.
- A measurement at the same timestamp as an earlier one compounds with it. This is why finding 2 matters.

**Rules**

- Add this loop's odometry samples before any vision, so the buffer brackets the capture time.
- Collect measurements from all cameras, sort by timestamp ascending, then apply.
- Process each frame once: per camera, require timestamp > last processed timestamp.
- The estimator never reads a clock. `now` and every timestamp are passed in. This is 971's rule that estimators take time only from the event loop, and it is what keeps replay deterministic.
- Any camera whose `robotToCamera` changes (it is a lambda in `CameraConfig`) must have the transform sampled at capture time, not at processing time.

**Timestamp bases**

| Source | Stamped by | Note |
|---|---|---|
| Odometry, real | `RobotController.getTime()/1e6` minus mean CAN latency (`PhoenixOdometryThread.java:141`) | Microsecond robot clock, converted to seconds. |
| Odometry, sim | `Timer.getTimestamp() − 0.02 + i·dt` (`PhoenixUtil.java:96`) | |
| PhotonVision | `result.timestampSeconds` | Must be the same clock as odometry. Not verified for the 2027 alpha PhotonLib; test R1 checks it. |
| Estimator "now" | `Timer.getTimestamp()` | Expected to be the logged, replayable loop timestamp under AdvantageKit; confirm in replay. |

A timestamp error of δt produces a pose error of about v·δt plus ω·δt times the distance to the tag. At 4 m/s, 10 ms is 4 cm. Latency compensation cannot repair this; only correct timestamps can.

## 5. Outlier rejection

Checks run in this order, cheapest first. The first failure rejects the observation and increments a per-camera counter for that reason.

| # | Reason code | Rule (starting value) | Origin |
|---|---|---|---|
| 1 | `STALE_FRAME` | timestamp ≤ last processed for this camera | new (finding 2) |
| 2 | `BAD_TIMESTAMP` | not finite, or later than now + 5 ms | 971 "from the future" |
| 3 | `TOO_OLD` | now − timestamp > 0.3 s | 971 uses 50–100 ms; PhotonVision is slower |
| 4 | `NO_TAGS` / `UNKNOWN_TAG` | no tags, an ID not in the layout, or an ID in `tagIdsToFilter` | 971 whitelist |
| 5 | `AMBIGUITY` | single tag and (ambiguity > 0.2 or ambiguity < 0) | ours today; 971 uses 0.3–0.4 |
| 6 | `TOO_FAR` | single tag: d > 4.0 m; multi-tag: mean d > 6.0 m | 971: 4.5–5 m |
| 7 | `OFF_FIELD` | x or y outside the field rectangle | ours today |
| 8 | `BAD_HEIGHT` | \|z\| > 0.3 m | ours today |
| 9 | `BAD_TILT` | solved roll or pitch differs from the gyro's at capture time by > 10° | new; catches flipped single-tag solutions |
| 10 | `SPINNING` | \|ω\| > 5 rad/s | 971 rejects on speed in auto |
| 11 | `YAW_MISMATCH` | \|vision yaw − estimate yaw at capture\| > 10° (single) or > 25° (multi-tag) | 971 y2024: 5° auto, 30° teleop |
| 12 | `JUMP` | distance to estimate at capture > min(0.5 m + 0.5 m/s × time since last accepted, 3 m) | 971 WeightedAverage: fixed 0.5 m |

**When the innovation gates (11, 12) are off**

- **Robot disabled.** People carry the robot, and the wheels do not see it.
- **Not yet localized.** `localized` becomes true at the first accepted multi-tag observation or an explicit `resetPose` (auto start). If no explicit reset has happened, the first multi-tag fix is applied as a reset, not a blend.

**Re-seed rule.** Gates can lock out correct measurements if our estimate is the thing that is wrong. If 15 consecutive multi-tag observations spanning at least 0.5 s fail only gates 11 or 12, and agree with each other within 0.3 m and 10° (circular difference), reset the pose to the newest one and count a `RESEED`. This replaces the 2.5 s hard reset in `Vision.kt`.

**Detector side.** 971 also rejects in the detector: decision margin below 50, corners within 25 px of the image edge. Set the equivalent pipeline options in the PhotonVision UI instead of writing robot code for them.

## 6. Classes and loop order

Our interface is called `Localizer` to avoid clashing with WPILib's `PoseEstimator`.

```
frc/robot/subsystems/localization/
  Localizer.kt            interface, below
  WpilibLocalizer.kt      wraps SwerveDrivePoseEstimator
  VisionObservation.kt    raw observation from one camera frame
  VisionStdDevs.kt        pure function: observation + motion -> (sigma_xy, sigma_theta)
  VisionFilter.kt         pure function: observation + context -> Accepted | Rejected(reason)
  RejectionReason.kt      enum, section 5
frc/robot/subsystems/vision/
  VisionIO                inputs become an array of observations per loop
  Vision.kt               gather, filter, sort, feed
frc/robot/subsystems/drive/
  Drive.java              feeds odometry samples; no longer owns pose logic
```

```kotlin
interface Localizer {
    val pose: Pose2d                       // latest estimate
    val odometryPose: Pose2d               // wheels + gyro only, for logging
    val robotVelocity: ChassisVelocities
    val fieldVelocity: ChassisVelocities
    val localized: Boolean
    fun timeSinceVisionSec(nowSec: Double): Double

    fun addOdometry(sample: OdometrySample)      // timestamp, yaw, roll, pitch, module positions
    fun setVelocity(robotRelative: ChassisVelocities)
    fun addVision(m: VisionMeasurement)          // already filtered: timestamp, Pose2d, sigma_xy, sigma_theta
    fun poseAt(timestampSec: Double): Pose2d?    // null outside the buffer
    fun tiltAt(timestampSec: Double): Rotation3d?
    fun resetPose(pose: Pose2d)
}
```

`WpilibLocalizer` holds:

- a `SwerveDrivePoseEstimator` with the section 3 state std devs;
- a parallel `SwerveDriveOdometry`, because WPILib does not expose the odometry-only pose;
- the roll/pitch buffer that `BetterPoseEstimator` already has.

Behaviour that fixes findings 9–11:

- **Seeding.** On the first odometry sample it calls `resetPosition(yaw, positions, initialPose)`, so non-zero encoder positions cannot cause a jump.
- **Resets.** `resetPose` is the only way to change the pose. Nothing calls `pigeon.setYaw` after boot; the estimator owns the gyro offset.
- **Gyro fallback.** `Drive` keeps a continuous yaw: gyro delta when connected, wheel delta when not. It never snaps back to the raw gyro value.

`VisionFilter` and `VisionStdDevs` take no singletons and no clock, so they can be unit-tested without the HAL.

Callers move from `BetterPoseEstimator.getInstance()` to the `Localizer`: `Drive`, `Vision`, `DriveCommands`, `ObjectDetection` (`getEstimatedPoseAtTimestamp` becomes `poseAt`), and `Robot.simulationPeriodic` (deleted).

**Order of operations, every loop.** `Scheduler.run()` in alpha-8 runs periodic callbacks first, in registration order, then triggers, then commands. `Drive` registers its callback before `Vision` (`Initializer.kt` creates `drive` first), and that order must be kept.

1. `Drive.periodic`: take `odometryLock`, update and log gyro and module inputs, release the lock.
2. For each odometry sample, oldest first: build module positions, pick the yaw (gyro or fallback), call `localizer.addOdometry`.
3. Once per loop: compute robot-relative velocity and call `localizer.setVelocity`.
4. `Vision.periodic`: for each camera, update and log inputs, then collect every observation newer than that camera's last processed timestamp.
5. Merge all cameras' observations and sort by timestamp.
6. For each observation: build the context (`poseAt`, `tiltAt`, velocity, enabled, localized, time since vision), run `VisionFilter`, then either count the rejection or call `localizer.addVision` with the computed std devs.
7. Evaluate the re-seed rule.
8. Log outputs (section 7).
9. Triggers and commands run, using this loop's pose.
10. Sim only: step the arena. No ground-truth pose is fed back.

The estimator is used from the main thread only. The odometry thread only fills queues.

## 7. Testing plan

**Unit tests** (JUnit, no HAL; `build.gradle` already runs JUnit 5)

| # | Test | Pass condition |
|---|---|---|
| U1 | No vision | Estimate equals odometry. |
| U2 | Stationary, constant vision offset | Error after n frames is (1 − k)ⁿ of the offset. |
| U3 | Constant velocity, vision delayed 50, 100, 200 ms with the true pose at capture | Error stays near zero. The same test with timestamp = now gives v × delay. |
| U4 | Heading across ±π: estimate −179°, vision +179° | Correction is 2°, not 358°. |
| U5 | First sample with non-zero encoder positions | No pose jump. |
| U6 | `resetPose`, then keep feeding the same gyro yaw | Heading stays at the reset value. |
| U7 | Gyro disconnects and reconnects while turning | No heading jump. |
| U8 | Same frame offered twice; future timestamp; 2 s old timestamp | Each rejected with the right reason, and the counter increments. |
| U9 | Two cameras, interleaved timestamps | Applied in timestamp order. |
| U10 | Std-dev model | Grows with distance, ambiguity and speed; shrinks with tag count. |
| U11 | Each rejection rule, one case just inside and one just outside | Correct verdict. |
| U12 | Re-seed: consistent rejected fixes, then inconsistent ones | Re-seeds only in the first case. |

U8 exists because of 971: the map notes their rejection counters appear never to reach the published stats.

**Simulation** (maple-sim plus PhotonVision sim). First fix findings 6, 7 and 12: the sim camera uses the true pose, and no truth is fed to the estimator. Then log the error against the true pose.

| # | Scenario | Starting target |
|---|---|---|
| S1 | Stationary within 3 m of tags | Error < 2 cm, < 1° |
| S2 | Drive at up to 3 m/s with tags in view | RMS error < 5 cm |
| S3 | Spin in place at 1, 3, 6 rad/s | No translation drift above 5 cm; frames rejected above 5 rad/s |
| S4 | Camera latency 20, 50, 100 ms with jitter (`SimCameraProperties`) | Same as S2 |
| S5 | Hit a wall, wheels slip | Error back under 5 cm within 1 s |
| S6 | Inject a fake pose 2 m away, and a mirrored single-tag pose | Rejected: `JUMP`, `YAW_MISMATCH` or `BAD_TILT` |
| S7 | Move the robot 3 m while disabled | Estimate follows within 2 s |
| S8 | Start enabled with a 1 m wrong pose | One `RESEED`, then normal tracking |
| S9 | Camera disconnects for 10 s while driving, then returns | No single-loop jump above 5 cm other than a re-seed |

**Replay.** After finding 8 is fixed, record one driving log and re-run it with different Q, R and gate values. Compare innovation statistics and rejection counts.

**Real robot**, in this order:

| # | Test | What it shows |
|---|---|---|
| R1 | Log now − vision timestamp per camera. Then spin in place and compare vision yaw with gyro yaw over time. | Latency is positive and plausible (20–100 ms). A phase lag between the two yaw traces is a timestamp offset. |
| R2 | Park the robot at a surveyed pose; read each camera's raw pose separately. | Bias under 2 cm and 1°, and cameras agree. Otherwise fix calibration or `robotToCamera`. |
| R3 | Stationary at 1, 2, 3, 4, 5 m, single-tag and multi-tag, 10 s each. | Std dev against distance: the R model. |
| R4 | Odometry only: 5 m straight, 10 turns in place, a square back to the start. | Wheel radius, gyro scale, drift per metre. |
| R5 | Fused: drive past tags, shove the robot sideways, cover the cameras for 10 s while driving. | Smoothness, recovery time, gate behaviour. |
| R6 | Carry the robot 3 m while disabled. | Estimate follows. |
| R7 | Run one auto path five times; measure the end position with a tape. | Repeatability. |
| R8 | Repeat a reset-heading and a short drive on the red side. | Nothing is alliance-flipped inside the estimator. |
| R9 | Unplug a camera, then the gyro, while driving slowly. | Alerts fire, fallback works, no jump on reconnect. |

**What to log** (AdvantageKit; inputs first, because replay needs them)

- Inputs, per camera: connected, and for every frame its timestamp, pose, tag IDs, ambiguity, mean tag distance, single or multi. Log key from the camera config, not from an input field.
- Inputs, drive: already logged (odometry timestamps, module positions, yaw, roll, pitch).
- `Localization/Pose`, `OdometryPose`, `Correction` (the offset between them), `FieldVelocity`.
- `Localization/Localized`, `TimeSinceVisionSec`, `ReseedCount`, `OutOfOrderCount`.
- Per camera: accepted poses, rejected poses, a counter per `RejectionReason`, latency, innovation distance and yaw, σ_xy, σ_θ, gain.
- `Drive/IsSkidding`, tilt, gyro connected.
- Sim only: true pose, position error, heading error.

## Where we deliberately differ from 971

| Topic | 971 | Us | Why |
|---|---|---|---|
| Filter | Own KF in C++ on an Orin | WPILib wrap in Kotlin | Section 1. |
| State | `[x, y, θ, vx, vy, ω]`, odometry velocity as a measurement with R = I | `[x, y, θ]`, odometry displacement as the process input | Wheel and gyro displacement is better than a constant-velocity model. |
| Heading | Vision plus integrated ω only (open question in the map) | Gyro yaw is primary; multi-tag corrects slowly | The Pigeon is our best heading sensor. |
| Latency | y2025: none. y2024: state at capture, correction applied now | Full compensation from the odometry buffer | Free for our model. |
| Vision noise | y2025: variance ∝ d². y2024: no growth past 1 m | σ ∝ d²/n, with ambiguity and motion factors | Matches PnP geometry; verified by R3. |
| Tag count | Unused; each tag is a separate measurement | Multi-tag PnP on the coprocessor; n enters R | Removes single-tag ambiguity. |
| Frame conventions | An undocumented −π/2 on θ | `Transform3d` composition only, no scalar yaw offsets | Each offset like that is a future sign bug. |
| Auto init | KF ignores it | Explicit `resetPose` | We need a defined start. |
| Lock-out recovery | Jump gate with no escape | Re-seed rule | A wrong estimate must be able to recover. |

Taken from 971 unchanged in spirit: per-reason rejection counters, speed-scaled noise, the yaw gate, future-timestamp rejection, time only from the loop, and tuning in replay.

## Risks and common bugs

**Signs and frames**

- `Rotation3d` pitch is positive nose-down. A camera tilted up has negative pitch; `FRONT_CONFIG` uses −20°. Confirm on the robot with R2.
- PhotonVision's `cameraToTarget` uses x forward, y left, z up. OpenCV uses z forward. Do not mix them.
- Transform order: `field→tag · (camera→tag)⁻¹ · (robot→camera)⁻¹`. Reversing any factor gives a plausible but wrong pose.
- Module order (FL, FR, BL, BR) must match between kinematics and every positions array.
- The estimator is always blue-origin. Flip targets, paths and driver input for red, never the pose.
- The tag layout is `FRC_2026_REBUILT_ANDY_MARK`. It must match the field actually installed at the event.

**Units**

- WPILib takes std devs, not variances. 971's y2025 passes d² as a variance, and `BetterPoseEstimator`'s `qStdDev*` fields actually hold variances.
- Pigeon reports degrees and deg/s. Phoenix reports rotations. `RobotController.getTime()` is microseconds. PhotonVision timestamps are seconds.
- Finding 12 is exactly this class of bug.

**Rotation wrapping**

- Any subtraction of two headings held as `double` must be wrapped. Prefer `Rotation2d.minus`.
- Never average headings arithmetically; use a circular mean. The re-seed consistency check needs this.

**Timestamps**

- Vision and odometry must share one clock (R1).
- Future timestamps are clamped silently by WPILib (rule 2 catches them).
- A frame must be fused once (rule 1).
- A moving camera needs its transform at capture time.

**Other**

- Out-of-order vision discards later corrections in WPILib. Sort, and watch `OutOfOrderCount`.
- σ_x must equal σ_y (section 2).
- Gates can lock out good data. Watch `ReseedCount`; if it is non-zero in normal driving, a gate is too tight or the heading is wrong.
- WPILib 2027 is an alpha. The API read here is alpha-8; re-check `PoseEstimator` when the version is bumped.

## Open questions for the team

1. Is any camera on a moving mechanism? `robotToCamera` being a lambda suggests it might be.
2. How many cameras will run? `LEFT_CONFIG` is defined but not registered.
3. Which field variant will our events use, AndyMark or welded?
4. Should multi-tag vision correct heading at all? This design says yes, slowly.

## Suggested order of work

1. Fix findings 2, 3, 6, 7, 8 and 12: correct vision IO, replayable vision, an honest sim.
2. Add the section 7 logging on the current estimator, to get a baseline.
3. Add `Localizer` and `WpilibLocalizer`, with unit tests U1–U9. Run it in shadow next to `BetterPoseEstimator` and compare in sim and replay.
4. Add `VisionStdDevs` and `VisionFilter` with U10–U12. Remove the 2.5 s hard reset (finding 1).
5. Switch callers, remove `pigeon.setYaw` from resets (finding 9), delete `BetterPoseEstimator`.
6. Tune on the robot with R1–R9.
