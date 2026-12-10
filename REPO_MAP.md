# REPO_MAP: Pose estimation in frc971/971-Robot-Code

Source: `github.com/frc971/971-Robot-Code` @ `fce615bd` (2025-07-20). The code is C++ on **AOS** (971's own pub/sub framework with flatbuffers), built with Bazel. It does not use WPILib's pose estimators or AdvantageKit.
This map covers the newest estimator, **`y2025` (a swerve drive)**. The **`y2024` (tank drive)** estimator is covered too, because it handles vision latency and noise more carefully.

## 1. Where pose estimation lives

**y2025, `y2025/localizer/`.** Runs as `localizer_main` on node `orin1` (an NVIDIA Orin).
- `localizer.h/.cc`: abstract base class **`Localizer`**.
  - Its constructor subscribes to the camera, drivetrain status and auto-init channels.
  - `HandleTargetPoseFbs()` turns one tag detection into a field pose and filters it.
  - `HandleSwerveStatus()` integrates velocity into `estimated_pose_`.
  - A 10 ms `AddPhasedLoop` calls `SendOutput()` and `SendStatus()`.
  - Subclasses implement `HandleDetectedRobotPose()`, `HandleEstimatedSwerveState()`, `HandleAutonomousInit()` and `SendOutput()`.
- `kalman_filter_localizer.cc`: **`KalmanFilterLocalizer`**. A linear KF with 6 states `[x, y, θ, vx, vy, ω]` (`StateIdx`). The prediction model is `A`: ẋ=vx, ẏ=vy, θ̇=ω. **This is what `localizer_main.cc` runs.**
- `weighted_average_localizer.cc`: **`WeightedAverageLocalizer`**, a complementary filter. It averages the tag poses, then blends them with the integrated odometry pose using `--vision_weight`, default 0.01. **This is what `localizer_replay.cc` runs.**
- `frc971/estimation/kf.h`: generic **`Kf<N>`**.
  - `Correct(z, H, R, now)` first predicts to `now`, using `DiscretizeQAFast` on the continuous Q and A.
  - It then applies a standard KF update. `X_hat_mut()` is used to wrap θ.
- Output: `frc971.control_loops.swerve.LocalizerState` (x, y, θ, vx, vy, ω) on `/localizer`. Debug output: `y2025.localizer.Status` (`status.fbs`).

**y2024, `y2024/localizer/localizer.{h,cc}`.** **`Localizer`** wraps **`HybridEkf<double>`** (`frc971/control_loops/drivetrain/hybrid_ekf.h`).
- HybridEkf has 12 states: x, y, θ, left/right encoder and velocity, voltage errors, angular error, longitudinal velocity offset, lateral velocity.
- It keeps a history buffer of `kSaveSamples = 200` samples.
- `Corrector` measures each tag in heading/distance/skew space. `XyzCorrector` is an alternative that measures x/y/θ directly (`--do_xytheta_corrections`).

## 2. Inputs to the estimator

| Input | Source → channel | Read / converted in |
|---|---|---|
| **Drive encoders** | TalonFX via Phoenix6 on the Orin (`y2025/orin/ctre_interface.cc`) → `CanPosition` on `/drivetrain`. Each module's `translation()->position()` comes with a CTRE signal `timestamp()` (`frc971/wpilib/talonfx.h: GetTimestamp()`). | `NaiveEstimator::Update()`. Per module, velocity = Δposition / Δ(CAN timestamp). That velocity is rotated by (module steer angle + robot θ) into the field frame, and the 4 modules are averaged. |
| **Steer angles** | Absolute encoders read on the roboRIO (`y2025/wpilib_interface.cc`, `swerve_encoders_.PopulatePosition`) → `Position` on `/drivetrain`. | `ContinuousAbsoluteEncoderZeroingEstimator` (one per module) adds the offset. |
| **Gyro, path A** | The IMU board's yaw-rate output as a PWM duty cycle, read by `DMAPulseWidthReader` on the roboRIO → `frc971.sensors.GyroReading` on `/drivetrain`. Duty cycle 0.1–0.9 maps to ±2000°/s. | `SwerveControlLoops::RunIteration()`. Zeroed by averaging while still (range must be < 0.15). |
| **Gyro and accel, path B** (preferred when available) | Dual IMU (Murata + TDK) on CAN → `DualImuBlender` (`frc971/imu_fdcan/`; it switches to the TDK when the Murata saturates) → `IMUValuesBatch` on `/orin1/localizer` at about 2 kHz. | `ImuZeroer` (`frc971/zeroing/imu_zeroer.h`, 200-sample average). `ZeroedGyro().z()` overrides path A. Accel is blended into velocity by `accel_weight`, which is **0.0** in `y2025/control_loops/swerve/parameters.h`, so accel is effectively unused. |
| **Fused velocity** | `SwerveControlLoops` publishes `swerve.Status` on `/drivetrain`, containing `naive_estimator.x_hat` and `velocity_ekf.x_hat`. | `Localizer::HandleSwerveStatus()` reads the naive estimator by default, or the EKF with `--use_swerve_extended_kalman_filter`. It integrates vx, vy, ω × dt, with dt taken from the `monotonic_timestamp_ns` values. |
| **Vision** | Two MIPI cameras on `orin1`. `argus_camera` (NVIDIA Argus) → `CameraImage` → `apriltag_detector` (CUDA, `frc971/orin/gpu_apriltag.cc`, tag36h11) → `frc971.vision.TargetMap` on `/orin1/camera0` and `/orin1/camera1`. | The detector undistorts the corners, then calls AprilRobotics `estimate_tag_pose_orthogonal_iteration`, which gives two candidate poses; it keeps the lower-error one. The localizer then computes `H_field_robot = H_field_target · (H_robot_camera · H_camera_target)⁻¹`. **θ has −π/2 subtracted.** |
| **Static data** | `y2025/constants/*.json`, published by `constants_sender`. Contains the tag map (`y2025/vision/maps/target_map.json`, 22 tags), camera `fixed_extrinsics` (`constants/calib_files/*.json`), and `localizer_config` (tag whitelist/blacklist). | `ConstantsFetcher<Constants>`, plus `GetTargetLocations()` and `MakeCameras()` in `localizer.cc`. |
| **Auto init** | `swerve.AutonomousInit` on `/drivetrain`. | Resets the pose in WeightedAverage. **The KF ignores it.** The naive estimator also re-seeds θ from `/localizer` on start and when `user_button` or `foc_override` is set. |

The y2024 robot used different inputs: a 2 kHz IMU via **`ImuWatcher`** (`frc971/imu_reader/imu_watcher.h`) as the time base, plus encoders and voltages via **`LocalizationUtils::Encoders()` / `VoltageOrZero()`**. Encoders older than 10 ms count as stale. All of these feed `HybridEkf::UpdateEncodersAndGyro()`.

## 3. Timestamps and latency

- **Capture time.** `argus_camera` stamps each image with `getSensorTimestamp()`. `ImageCallback` (`frc971/vision/charuco_lib.cc`) converts it to the local clock using the message-bridge `monotonic_offset`, and drops images older than `kMaxImageAge` = 50 ms. The detector copies that time into `TargetMap.monotonic_timestamp_ns`, where it is called "eof".
- **In the localizer.** Capture time = `monotonic_timestamp_ns − LocalizationUtils::ClockOffset(source_node)`. The offset is 0 when the source is on the same node.
  - If there is no offset (bridge disconnected), the frame is rejected.
  - If the capture time is later than `context().monotonic_event_time`, the frame is rejected as coming from the future.
- **y2025 KF does no latency compensation.** `HandleDetectedRobotPose()` ignores `capture_time` (`(void)capture_time`) and calls `Correct(..., now)`. WeightedAverage uses the capture time only to drop detections older than `--time_threshold` (100 ms).
- **y2024 does partial compensation.** `ekf_.LastStateBeforeTime(capture_time)` gives the state at capture, and the expected measurement is computed from it. The correction itself is then applied at the current `t_`. The code comments say a full rewind was avoided to save CPU; see `kFullRewindOnEverySample = false`. The 200-sample history covers about 100 ms at 2 kHz. If no state exists that far back, the frame is rejected as `IMAGE_TOO_OLD`.
- **Odometry timing.** Per-module CTRE timestamps drive the velocity Δt. The y2024 robot reset its clock on IMU gaps longer than 10×`kNominalDt` (`clock_resets_`).

## 4. Measurement noise

- **y2025 KF:**
  - Vision R = `I₃ · (1 + distortion_factor) · d²`, where d is the robot-to-tag xy distance. **R grows with distance and distortion.** It is used directly as variance.
  - Swerve velocity R = `I₃`, fixed.
  - Q = diag(`--q_pos`, `--q_vel`), both defaulting to 1.0. The robot config passes no overrides.
  - Initial P = 1e-6·I.
- **y2025 WeightedAverage:**
  - Per-tag weight = `1 + 1/d²`. The header comment says 1/d². Weights are combined with a circular mean for θ.
  - The blend with odometry uses the fixed `--vision_weight`. An optional 8-sample moving average is available (`--do_moving_average`).
- **y2024:**
  - Base std devs are (heading 0.03, distance 0.25, skew 0.15) × 2.
  - Distance and skew are scaled by `min(1, d²)`, so noise only **shrinks** for tags under 1 m.
  - Every std dev is then multiplied by:
    - `(1 + 4·distortion)` (`--distortion_noise_scalar`)
    - `(1 + |robot speed|)`
    - ×1.5 in auto or ×5 in teleop for "deweighted" tags (the per-alliance `ignore_targets` list)
  - R = noise². P starts at the hard-coded `NominalCovariance()`.
- **Tag count is not used anywhere.** Each tag is applied as an independent measurement; there is no multi-tag solve.

## 5. Rejecting bad vision measurements

Rejections are counted per camera in `RejectionReason` (`status.fbs`), using `ArrayErrorCounter`.

| Check | y2025 (flags/defaults) | y2024 |
|---|---|---|
| Message bridge disconnected / image from the future | yes | yes |
| Detector-side checks | decision_margin < 50, corners within 25 px of the edge, image > 50 ms old | same detector family |
| Tag ID | whitelist (reef tags 6–11, 17–22), otherwise blacklist; must be in the map | must be in the map; deweight list |
| `pose_error` | > 1e-5 | > 1e-5 |
| `pose_error_ratio` (ambiguity) | > 0.3 | > 0.4 |
| Distance | > 4.5 m (`--distance_threshold`) | > 5 m |
| Implied yaw vs estimate | — | > 5° in auto, > 30° in teleop |
| Robot speed | — | > 5 m/s in auto |
| Distortion | — | > 1000 (effectively off) |
| Jump gate | WeightedAverage only: drop the update if it moves the pose > 0.5 m, once 5 s have passed since start | — |

## 6. Logging and replay (AOS, not AdvantageKit)

- Every input and output is a flatbuffer message on a named AOS channel, defined in `y2025/y2025*.json`.
- `logger_main` on the roboRIO logs **all channels**, with a 30 s rotation. `frc971/orin/localizer_logger.cc` writes a separate log on the Orin.
- **Replay** (`localizer_replay.cc`):
  1. `aos::logger::LogReader` reads the log.
  2. `RemapLoggedChannel()` moves the old localizer outputs and constants out of the way.
  3. A fresh localizer starts inside a `SimulatedEventLoopFactory` via `AlwaysStart<>`.
  4. `LoggerState` writes the replayed log.
- How this shapes the code:
  - Estimators take only an `aos::EventLoop*`.
  - They read time only from `event_loop->context().monotonic_event_time`, never wall-clock time.
  - They get inputs through `MakeWatcher` / `Fetcher`.
  - Tuning values are absl `--flags`, so you can change them in replay without rebuilding the config.
  - Debug data (per-tag implied poses, rejection reasons) is published as a `Status` message for plotting (`*_plotter.ts`, Foxglove).

## 7. Most important files

1. `y2025/localizer/localizer.cc`: the tag-to-field-pose transform chain, every y2025 rejection check, and clock-offset handling.
2. `y2025/localizer/kalman_filter_localizer.cc`: the deployed KF model (A, Q, H) and the distance- and distortion-scaled R.
3. `y2025/localizer/weighted_average_localizer.cc`: the simpler complementary-filter alternative, with the jump gate and circular mean.
4. `frc971/estimation/kf.h`: compact predict-on-correct KF with discretization, easy to port.
5. `frc971/control_loops/swerve/naive_estimator.cc`: how module encoders, steer angles and gyro become field-frame vx, vy, ω.
6. `frc971/control_loops/swerve/swerve_control_loops.cc`: gyro/IMU selection and zeroing, and where estimator status is published.
7. `frc971/orin/gpu_apriltag.cc`: tag detection, pose solve, and how `pose_error`, `pose_error_ratio` and `distortion_factor` are computed.
8. `frc971/vision/target_map.fbs`: the vision message contract, with documentation for each quality metric.
9. `y2024/localizer/localizer.cc` and `frc971/control_loops/drivetrain/hybrid_ekf.h`: the most mature design: history buffer, state-at-capture correction, and richer noise model.
10. `y2025/localizer/localizer_replay.cc`: a template for deterministic log replay of an estimator.

## Open questions

- **Which y2025 estimator actually ran in matches?** `localizer_main.cc` builds `KalmanFilterLocalizer`, but `localizer_replay.cc` builds `WeightedAverageLocalizer`. Replay also picks node `"imu"`, while the y2025 config uses `orin1` only (`--use_orin1` defaults to true). The replay setup may be stale.
- **The −π/2 in `HandleTargetPoseFbs()`.** It is presumably a camera-vs-robot frame convention, but it isn't documented. y2024 used `ZToXCamera()` instead.
- **Exposure start or end?** It is unclear whether Argus `getSensorTimestamp()` is the start of exposure or the end of frame (the code calls it "eof"), and whether it shares a clock domain with AOS `monotonic_clock`. The same question applies to the CTRE signal timestamps.
- **Rejection stats may be wrong.** `HandleTargetPoseFbs()` copies `CameraState camera = cameras_.at(...)`, so rejection counts made after the clock checks look like they never reach the published stats. Also, `total_candidate_targets` and `total_accepted_targets` are never incremented in y2025. This needs confirming by running it.
- **Heading in the KF.** θ in the KF comes only from vision plus integrated ω; there is no absolute heading input. Is the naive estimator's integrated yaw meant to be used?
- **R as variance or std dev?** In the y2025 KF, R is d² used as variance, while y2024 squares std devs. It is unclear whether y2025's scaling was tuned or is a placeholder (the defaults Q = 1 and R = I suggest it may be untuned).
