# 4. Closed-loop position: Wrist

**Goal:** write a mechanism that goes to an angle and knows when it got there.

A *Wrist* rotates between 0° (stowed) and 110° (fully out). Past those it hits
a hard stop and breaks.

## Tasks

In `frc/robot/training/<yourname>/wrist/`:

1. Constants:
   - `PORT = 51`, `GEAR_RATIO = 40.0`, `TOLERANCE = 1.deg`
   - `SIM_GAINS` (start with `Gains(kP = 1.0)`) and real `GAINS` in `Slot0`
   - current limits
   - **soft limits** at 0° and 110° (`SoftwareLimitSwitch` in the config)
   - a `@CommandEnum enum class WristPosition(val angle: Angle)` with
     `STOWED(0.deg)`, `INTAKE(100.deg)` and `SCORE(45.deg)`
2. `Wrist.kt`:
   - `private var setpoint: Angle by motor.control(PositionVoltage(0.deg))`
   - `val atSetpoint by output { ... }` using `isNear` and `TOLERANCE`
   - `private val setpointError by output { ... }`
   - `setTarget` sets the setpoint and **waits** for `atSetpoint`
   - `val setAngle = supplierCommand<Angle> { ... }` like `Hood.setPosition`,
     that clamps the angle between the limits
3. Bind two buttons to `intake()` and `stowed()` and watch the position,
   setpoint and error in AdvantageScope.
4. Tune `SIM_GAINS` so the wrist reaches each position in under 1 s without
   overshooting by more than 2°. Write down what you tried.

## Done when

- The wrist reaches every enum position in simulation and `atSetpoint`
  turns true.
- `setAngle(200.deg)` stops at 110°.
- A mentor has seen your tuning notes.

## Questions

- Why should `setTarget` wait for `atSetpoint` instead of finishing at once?
  (See "Execution Blocking" in the review rules.)
- What do `kP`, `kD`, `kS`, `kV` and `kG` each do? Which one would an arm
  fighting gravity need?
- Why do we use `gearRatio` in `Motor(...)` instead of dividing by it ourselves?
