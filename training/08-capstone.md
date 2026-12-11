# 8. Capstone: a real change

**Goal:** ship a change to the robot's code, reviewed and merged like any other.

This one is not practice. Work on a normal branch from `main` (not your
training branch), and when it is approved it **is** merged.

## Pick one (agree on it with a mentor first)

### A. Finish the Flywheel

`subsystems/shooter/flywheel/Flywheel.kt` has its `setVelocity` command
commented out and replaced with a stub.

- Bring it back as a `supplierCommand<AngularVelocity>` using a request-backed
  property (`by mainMotor.control(VelocityVoltage(0.0))`), like
  `Spindexer` and `PreShooter`.
- It should wait for `atSetpoint`, and stop the motor when canceled.
- Add `simGains` so it works in simulation.
- Write tests: it reaches a velocity, `atSetpoint` turns true, and it is at
  zero voltage after being canceled.

### B. Make a mechanism `SysIdable`

Pick the Hood or the Turret with a mentor. Implement `SysIdable` (see the
[SysId guide](../src/main/kotlin/frc/robot/lib/sysid/README.md)) with safe
ramp rates and step voltages for that mechanism, and check that its routine
appears in the auto chooser in simulation.

### C. Add tests for an existing mechanism

There are no simulation tests for the robot's mechanisms yet. Write a test
class for the Extender, Spindexer or Hood, covering every command it has. If a
test finds a bug, open an issue for it and talk to a mentor before fixing it.

## Done when

- The PR follows every rule in the [review checklist](README.md#for-mentors-review-checklist).
- CI is green and two reviewers have approved it.
- It is merged.

Congratulations, you are now a reviewer too: review the next new member's
assignment 2.
