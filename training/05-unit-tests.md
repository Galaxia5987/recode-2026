# 5. Simulation tests

**Goal:** prove your Wrist works without opening the simulator.

Read the [Unit Testing guide](../src/main/kotlin/frc/robot/lib/unit_test/ExtenderTesting.md).

## Tasks

In `src/test/kotlin/frc/robot/training/<yourname>/WristTests.kt`, write a
`class WristTests : Tests()` with these tests:

1. `` `wrist reaches the intake position` ``: run `Wrist.intake()` and assert the
   motor position is within `TOLERANCE` of 100°.
2. `` `atSetpoint becomes true` ``: use `runUntil` with a timeout and assert it
   returned `true`.
3. `` `setAngle clamps above the upper limit` ``: ask for 200°, assert the
   wrist ends at 110°.
4. `` `wrist reaches the position in under one second` ``.
5. One test of your own that you think could catch a real bug.

Run them with `./gradlew test`. Then break your Wrist on purpose (flip the
sign of `kP`, remove the clamp) and check that a test fails. Put it back.

## Done when

- All tests pass locally and in CI.
- You can tell a mentor which test caught which bug you introduced.

## Questions

- Why does each test class extend `Tests`? What goes wrong without it?
- When does a mechanism need to implement `SimulationResettable`?
- A test passes with `runFor(10.sec)` but fails with `runFor(0.5.sec)`.
  Is that a bug in the test or in the wrist?
