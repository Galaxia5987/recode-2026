# Autopilot

Copied from [Autopilot](https://github.com/therekrab/autopilot) by Nolan Barker

Licensed under the [MIT License](../../../../../../../LICENSE-Autopilot.txt)

## Additions: obstacle avoidance and driver input

`Autopilot.calculate` runs one pipeline each loop (field relative, m/s):

1. `attractiveVelocity` – the original Autopilot goal (beeline or entry-angle swirl), capped at `constraints.velocity`.
2. `blendDriverInput` – mixes in the driver's stick when an `APDriverConfig` is given. No stick = pure Autopilot, full stick = up to `authority` of the control.
3. `APPotentialField.repulsiveVelocity` – removes speed towards obstacles (never faster than `sqrt(2·a·clearance)`, so the robot can always stop) and turns it into sliding around them.
4. Clamp, then the original acceleration-limited `correct`.

| File | What |
| --- | --- |
| `APObstacle.kt` | `APVertexObstacle` (1 vertex = point, 2 = segment/wall, 3+ = polygon, concave OK), `APCircleObstacle`, geometry helpers |
| `APPotentialField.kt` | The repulsive field and its tuning (`robotRadius`, `safetyMargin`, `brakingAcceleration`, `influenceDistance`, `tangentialGain`) |
| `APDriverInput.kt` | `APDriverConfig`, `blendDriverInput`, `joystickToFieldVelocity` (handles the red-alliance flip) |
| `field/FieldObstacles.kt` | Hubs, towers and walls of both alliances, in blue-origin coordinates |

Driver input from a binding:

```kotlin
runToPose(
    target,
    driverVelocity = {
        joystickToFieldVelocity(-controller.leftY, -controller.leftX, maxSpeed, IS_RED)
    },
    driverOmega = { joystickToOmega(-controller.rightX, maxOmega) },
)
```

### Offline simulation

`src/test/kotlin/frc/robot/lib/autopilot/sim/APFSimulation.kt` runs the real Autopilot and field against a kinematic swerve model (no HAL or sim GUI) and draws every route on the field.

```
./gradlew apfSim                              # built-in scenarios
./gradlew apfSim --args="2 4 7.5 4"           # startX startY targetX targetY
./gradlew apfSim --args="2 4 7.5 4 0 90"      # + entry angle, target heading (deg)
```

The report is written to `build/apf-sim/report.html`. `./gradlew test` runs every built-in scenario as a regression test.
