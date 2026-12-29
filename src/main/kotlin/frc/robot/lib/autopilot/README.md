# Autopilot

Copied from [Autopilot](https://github.com/therekrab/autopilot) by Nolan Barker

Licensed under the [MIT License](../../../../../../../LICENSE-Autopilot.txt)

## Additions

- `APObstacle`: obstacle from vertices (1 = point, 2 = segment, 3+ = polygon).
- `APPotentialField`: caps speed towards obstacles to what can still brake, and slides along them. Pass it to `Autopilot`.
- `Autopilot.calculate(..., driverVelocity)`: driver input, blended by its share of `constraints.velocity`.
- `field/FieldObstacles.kt`: hubs, towers and walls.
- `./gradlew apfSim [--args="startX startY targetX targetY [entryDeg]"]` simulates routes offline and writes `build/apf-sim/report.html`. Positions are measured from the field center, +x toward blue.
