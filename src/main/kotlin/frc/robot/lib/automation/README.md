# Automation Levels

An `Automation` picks how much of one part of the robot is automated. Its
levels are objects of a sealed interface that extends `AutomationLevel`.

## Declaring levels

Each level may override `available` (always available by default) and may add
members of its own. `available` is a command3 `Trigger`: the scheduler reads it
once per loop, and debouncing, edges and other shaping are done with the usual
`Trigger` decorators, not in the automation. Assign it once with
`override val available = ...`; a trigger created in a getter is never polled
and reads false.

```kotlin
/** How much of aiming and firing the robot does. */
sealed interface ShootingLevel : AutomationLevel {
    /** The operator picks presets. */
    data object Manual : ShootingLevel

    /** The robot aims; the driver decides when to shoot. */
    data object AutoAim : ShootingLevel {
        // Must see the target for 0.2 s before aiming, and lose it for 0.5 s before giving up.
        override val available =
            Trigger { vision.hasTarget }
                .debounce(0.2.sec, Debouncer.DebounceType.RISING)
                .debounce(0.5.sec, Debouncer.DebounceType.FALLING)
    }

    /** The robot aims and fires as soon as the shot is ready. */
    data object AutoFire : ShootingLevel {
        override val available = AutoAim.available.and(inShootingZone)

        /** How long the shot must stay ready before firing. Only this level has it. */
        val readyDebounce: Time = 0.1.sec
    }
}
```

Levels can be grouped with a nested sealed interface that shares members:

```kotlin
/** How much of collecting game pieces the robot does. */
sealed interface IntakeLevel : AutomationLevel {
    /** The operator runs the intake. */
    data object Manual : IntakeLevel

    /** The intake deploys on its own when a game piece is close. */
    sealed interface Automatic : IntakeLevel {
        val deployDistance: Distance

        data object AutoDeploy : Automatic {
            override val deployDistance = 0.75.m
        }

        /** Also steers towards the game piece object detection tracks. */
        data object Tracking : Automatic {
            override val deployDistance = 1.5.m
            override val available = Trigger { ObjectDetection.target != null }
        }
    }
}
```

## Creating an automation

List the levels from least to most automated. The optional trailing lambda is
an override: it returns a level to use whatever is available, or `null` to pick
by availability.

```kotlin
val shootingAutomation =
    Automation("Shooting", Manual, AutoAim, AutoFire) {
        if (driverController.cross().asBoolean) Manual else null // null: no override
    }

val intakeAutomation = Automation("Intake", Manual, AutoDeploy, Tracking)
```

The level in use, `current`, is:

1. the level the override returns, if it returns one (reason `Forced`);
2. otherwise the most automated level that is available (reason `Available`);
3. otherwise the first level (reason `Fallback`).

The level is picked once per loop, so everything that reads it in a loop sees
the same level.

Creating an automation checks its levels and fails at once if:

- a level of the sealed interface isn't listed;
- a level isn't an `object` (or a sealed group of objects);
- the levels' type isn't sealed. Kotlin infers the type from the levels, so an
  automation with a single level, or levels whose only common type isn't the
  sealed interface, names it: `Automation<ShootingLevel>("Shooting", Manual)`.

It also creates every level, so none is first created mid-match. Top-level
`val`s are created on first use, so reference each automation once at startup
(e.g. in `RobotContainer`'s `init`).

## Using an automation

```kotlin
if (shootingAutomation.atLeast(AutoAim)) turret.track()

when (val level = shootingAutomation.current) {
    Manual -> useHoodPreset()
    AutoAim -> aimFromTable()
    AutoFire -> fireAfter(level.readyDebounce)
}

when (val level = intakeAutomation.current) {
    IntakeLevel.Manual -> {}
    is IntakeLevel.Automatic -> deployWithin(level.deployDistance)
}

val (level, reason) = shootingAutomation.selection
```

A `when` over the sealed interface must cover every level, like an enum.

## Logging

Each automation registers with `LoggedOutputManager`, which logs every
registered output from one shared loop: `Automation/<name>/Level` and
`Automation/<name>/Reason` (`Forced`, `Available` or `Fallback`).

## Levels in their own files

A sealed interface's subtypes don't have to be nested: they can be top-level,
in any file of the same package and module. Give each automation its own
package so names like `Manual` don't clash.

```kotlin
// frc/robot/automation/shooting/ShootingLevel.kt
package frc.robot.automation.shooting

sealed interface ShootingLevel : AutomationLevel
```

```kotlin
// frc/robot/automation/shooting/AutoFire.kt
package frc.robot.automation.shooting

data object AutoFire : ShootingLevel {
    override val available = Trigger { inShootingZone }
    val readyDebounce = 0.1.sec
}
```
