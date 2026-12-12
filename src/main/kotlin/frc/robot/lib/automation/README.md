# Automation Levels

An `Automation` picks how much of one part of the robot is automated. Its
levels are objects of a sealed interface that extends `AutomationLevel`.

## Declaring levels

Each level may override `isAvailable()` (available by default) and may add
members of its own.

```kotlin
/** How much of aiming and firing the robot does. */
sealed interface ShootingLevel : AutomationLevel {
    /** The operator picks presets. */
    data object Manual : ShootingLevel

    /** The robot aims; the driver decides when to shoot. */
    data object AutoAim : ShootingLevel {
        override fun isAvailable() = vision.hasTarget
    }

    /** The robot aims and fires as soon as the shot is ready. */
    data object AutoFire : ShootingLevel {
        override fun isAvailable() = AutoAim.isAvailable() && inShootingZone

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
            override fun isAvailable() = ObjectDetection.target != null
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
        if (driver.manualButton) Manual else null // null: no override
    }

val intakeAutomation = Automation("Intake", Manual, AutoDeploy, Tracking)
```

The level in use, `current`, is:

1. the level the override returns, if it returns one (reason `Forced`);
2. otherwise the most automated level that is available (reason `Available`);
3. otherwise the first level (reason `Fallback`).

Creating an automation creates every object level of its sealed interface, so
none is first created mid-match. Top-level `val`s are created on first use, so
reference each automation once at startup (e.g. in `RobotContainer`'s `init`).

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

Every scheduler loop, each automation logs `Automation/<name>/Level` and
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
    override fun isAvailable() = inShootingZone
    val readyDebounce = 0.1.sec
}
```
