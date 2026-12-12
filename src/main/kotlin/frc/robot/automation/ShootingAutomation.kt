package frc.robot.automation

import frc.robot.automation.ShootingLevel.AutoAim
import frc.robot.automation.ShootingLevel.Manual
import frc.robot.lib.automation.Automation
import frc.robot.lib.automation.AutomationLevel
import frc.robot.lib.extensions.sec
import org.wpilib.units.measure.Time

/** How much of aiming and firing the robot does. */
sealed interface ShootingLevel : AutomationLevel {
    /** Whether the turret tracks the target. */
    val tracksTarget: Boolean

    /** Whether the hood and flywheel follow the shooting table. */
    val usesShootingTable: Boolean

    /** The operator picks presets. */
    data object Manual : ShootingLevel {
        override val tracksTarget = false
        override val usesShootingTable = false
    }

    /** The robot aims; the driver decides when to shoot. */
    data object AutoAim : ShootingLevel {
        override val tracksTarget = true
        override val usesShootingTable = true
    }

    /** The robot aims and fires as soon as the shot is ready. */
    data object AutoFire : ShootingLevel {
        override val tracksTarget = true
        override val usesShootingTable = true

        /** How long the shot must stay ready before firing. */
        val readyDebounce: Time = 0.1.sec
    }
}

object ShootingAutomation :
    Automation<ShootingLevel>(
        "Shooting",
        default = AutoAim,
        fallback = Manual,
        order = listOf(Manual, AutoAim, ShootingLevel.AutoFire),
    )
