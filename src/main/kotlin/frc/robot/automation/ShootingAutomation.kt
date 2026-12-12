package frc.robot.automation

import frc.robot.automation.ShootingLevel.AutoAim
import frc.robot.automation.ShootingLevel.AutoFire
import frc.robot.automation.ShootingLevel.Manual
import frc.robot.lib.automation.Automation
import frc.robot.lib.automation.AutomationLevel
import frc.robot.lib.extensions.sec
import org.wpilib.units.measure.Time

/** How much of aiming and firing the robot does. */
sealed interface ShootingLevel : AutomationLevel {
    /** The operator picks presets. */
    data object Manual : ShootingLevel

    // TODO: Override isAvailable: only while the robot's pose is trusted.
    /** The robot aims; the driver decides when to shoot. */
    data object AutoAim : ShootingLevel

    /** The robot aims and fires as soon as the shot is ready. */
    data object AutoFire : ShootingLevel {
        // TODO: Decide when the robot may fire on its own.
        override fun isAvailable() = false

        /** How long the shot must stay ready before firing. */
        val readyDebounce: Time = 0.1.sec
    }
}

val shootingAutomation = Automation("Shooting", Manual, AutoAim, AutoFire)
