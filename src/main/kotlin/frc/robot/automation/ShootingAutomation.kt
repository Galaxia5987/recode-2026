package frc.robot.automation

import frc.robot.automation.ShootingAutomation.Level
import frc.robot.lib.automation.Automation
import frc.robot.lib.automation.AutomationLevel

/** How much of aiming and firing the robot does. */
object ShootingAutomation :
    Automation<Level>(
        name = "Shooting",
        type = Level::class,
        levels = listOf(Level.Manual, Level.AutoAim, Level.AutoFire),
        default = Level.AutoAim,
    ) {
    sealed interface Level : AutomationLevel {
        /** Turret, hood and flywheel go to presets picked by the operator. */
        data object Manual : Level

        /** Turret tracks the target, hood and flywheel follow the table. */
        data object AutoAim : Level

        /** As [AutoAim], and fires as soon as the shot is ready. */
        data object AutoFire : Level
    }
}
