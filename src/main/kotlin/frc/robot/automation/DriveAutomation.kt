package frc.robot.automation

import frc.robot.automation.DriveAutomation.Level
import frc.robot.lib.automation.Automation
import frc.robot.lib.automation.AutomationLevel

/** How much of driving the robot does. */
object DriveAutomation :
    Automation<Level>(
        name = "Drive",
        type = Level::class,
        levels = listOf(Level.Manual, Level.HeadingLock, Level.AutoAlign),
        default = Level.HeadingLock,
    ) {
    sealed interface Level : AutomationLevel {
        /** Plain field-relative driving. */
        data object Manual : Level

        /** The robot keeps facing the target while the driver translates. */
        data object HeadingLock : Level

        /** The robot drives itself to scoring and pickup poses. */
        data object AutoAlign : Level
    }
}
