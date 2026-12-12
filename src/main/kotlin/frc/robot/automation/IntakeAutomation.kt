package frc.robot.automation

import frc.robot.automation.IntakeAutomation.Level
import frc.robot.lib.automation.Automation
import frc.robot.lib.automation.AutomationLevel

/** How much of collecting game pieces the robot does. */
object IntakeAutomation :
    Automation<Level>(
        name = "Intake",
        type = Level::class,
        levels =
            listOf(
                Level.Manual,
                Level.AutoIndex,
                Level.AutoDeploy,
                Level.Tracking,
            ),
        default = Level.AutoDeploy,
    ) {
    sealed interface Level : AutomationLevel {
        /** The operator runs the intake and the spindexer. */
        data object Manual : Level

        /** The spindexer indexes on its own. */
        data object AutoIndex : Level

        /** The intake also extends and runs when a game piece is close. */
        data object AutoDeploy : Level

        /** The robot also steers towards game pieces it sees. */
        data object Tracking : Level
    }
}
