package frc.robot.automation

import frc.robot.automation.IntakeLevel.Automatic.AutoDeploy
import frc.robot.automation.IntakeLevel.Manual
import frc.robot.lib.automation.Automation
import frc.robot.lib.automation.AutomationLevel
import frc.robot.lib.extensions.m
import org.wpilib.units.measure.Distance

/** How much of collecting game pieces the robot does. */
sealed interface IntakeLevel : AutomationLevel {
    /** Whether the spindexer indexes on its own. */
    val autoIndex: Boolean

    /** The operator runs the intake and the spindexer. */
    data object Manual : IntakeLevel {
        override val autoIndex = false
    }

    /** The intake deploys on its own when a game piece is close. */
    sealed interface Automatic : IntakeLevel {
        override val autoIndex: Boolean
            get() = true

        /** How close a seen game piece must be to deploy the intake. */
        val deployDistance: Distance

        data object AutoDeploy : Automatic {
            override val deployDistance: Distance = 0.75.m
        }

        /** Also steers the robot towards the closest game piece. */
        data object Tracking : Automatic {
            override val deployDistance: Distance = 1.5.m

            /** Only game pieces closer than this are tracked. */
            val maxTrackingDistance: Distance = 4.m
        }
    }
}

object IntakeAutomation :
    Automation<IntakeLevel>(
        "Intake",
        default = AutoDeploy,
        fallback = Manual,
        order = listOf(Manual, AutoDeploy, IntakeLevel.Automatic.Tracking),
    )
