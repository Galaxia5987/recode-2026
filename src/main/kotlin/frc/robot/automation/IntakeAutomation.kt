package frc.robot.automation

import frc.robot.automation.IntakeLevel.Manual
import frc.robot.automation.IntakeLevel.Tracking
import frc.robot.lib.automation.Automation
import frc.robot.lib.automation.AutomationLevel
import frc.robot.subsystems.objectDetection.ObjectDetection

/** How much of collecting game pieces the robot does. */
sealed interface IntakeLevel : AutomationLevel {
    /** The operator runs the intake. */
    data object Manual : IntakeLevel {
        override fun isAvailable() = true
    }

    /** The robot steers towards the game piece object detection tracks. */
    data object Tracking : IntakeLevel {
        override fun isAvailable() = ObjectDetection.target != null
    }
}

val intakeAutomation = Automation(Manual, Tracking)
