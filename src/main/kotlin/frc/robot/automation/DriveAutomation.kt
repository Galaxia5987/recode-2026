package frc.robot.automation

import frc.robot.automation.DriveLevel.HeadingLock
import frc.robot.automation.DriveLevel.Manual
import frc.robot.lib.automation.Automation
import frc.robot.lib.automation.AutomationLevel
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d

/** How much of driving the robot does. */
sealed interface DriveLevel : AutomationLevel {
    /**
     * The heading to hold while the driver translates, or null to let the
     * driver rotate.
     */
    fun headingGoal(robot: Translation2d, target: Translation2d): Rotation2d?

    /** Plain field-relative driving. */
    data object Manual : DriveLevel {
        override fun headingGoal(robot: Translation2d, target: Translation2d) =
            null
    }

    /** The robot keeps facing the target. */
    data object HeadingLock : DriveLevel {
        override fun headingGoal(robot: Translation2d, target: Translation2d) =
            (target - robot).angle.orElse(null)
    }
}

object DriveAutomation :
    Automation<DriveLevel>(
        "Drive",
        default = HeadingLock,
        fallback = Manual,
        order = listOf(Manual, HeadingLock),
    )
