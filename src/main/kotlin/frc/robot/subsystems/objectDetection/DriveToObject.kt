package frc.robot.subsystems.objectDetection

import frc.robot.drive
import frc.robot.lib.align.runToPose
import frc.robot.lib.commands.command
import frc.robot.lib.commands.unaryPlus
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.m
import frc.robot.lib.extensions.rotationToPoint
import org.littletonrobotics.junction.Logger
import org.wpilib.command3.Command
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Translation2d

// Placeholder: measure on the robot. Robot center to object center when the
// object is where the robot can pick it up.
private val STOP_DISTANCE = 45.cm

/**
 * Drives to the object closest to the robot when the command starts, and stops
 * with the front of the robot facing it.
 *
 * Until an object is seen the drive is not required, so the driver keeps
 * control.
 */
fun driveToObject(): Command =
    command {
            // The tracked target may be an old one that is no longer closest.
            ObjectDetection.clearTarget()
            waitUntil { ObjectDetection.target != null }
            +driveTo(ObjectDetection.target!!)
        }
        .named("${ObjectDetection.logPath}/DriveToObject")

private fun driveTo(detected: DetectedObject): Command {
    // The camera loses the object when it gets close, and ObjectDetection then
    // moves on to another one. Keep driving to where this one was last seen.
    var destination = detected
    return runToPose({
            ObjectDetection.target?.takeIf(destination::isSameObject)?.let {
                destination = it
            }
            stopPose(destination).also {
                Logger.recordOutput(
                    "${ObjectDetection.logPath}/DriveToObject/Goal",
                    it,
                )
            }
        })
        .named("${ObjectDetection.logPath}/DriveToObject/Drive")
}

private fun stopPose(destination: DetectedObject): Pose2d {
    val position = destination.fieldPosition.toTranslation2d()
    val heading = drive.pose.translation.rotationToPoint(position)
    return Pose2d(position - Translation2d(STOP_DISTANCE[m], heading), heading)
}
