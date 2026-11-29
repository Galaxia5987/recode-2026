package frc.robot.lib.autopilot

import choreo.trajectory.SwerveSample
import frc.robot.LOOP_TIME
import frc.robot.lib.extensions.Vector2d
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.mps
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.kinematics.ChassisVelocities

/** A trajectory sample at [pose] moving at [fieldVelocity] (m/s). */
fun swerveSample(pose: Pose2d, fieldVelocity: Vector2d, time: Double = 0.0) =
    SwerveSample(
        time,
        pose.x,
        pose.y,
        pose.rotation.radians,
        fieldVelocity.x,
        fieldVelocity.y,
        0.0,
        0.0,
        0.0,
        0.0,
        DoubleArray(4),
        DoubleArray(4),
    )

/**
 * Advances [sample] one loop along Autopilot's path to [target], so Autopilot
 * acts as a trajectory generator for
 * [frc.robot.subsystems.drive.Drive.followTrajectory]. The reference evolves
 * from its own state, not the robot's, so the drive's PIDs correct real
 * tracking error instead of stacking on Autopilot's feedback.
 */
fun Autopilot.nextSample(sample: SwerveSample, target: APTarget): SwerveSample {
    val pose = sample.pose
    val speeds =
        ChassisVelocities(sample.vx, sample.vy, 0.0)
            .toRobotRelative(pose.rotation)
    val result = calculate(pose, speeds, target)
    val velocity = Vector2d(result.vx[mps], result.vy[mps])
    return swerveSample(
        Pose2d(pose.translation + velocity * LOOP_TIME, result.targetAngle),
        velocity,
        sample.t + LOOP_TIME,
    )
}
