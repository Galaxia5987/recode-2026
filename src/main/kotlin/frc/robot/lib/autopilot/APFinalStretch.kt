package frc.robot.lib.autopilot

import frc.robot.LOOP_TIME
import frc.robot.lib.extensions.Vector2d
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.m
import frc.robot.lib.extensions.mps
import org.wpilib.math.controller.PIDController
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.kinematics.ChassisVelocities
import org.wpilib.units.measure.Distance

/**
 * On-point alignment within [radius] of the target. A reference point follows
 * Autopilot's path from its own state, and the PIDs pull the robot onto it.
 * Using the reference rather than the robot keeps the PIDs from stacking on
 * Autopilot's own feedback.
 *
 * Starting further out overshoots: Autopilot snaps its direction towards the
 * target, which the reference follows but the robot can't.
 */
class APFinalStretch(
    private val autopilot: Autopilot,
    radius: Distance,
    private val xController: PIDController,
    private val yController: PIDController,
) {
    private val radius = radius[m]
    private var position: Translation2d? = null
    private var velocity = Vector2d.ZERO

    fun reset() {
        position = null
        xController.reset()
        yController.reset()
    }

    /**
     * @param robotVelocity Field relative, m/s.
     * @param autopilotVelocity Used until the robot enters [radius].
     * @return Field relative velocity to drive at, m/s.
     */
    fun calculate(
        robotPosition: Translation2d,
        robotVelocity: Vector2d,
        target: APTarget,
        autopilotVelocity: Vector2d,
    ): Vector2d {
        val start =
            position
                ?: run {
                    val distance =
                        robotPosition.getDistance(target.reference.translation)
                    if (distance >= radius) return autopilotVelocity
                    velocity = robotVelocity
                    robotPosition
                }

        // A zero heading makes robot relative speeds field relative.
        val result =
            autopilot.calculate(
                Pose2d(start, Rotation2d.ZERO),
                ChassisVelocities(velocity.x, velocity.y, 0.0),
                target,
            )
        velocity = Vector2d(result.vx[mps], result.vy[mps])
        val reference = start + velocity * LOOP_TIME
        position = reference
        return velocity +
            Vector2d(
                xController.calculate(robotPosition.x, reference.x),
                yController.calculate(robotPosition.y, reference.y),
            )
    }
}
