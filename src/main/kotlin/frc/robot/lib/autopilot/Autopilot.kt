// Copied from [Autopilot](https://github.com/therekrab/autopilot) by Nolan
// Barker
// Licensed under the MIT License

package frc.robot.lib.autopilot

import frc.robot.LOOP_TIME
import frc.robot.lib.extensions.Vector2d
import frc.robot.lib.extensions.clampNorm
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.getAngleOrDefault
import frc.robot.lib.extensions.m
import frc.robot.lib.extensions.mps
import frc.robot.lib.extensions.rad
import frc.robot.lib.toTranslation2d
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.ln
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.kinematics.ChassisVelocities
import org.wpilib.units.measure.LinearVelocity

/**
 * Autopilot tries to drive a robot to a goal in 2-D space.
 *
 * Autopilot is a stateless algorithm; as such, it does not "think ahead" and
 * cannot avoid obstacles. Any math that Autopilot needs is already worked out
 * such that only a small amount of computation is necessary on the fly.
 * Autopilot is designed to be used in a drivetrain's control loop, where the
 * current state of the robot is passed in, and the next velocity is returned.
 *
 * @param profile The profile that the autopilot will use for all actions.
 * @param field Obstacles to avoid, if any.
 */
class Autopilot(
    private val profile: APProfile,
    private val field: APPotentialField? = null,
) {
    /**
     * Returns the next field relative velocity for the trajectory.
     *
     * @param current The robot's current position.
     * @param robotRelativeSpeeds The robot's current **robot relative**
     *   [ChassisVelocities].
     * @param target The target the robot should drive towards.
     * @param driverVelocity Driver input, field relative (blue origin), m/s.
     * @return an [APResult] containing the next velocity and target angle
     */
    fun calculate(
        current: Pose2d,
        robotRelativeSpeeds: ChassisVelocities,
        target: APTarget,
        driverVelocity: Vector2d = Vector2d.ZERO,
    ): APResult {
        val offset =
            (target.reference.translation - current.translation).toTargetFrame(
                target
            )

        // Arrived: stop, even under driver input; the command ends and normal
        // driving resumes.
        if (offset == Translation2d.ZERO) {
            return APResult(0.mps, 0.mps, target.reference.rotation)
        }

        val fieldRelativeSpeeds =
            robotRelativeSpeeds.toTranslation2d().rotateBy(current.rotation)

        val disp = offset.norm
        val goal =
            if (target.entryAngle == null || disp < profile.beelineRadius[m])
                calculateBeelineVelocity(offset, target)
            else calculateSwirlyVelocity(offset, target)
        val maxVelocity = profile.constraints.velocity
        val attractive = goal.fromTargetFrame(target).clampNorm(maxVelocity)
        // Linear blend weighted by stick strength: no stick is pure Autopilot,
        // asking for max velocity hands the driver full control.
        val normMult = attractive.norm * driverVelocity.norm
        // |cos| of the angle between stick and Autopilot; 1 when either is
        // zero so the blend never divides by zero (NaN).
        val alignment =
            if (normMult < 1e-9) 1.0
            else abs(attractive.dot(driverVelocity) / normMult)
        val driverWeight = (driverVelocity.norm / maxVelocity) * alignment
        val blended =
            attractive.interpolate(
                driverVelocity,
                driverWeight.coerceAtMost(1.0),
            )
        // Avoidance acts on the blended velocity, so the driver can't push into
        // an obstacle either.
        val repulsive =
            field?.repulsiveVelocity(
                current.translation,
                blended,
                target.reference.translation,
            ) ?: Vector2d.ZERO
        // Sliding around an obstacle must not speed the robot up.
        val desired =
            (blended + repulsive).clampNorm(
                maxOf(attractive.norm, blended.norm)
            )
        val velocity = limitAcceleration(fieldRelativeSpeeds, desired)
        val rotation = getRotationTarget(current.rotation, target, disp)
        return APResult(velocity.x.mps, velocity.y.mps, rotation, repulsive)
    }

    /** Positive x along the target's entry angle, if it has one. */
    private fun Translation2d.toTargetFrame(target: APTarget) =
        rotateBy(-(target.entryAngle ?: Rotation2d.ZERO))

    private fun Translation2d.fromTargetFrame(target: APTarget) =
        rotateBy(target.entryAngle ?: Rotation2d.ZERO)

    /** Straight at the target, as fast as it can still stop. */
    private fun calculateBeelineVelocity(
        offset: Translation2d,
        target: APTarget,
    ) =
        offset / offset.norm *
            (profile.constraints.calculateMaxVelocity(offset.norm) +
                target.velocity)

    /**
     * Moves [current] towards [goal] within the profile's acceleration limit.
     * Only speed along [goal]'s direction is kept, so the direction itself
     * changes immediately.
     */
    private fun limitAcceleration(current: Vector2d, goal: Vector2d): Vector2d {
        val direction = goal.angle.orElseGet { current.getAngleOrDefault() }
        val goalSpeed = goal.norm.coerceAtMost(profile.constraints.velocity)
        val currentSpeed = current.rotateBy(-direction).x
        val speed =
            minOf(
                goalSpeed,
                push(currentSpeed, goalSpeed, profile.constraints.acceleration),
            )
        return Vector2d(speed, direction)
    }

    /**
     * Using the provided acceleration, "pushes" the start point towards the end
     * point.
     *
     * This is used for ensuring that changes in velocity are within the
     * acceleration threshold.
     */
    private fun push(start: Double, end: Double, accel: Double): Double {
        val maxChange = accel * LOOP_TIME
        return when {
            abs(start - end) < maxChange -> end
            start > end -> start - maxChange
            else -> start + maxChange
        }
    }

    /**
     * Uses the swirly method to calculate the correct velocities for the robot,
     * respecting entry angles.
     *
     * @param offset The offset from the robot to the target, in the target's
     *   coordinate frame
     * @param target The target that Autopilot is trying to reach
     */
    private fun calculateSwirlyVelocity(
        offset: Translation2d,
        target: APTarget,
    ): Translation2d {
        val disp = offset.norm
        val theta = offset.getAngleOrDefault()
        val rads = theta.radians
        val dist = calculateSwirlyLength(rads, disp)
        val vx = theta.cos - rads * theta.sin
        val vy = rads * theta.cos + theta.sin
        return Translation2d(vx, vy) / hypot(vx, vy) * // normalize
            (profile.constraints.calculateMaxVelocity(dist) + target.velocity)
        // and scale to new length
    }

    /**
     * Using a precomputed integral, returns the length of the path that the
     * swirly method generates.
     *
     * More specifically, this calculates the arc length of the polar curve
     * r=theta from the given angle to zero, then scales it to match the current
     * state.
     *
     * @param theta The angle of the offset from the robot to the target, in
     *   radians
     * @param radius The normalized offset from the robot to the target, in
     *   meters
     */
    private fun calculateSwirlyLength(theta: Double, radius: Double): Double {
        if (theta == 0.0) return radius
        val absTheta = abs(theta)
        val hypot = hypot(absTheta, 1.0)
        val u1 = radius * hypot
        val u2 = radius * ln(absTheta + hypot) / absTheta
        return 0.5 * (u1 + u2)
    }

    /**
     * Returns the target's rotation if the robot is within a specified rotation
     * radius; otherwise, returns the current rotation of the robot.
     *
     * @param current The current rotation of the robot.
     * @param target The [APTarget] that Autopilot is trying to reach.
     * @param dist The distance from the robot to the target.
     */
    private fun getRotationTarget(
        current: Rotation2d,
        target: APTarget,
        dist: Double,
    ): Rotation2d {
        val radius = target.rotationRadius?.get(m)
        return if (radius == null || radius > dist) target.reference.rotation
        else current
    }

    /**
     * Returns whether the given pose is within the tolerance of the [APTarget].
     *
     * @param current The current pose of the robot.
     * @param target The [APTarget] to check against.
     * @return true if Autopilot has reached the target.
     */
    fun atTarget(current: Pose2d, target: APTarget): Boolean {
        val goal = target.reference
        val okXY =
            hypot(current.x - goal.x, current.y - goal.y) <= profile.errorXY[m]
        val okTheta =
            abs((current.rotation - goal.rotation).radians) <=
                profile.errorTheta[rad]
        return okXY && okTheta
    }

    /** The computed motion from a call to [Autopilot.calculate]. */
    data class APResult(
        val vx: LinearVelocity,
        val vy: LinearVelocity,
        val targetAngle: Rotation2d,
        val repulsive: Vector2d = Vector2d.ZERO,
    )
}
