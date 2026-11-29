package frc.robot.lib.autopilot

import frc.robot.lib.extensions.Vector2d
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.m
import frc.robot.lib.extensions.mps_ps
import kotlin.math.sqrt
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.units.measure.Distance
import org.wpilib.units.measure.LinearAcceleration

/**
 * Obstacle avoidance for [Autopilot]. Speed towards an obstacle is capped so
 * the robot can still brake to a stop at [safetyMargin] from it; the removed
 * speed is redirected along the obstacle so the robot slides around it.
 *
 * @property robotRadius Robot center to furthest bumper corner.
 * @property releaseRadius Avoidance fades out within this distance of the
 *   target, so the robot can dock against an obstacle.
 */
class APPotentialField(
    val obstacles: List<APObstacle>,
    robotRadius: Distance,
    safetyMargin: Distance = 10.cm,
    brakingAcceleration: LinearAcceleration = 4.mps_ps,
    releaseRadius: Distance = 75.cm,
) {
    private val robotRadius = robotRadius[m]
    private val safetyMargin = safetyMargin[m]
    private val brakingAcceleration = brakingAcceleration[mps_ps]
    private val releaseRadius = releaseRadius[m]

    /**
     * Gap between the bumpers and [obstacle] in meters, negative on overlap.
     */
    fun clearance(robotPosition: Translation2d, obstacle: APObstacle) =
        obstacle.signedDistance(robotPosition) - robotRadius

    fun minClearance(robotPosition: Translation2d) = obstacles.minOf {
        clearance(robotPosition, it)
    }

    /** The velocity to add to [desiredVelocity], field relative, m/s. */
    fun repulsiveVelocity(
        robotPosition: Translation2d,
        desiredVelocity: Vector2d,
        targetPosition: Translation2d,
    ): Vector2d {
        val fade =
            (robotPosition.getDistance(targetPosition) / releaseRadius)
                .coerceAtMost(1.0)
        return obstacles
            .map { repulsiveVelocity(robotPosition, desiredVelocity, it) }
            .reduce(Vector2d::plus) * fade
    }

    private fun repulsiveVelocity(
        robotPosition: Translation2d,
        desiredVelocity: Vector2d,
        obstacle: APObstacle,
    ): Vector2d {
        val outward = obstacle.outwardNormal(robotPosition)
        val gap =
            (clearance(robotPosition, obstacle) - safetyMargin).coerceAtLeast(
                0.0
            )
        val excessInwardSpeed =
            -desiredVelocity.dot(outward) - sqrt(2 * brakingAcceleration * gap)
        if (excessInwardSpeed <= 0.0) return Vector2d.ZERO
        // Slide past the side of the center that we already pass; the surface
        // normal would flip sides every loop in front of a flat face.
        val passesLeft =
            (obstacle.center - robotPosition).cross(desiredVelocity) >= 0.0
        val tangent =
            outward.rotateBy(
                if (passesLeft) Rotation2d.CW_90DEG else Rotation2d.CCW_90DEG
            )
        return (outward + tangent) * excessInwardSpeed
    }
}
