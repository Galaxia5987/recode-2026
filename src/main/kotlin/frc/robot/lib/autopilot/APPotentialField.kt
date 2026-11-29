package frc.robot.lib.autopilot

import kotlin.math.sqrt
import org.wpilib.math.geometry.Translation2d

/**
 * Obstacle avoidance for [Autopilot]. Speed towards an obstacle is capped so
 * the robot can still brake to a stop at [safetyMargin] from it; the removed
 * speed is redirected along the obstacle so the robot slides around it.
 *
 * @property robotRadius Robot center to furthest bumper corner, meters.
 * @property releaseRadius Obstacles near the target fade out within this
 *   distance of the target, so the robot can dock against them.
 */
data class APPotentialField(
    val obstacles: List<APObstacle>,
    val robotRadius: Double,
    val safetyMargin: Double = 0.1,
    val brakingAcceleration: Double = 4.0,
    val releaseRadius: Double = 0.75,
) {
    fun clearance(position: Translation2d, obstacle: APObstacle) =
        obstacle.signedDistance(position) - robotRadius

    fun minClearance(position: Translation2d) = obstacles.minOf {
        clearance(position, it)
    }

    fun repulsiveVelocity(
        position: Translation2d,
        desired: Translation2d,
        target: Translation2d,
    ): Translation2d =
        obstacles
            .map { repulsiveVelocity(position, desired, target, it) }
            .reduce(Translation2d::plus)

    private fun repulsiveVelocity(
        position: Translation2d,
        desired: Translation2d,
        target: Translation2d,
        obstacle: APObstacle,
    ): Translation2d {
        val clearance = clearance(position, obstacle) - safetyMargin
        val outward = obstacle.outwardNormal(position)
        val escape = outward * (ESCAPE_GAIN * (-clearance).coerceAtLeast(0.0))
        val brakingLimit =
            sqrt(2 * brakingAcceleration * clearance.coerceAtLeast(0.0))
        val excess = -desired.dot(outward) - brakingLimit
        val push =
            if (excess <= 0.0) Translation2d.ZERO
            else
                (outward +
                    slideDirection(
                        outward,
                        desired,
                        obstacle.center - position,
                    )) * excess
        return (push + escape) * releaseFade(position, target, obstacle)
    }

    private fun releaseFade(
        position: Translation2d,
        target: Translation2d,
        obstacle: APObstacle,
    ) =
        if (clearance(target, obstacle) > releaseRadius) 1.0
        else (position.getDistance(target) / releaseRadius).coerceAtMost(1.0)

    private companion object {
        /** Outward speed per meter inside the margin, 1/s. */
        const val ESCAPE_GAIN = 3.0
    }
}

/**
 * Tangent to the obstacle, on the side of its center that [desired] already
 * passes. The center is used rather than [outward] because in front of a flat
 * face the normal is parallel to [desired] and the side would flip every loop.
 */
fun slideDirection(
    outward: Translation2d,
    desired: Translation2d,
    toCenter: Translation2d,
): Translation2d {
    val left = Translation2d(outward.y, -outward.x)
    return if (toCenter.cross(desired) >= 0.0) left else -left
}
