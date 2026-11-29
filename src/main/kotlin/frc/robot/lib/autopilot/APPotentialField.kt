package frc.robot.lib.autopilot

import kotlin.math.sqrt
import org.wpilib.math.geometry.Translation2d

/**
 * Obstacle avoidance for Autopilot, as an artificial potential field (APF).
 *
 * Autopilot's own goal velocity already acts as the attractive field. This
 * class adds a repulsive velocity for each obstacle, which Autopilot sums with
 * the goal **before** its acceleration limiting, so the result is still smooth
 * and Autopilot stays stateless.
 *
 * Each obstacle contributes:
 * - a **radial** term that removes inward speed (towards the obstacle). Two
 *   limits apply and the stronger one wins: a braking limit, so the inward
 *   speed never exceeds `sqrt(2 * brakingAcceleration * clearance)` (the robot
 *   can always stop in time, however fast it goes), and a soft band that fades
 *   inward speed out over [influenceDistance]. Only inward speed is touched, so
 *   the robot can still drive parallel to a wall at full speed;
 * - a **tangential** term that turns the removed speed sideways, sliding the
 *   robot around the obstacle instead of stopping in front of it (the classic
 *   APF local minimum);
 * - an **escape** term that drives the robot out if it is already inside the
 *   inflated obstacle.
 *
 * Obstacles that the target itself sits close to (for example a scoring
 * position against a wall) are faded out as the robot closes in on the target,
 * so it can still dock.
 *
 * @property obstacles The obstacles, in field coordinates.
 * @property robotRadius Distance from the robot center to its furthest bumper
 *   corner, in meters. Every obstacle is inflated by this much.
 * @property influenceDistance Width of the soft band, in meters of clearance.
 * @property safetyMargin Extra gap, in meters, that the braking limit and soft
 *   band keep on top of [robotRadius] (odometry error, bumper flex).
 * @property brakingAcceleration Deceleration used for the braking limit, in
 *   m/s². Keep it below what the drivetrain can actually do.
 * @property repulsionGain 0..1, how much of the inward velocity is cancelled at
 *   contact.
 * @property tangentialGain How strongly to slide around an obstacle, as a
 *   fraction of the inward velocity.
 * @property escapeGain Outward speed per meter of penetration, in 1/s, when the
 *   robot is inside an inflated obstacle.
 * @property targetReleaseRadius Distance to the target, in meters, inside which
 *   obstacles near the target are faded out.
 */
data class APPotentialField(
    val obstacles: List<APObstacle>,
    val robotRadius: Double,
    val influenceDistance: Double = 0.4,
    val safetyMargin: Double = 0.1,
    val brakingAcceleration: Double = 4.0,
    val repulsionGain: Double = 1.0,
    val tangentialGain: Double = 1.0,
    val escapeGain: Double = 3.0,
    val targetReleaseRadius: Double = 0.75,
) {
    init {
        require(robotRadius >= 0.0) { "robotRadius must be non-negative" }
        require(influenceDistance > 0.0) {
            "influenceDistance must be positive"
        }
        require(safetyMargin >= 0.0) { "safetyMargin must be non-negative" }
        require(brakingAcceleration > 0.0) {
            "brakingAcceleration must be positive"
        }
        require(targetReleaseRadius > 0.0) {
            "targetReleaseRadius must be positive"
        }
    }

    /**
     * Clearance between the robot's bumpers and [obstacle], in meters.
     *
     * @return Positive when there is a gap, negative when the robot overlaps.
     */
    fun clearance(position: Translation2d, obstacle: APObstacle): Double =
        obstacle.signedDistance(position) - robotRadius

    /** The smallest [clearance] to any obstacle, or +infinity with none. */
    fun minClearance(position: Translation2d): Double =
        obstacles.minOfOrNull { clearance(position, it) }
            ?: Double.POSITIVE_INFINITY

    /**
     * The repulsive velocity at [position], summed over all obstacles.
     *
     * @param position The robot's position, in meters.
     * @param desired The velocity the robot wants to drive at (Autopilot's
     *   goal, already blended with driver input), field relative, in m/s.
     * @param target Where the robot is going, in meters. Used to fade out
     *   obstacles that the target is close to.
     * @return The velocity to add to [desired], field relative, in m/s.
     */
    fun repulsiveVelocity(
        position: Translation2d,
        desired: Translation2d,
        target: Translation2d,
    ): Translation2d =
        obstacles.fold(Translation2d.ZERO) { sum, obstacle ->
            sum + obstacleVelocity(position, desired, target, obstacle)
        }

    /**
     * The repulsive velocity from a single [obstacle].
     *
     * @see repulsiveVelocity for the parameters.
     */
    fun obstacleVelocity(
        position: Translation2d,
        desired: Translation2d,
        target: Translation2d,
        obstacle: APObstacle,
    ): Translation2d {
        val clearance = clearance(position, obstacle)
        val fade = targetFade(position, target, obstacle)
        if (fade <= 0.0) return Translation2d.ZERO

        val outward = obstacle.outwardNormal(position)
        val escape = outward * (escapeGain * (-clearance).coerceAtLeast(0.0))

        val inward = -outward
        val approachSpeed = dot(desired, inward)
        if (approachSpeed <= 0.0) return escape * fade // moving away: leave it

        val removed =
            removedApproachSpeed(approachSpeed, clearance - safetyMargin) * fade
        val radial = outward * removed
        val tangential =
            tangentDirection(inward, desired, obstacle.center - position) *
                (removed * tangentialGain)
        return radial + tangential + escape * fade
    }

    /**
     * How much of [approachSpeed] (m/s towards an obstacle, positive) to remove
     * at [clearance] (m). The larger of the braking limit and the soft band,
     * never more than [approachSpeed].
     */
    fun removedApproachSpeed(approachSpeed: Double, clearance: Double): Double {
        val allowed = brakingSpeedLimit(clearance, brakingAcceleration)
        val overBrakingLimit = approachSpeed - allowed
        val softBand =
            approachSpeed *
                repulsionWeight(clearance, influenceDistance) *
                repulsionGain
        return maxOf(overBrakingLimit, softBand, 0.0)
            .coerceAtMost(approachSpeed)
    }

    /**
     * 1 when the target is far, falling to 0 at the target, but only for
     * obstacles the target is within the influence band of. Other obstacles
     * always get 1.
     */
    fun targetFade(
        position: Translation2d,
        target: Translation2d,
        obstacle: APObstacle,
    ): Double {
        val targetClearance = clearance(target, obstacle)
        if (targetClearance >= influenceDistance + safetyMargin) return 1.0
        return (position.getDistance(target) / targetReleaseRadius).coerceIn(
            0.0,
            1.0,
        )
    }
}

/**
 * The fastest the robot may approach an obstacle and still stop at contact:
 * `sqrt(2 * deceleration * clearance)`, 0 at or past contact.
 *
 * @param clearance Bumper clearance, in meters.
 * @param deceleration Available deceleration, in m/s².
 * @return Speed limit towards the obstacle, in m/s.
 */
fun brakingSpeedLimit(clearance: Double, deceleration: Double): Double =
    sqrt(2.0 * deceleration * clearance.coerceAtLeast(0.0))

/**
 * How strongly an obstacle acts at a given clearance: 1 at (or past) contact, 0
 * at the edge of the influence band, smooth (quadratic) in between.
 *
 * @param clearance Bumper clearance to the obstacle, in meters.
 * @param influenceDistance Width of the influence band, in meters.
 * @return A weight in 0..1.
 */
fun repulsionWeight(clearance: Double, influenceDistance: Double): Double {
    val s =
        ((influenceDistance - clearance) / influenceDistance).coerceIn(0.0, 1.0)
    return s * s
}

/**
 * The unit direction to slide along an obstacle's surface.
 *
 * It is [inward] rotated 90°, towards the side of the obstacle that [desired]
 * already passes on, so the robot takes the shorter way around. The side is
 * judged against the obstacle's center ([toCenter]), not the surface normal: in
 * front of a flat face the normal is parallel to [desired], and using it would
 * flip sides every loop. When [desired] points straight at the center, it turns
 * left (counter-clockwise) consistently.
 *
 * @param inward Unit vector from the robot into the obstacle (surface normal).
 * @param desired The desired velocity.
 * @param toCenter Vector from the robot to the obstacle's center.
 */
fun tangentDirection(
    inward: Translation2d,
    desired: Translation2d,
    toCenter: Translation2d,
): Translation2d {
    val side = cross(toCenter, desired)
    val left = Translation2d(-inward.y, inward.x)
    return if (side >= -1e-6 * desired.norm * toCenter.norm) left else -left
}
