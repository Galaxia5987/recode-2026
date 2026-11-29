package frc.robot.lib.autopilot

import frc.robot.lib.FlippingUtil
import frc.robot.lib.extensions.Vector2d
import frc.robot.lib.extensions.closestPointOnSegment
import frc.robot.lib.extensions.corners
import frc.robot.lib.extensions.cyclicPairs
import frc.robot.lib.extensions.flip
import frc.robot.lib.extensions.isInsidePolygon
import frc.robot.lib.extensions.unit
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.shape.Rectangle2d

/** 1 vertex is a point, 2 a segment, 3+ a polygon (may be concave). */
class APObstacle(val vertices: List<Translation2d>) {
    constructor(vararg vertices: Translation2d) : this(vertices.toList())

    constructor(rectangle: Rectangle2d) : this(rectangle.corners())

    val center = vertices.reduce(Translation2d::plus) / vertices.size.toDouble()

    private val segments =
        // A point is a zero-length segment; a segment has no closing side.
        if (vertices.size < 3) listOf(vertices.first() to vertices.last())
        else vertices.cyclicPairs()

    fun nearestBoundaryPoint(point: Translation2d): Translation2d =
        point.nearest(
            segments.map { (a, b) -> point.closestPointOnSegment(a, b) }
        )

    fun contains(point: Translation2d) =
        vertices.size >= 3 && point.isInsidePolygon(vertices)

    /** Negative inside the obstacle. */
    fun signedDistance(point: Translation2d): Double {
        val distance = point.getDistance(nearestBoundaryPoint(point))
        return if (contains(point)) -distance else distance
    }

    fun outwardNormal(point: Translation2d): Vector2d {
        val unsignedNormal = point - nearestBoundaryPoint(point)
        val normal = if (contains(point)) -unsignedNormal else unsignedNormal
        return normal.unit().takeIf { it != Vector2d.ZERO }
            ?: (point - center).unit()
    }

    fun transform(transform: (Translation2d) -> Translation2d) =
        APObstacle(vertices.map(transform))
}

/** Each obstacle plus its copy on the other alliance's side. */
fun List<APObstacle>.withFlipped(): List<APObstacle> = flatMap {
    listOf(it, it.transform(Translation2d::flip))
}

/** The field perimeter as four wall segments. */
val FIELD_WALLS: List<APObstacle> =
    Rectangle2d(
            Pose2d(
                FlippingUtil.fieldSizeX / 2,
                FlippingUtil.fieldSizeY / 2,
                Rotation2d.ZERO,
            ),
            FlippingUtil.fieldSizeX,
            FlippingUtil.fieldSizeY,
        )
        .corners()
        .cyclicPairs()
        .map { (a, b) -> APObstacle(a, b) }
