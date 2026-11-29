package frc.robot.lib.autopilot

import frc.robot.lib.extensions.closestPointOnSegment
import frc.robot.lib.extensions.isInsidePolygon
import frc.robot.lib.extensions.unit
import org.wpilib.math.geometry.Translation2d

/** 1 vertex is a point, 2 a segment, 3+ a polygon (may be concave). */
class APObstacle(val vertices: List<Translation2d>) {
    constructor(vararg vertices: Translation2d) : this(vertices.toList())

    val center = vertices.reduce(Translation2d::plus) / vertices.size.toDouble()

    private val edges =
        if (vertices.size < 3) listOf(vertices.first() to vertices.last())
        else vertices.zip(vertices.drop(1) + vertices.first())

    fun nearestBoundaryPoint(point: Translation2d): Translation2d =
        point.nearest(edges.map { (a, b) -> point.closestPointOnSegment(a, b) })

    fun contains(point: Translation2d) =
        vertices.size >= 3 && point.isInsidePolygon(vertices)

    /** Negative inside the obstacle. */
    fun signedDistance(point: Translation2d): Double {
        val distance = point.getDistance(nearestBoundaryPoint(point))
        return if (contains(point)) -distance else distance
    }

    fun outwardNormal(point: Translation2d): Translation2d {
        val toPoint = point - nearestBoundaryPoint(point)
        val normal = if (contains(point)) -toPoint else toPoint
        return normal.unit().takeIf { it != Translation2d.ZERO }
            ?: (point - center).unit()
    }

    fun map(transform: (Translation2d) -> Translation2d) =
        APObstacle(vertices.map(transform))
}
