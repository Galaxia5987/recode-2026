package frc.robot.lib.autopilot

import kotlin.math.abs
import kotlin.math.hypot
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.shape.Rectangle2d

/**
 * A static obstacle that the potential field ([APPotentialField]) pushes the
 * robot away from.
 *
 * Obstacles are described in field coordinates (blue origin), in meters. The
 * robot's own size is **not** part of the obstacle: the field inflates every
 * obstacle by [APPotentialField.robotRadius].
 */
sealed interface APObstacle {
    /**
     * Returns the point on the obstacle's boundary that is closest to [point].
     *
     * @param point A field position, in meters.
     * @return The closest boundary point, in meters.
     */
    fun nearestBoundaryPoint(point: Translation2d): Translation2d

    /**
     * Returns whether [point] lies strictly inside the obstacle. Obstacles
     * without an area (a single vertex or a segment) never contain a point.
     */
    fun contains(point: Translation2d): Boolean

    /** A representative interior point, used when a direction is undefined. */
    val center: Translation2d

    /**
     * Signed distance from [point] to the obstacle's boundary, in meters.
     *
     * @return Positive outside the obstacle, negative inside it, zero on the
     *   boundary.
     */
    fun signedDistance(point: Translation2d): Double {
        val distance = point.getDistance(nearestBoundaryPoint(point))
        return if (contains(point)) -distance else distance
    }

    /**
     * Unit vector pointing from the obstacle out towards [point], i.e. the
     * direction the robot should move to gain clearance.
     *
     * Falls back to the direction from [center] when [point] is exactly on the
     * boundary, and to +X when [point] is exactly on [center].
     */
    fun outwardNormal(point: Translation2d): Translation2d {
        val boundary = nearestBoundaryPoint(point)
        val raw = if (contains(point)) boundary - point else point - boundary
        return raw.normalizedOr { (point - center).normalizedOr { X_AXIS } }
    }
}

/**
 * A circular obstacle.
 *
 * @property center The circle's center, in meters.
 * @property radius The circle's radius, in meters.
 */
data class APCircleObstacle(
    override val center: Translation2d,
    val radius: Double,
) : APObstacle {
    init {
        require(radius >= 0.0) { "radius must be non-negative, was $radius" }
    }

    override fun nearestBoundaryPoint(point: Translation2d): Translation2d =
        center + (point - center).normalizedOr { X_AXIS } * radius

    override fun contains(point: Translation2d): Boolean =
        point.getDistance(center) < radius
}

/**
 * An obstacle described by its vertices.
 *
 * - 1 vertex: a point obstacle (a post, a pole, a corner).
 * - 2 vertices: a line segment (a wall, a rail, a divider).
 * - 3 or more vertices: a closed polygon. The vertices go in order around the
 *   polygon (either direction), and the polygon may be concave, but it must not
 *   cross itself.
 *
 * @property vertices The obstacle's vertices, in meters.
 */
data class APVertexObstacle(val vertices: List<Translation2d>) : APObstacle {
    init {
        require(vertices.isNotEmpty()) { "An obstacle needs at least 1 vertex" }
    }

    constructor(vararg vertices: Translation2d) : this(vertices.toList())

    /** Edges as (start, end) pairs; closed only for polygons. */
    val edges: List<Pair<Translation2d, Translation2d>> =
        when (vertices.size) {
            1 -> listOf(vertices[0] to vertices[0])
            2 -> listOf(vertices[0] to vertices[1])
            else ->
                vertices.indices.map {
                    vertices[it] to vertices[(it + 1) % vertices.size]
                }
        }

    override val center: Translation2d =
        vertices.reduce { acc, v -> acc + v } / vertices.size.toDouble()

    override fun nearestBoundaryPoint(point: Translation2d): Translation2d =
        edges
            .map { (a, b) -> closestPointOnSegment(point, a, b) }
            .minBy { it.getDistance(point) }

    override fun contains(point: Translation2d): Boolean =
        vertices.size >= 3 && pointInPolygon(point, vertices)

    /** Returns a copy with every vertex passed through [transform]. */
    fun map(transform: (Translation2d) -> Translation2d) =
        APVertexObstacle(vertices.map(transform))

    companion object {
        /** A polygon obstacle with the four corners of [rectangle]. */
        fun rectangle(rectangle: Rectangle2d): APVertexObstacle {
            val halfX = rectangle.xWidth / 2.0
            val halfY = rectangle.yWidth / 2.0
            val corners =
                listOf(
                    Translation2d(halfX, halfY),
                    Translation2d(-halfX, halfY),
                    Translation2d(-halfX, -halfY),
                    Translation2d(halfX, -halfY),
                )
            return APVertexObstacle(
                corners.map {
                    it.rotateBy(rectangle.center.rotation) +
                        rectangle.center.translation
                }
            )
        }

        /** An axis-aligned rectangle obstacle given its center and size. */
        fun box(
            center: Translation2d,
            xWidth: Double,
            yWidth: Double,
        ): APVertexObstacle {
            val hx = xWidth / 2.0
            val hy = yWidth / 2.0
            return APVertexObstacle(
                Translation2d(center.x + hx, center.y + hy),
                Translation2d(center.x - hx, center.y + hy),
                Translation2d(center.x - hx, center.y - hy),
                Translation2d(center.x + hx, center.y - hy),
            )
        }
    }
}

// ---------------------------------------------------------------------------
// Pure geometry helpers
// ---------------------------------------------------------------------------

private val X_AXIS = Translation2d(1.0, 0.0)
private const val EPSILON = 1e-9

/**
 * Returns the point on segment [a]-[b] that is closest to [point]. A
 * zero-length segment returns [a].
 */
fun closestPointOnSegment(
    point: Translation2d,
    a: Translation2d,
    b: Translation2d,
): Translation2d {
    val ab = b - a
    val lengthSquared = ab.x * ab.x + ab.y * ab.y
    if (lengthSquared < EPSILON) return a
    val t =
        (((point - a).x * ab.x + (point - a).y * ab.y) / lengthSquared)
            .coerceIn(0.0, 1.0)
    return a + ab * t
}

/** Even-odd ray-casting test: whether [point] is inside [polygon]. */
fun pointInPolygon(
    point: Translation2d,
    polygon: List<Translation2d>,
): Boolean {
    var inside = false
    var j = polygon.lastIndex
    for (i in polygon.indices) {
        val vi = polygon[i]
        val vj = polygon[j]
        val crosses = (vi.y > point.y) != (vj.y > point.y)
        if (crosses) {
            val xAtY = (vj.x - vi.x) * (point.y - vi.y) / (vj.y - vi.y) + vi.x
            if (point.x < xAtY) inside = !inside
        }
        j = i
    }
    return inside
}

/** 2-D cross product (z component of a × b). */
fun cross(a: Translation2d, b: Translation2d): Double = a.x * b.y - a.y * b.x

/** Dot product of a and b. */
fun dot(a: Translation2d, b: Translation2d): Double = a.x * b.x + a.y * b.y

/**
 * This vector scaled to length 1, or [fallback] if it has (almost) no length.
 */
inline fun Translation2d.normalizedOr(
    fallback: () -> Translation2d
): Translation2d {
    val length = hypot(x, y)
    return if (abs(length) < 1e-9) fallback() else this / length
}

/** This vector, shortened to at most [maxLength]. */
fun Translation2d.clampMagnitude(maxLength: Double): Translation2d {
    val length = norm
    return if (length <= maxLength || length < 1e-9) this
    else this * (maxLength / length)
}
