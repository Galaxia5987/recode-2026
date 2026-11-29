package frc.robot.lib.extensions

import frc.robot.lib.FlippingUtil
import frc.robot.lib.IS_RED
import kotlin.jvm.optionals.getOrDefault
import org.wpilib.math.geometry.*
import org.wpilib.math.shape.Rectangle2d
import org.wpilib.units.Units
import org.wpilib.units.Units.Rotations
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.Distance

fun Pose2d.moveBack(distance: Distance): Pose2d =
    this + Transform2d(-distance, Units.Meters.zero(), Rotation2d.ZERO)

fun Pose2d.moveTowards(target: Pose2d, distance: Distance): Pose2d {
    val direction = this - target.withRotation(Rotation2d.ZERO)
    if (direction.translation.norm < (distance[m]))
        return target.withRotation(this.rotation)
    return (this.withRotation(Rotation2d.ZERO) +
            (direction) / direction.translation.norm * (-distance[m]))
        .withRotation(this.rotation)
}

fun Translation2d.getAngleOrDefault(): Rotation2d =
    angle.getOrDefault(Rotation2d.ZERO)

fun Translation2d.getRotationToTranslation(other: Translation2d): Rotation2d =
    (this - other).angle.getOrDefault(Rotation2d.ZERO)

fun Pose2d.flip(): Pose2d = FlippingUtil.flipFieldPose(this)

fun Pose2d.flipIfNeeded(): Pose2d = if (IS_RED) this.flip() else this

fun Pose2d.withTranslation(translation: Translation2d): Pose2d =
    Pose2d(translation, this.rotation)

fun Pose2d.toPose3d(): Pose3d = Pose3d(this)

fun Pose2d.withRotation(rotation: Rotation2d): Pose2d =
    Pose2d(this.translation, rotation)

fun Pose3d.withRotation(rotation: Rotation3d): Pose3d =
    Pose3d(this.translation, rotation)

fun Pose3d.withRotation(
    roll: Double = 0.0,
    pitch: Double = 0.0,
    yaw: Double = 0.0,
): Pose3d = Pose3d(this.translation, Rotation3d(roll, pitch, yaw))

fun Pose3d.withRotation(
    roll: Angle = Rotations.zero(),
    pitch: Angle = Rotations.zero(),
    yaw: Angle = Rotations.zero(),
): Pose3d = Pose3d(this.translation, Rotation3d(roll, pitch, yaw))

fun Pose2d.toTransform(): Transform2d =
    Transform2d(this.translation, this.rotation)

fun Pose2d.distanceFromPoint(translationMeters: Translation2d): Distance =
    Units.Meters.of(this.translation.getDistance(translationMeters))

fun Pose3d.toTransform(): Transform3d =
    Transform3d(this.translation, this.rotation)

fun Translation2d.flip(): Translation2d = FlippingUtil.flipFieldPosition(this)

fun Translation2d.flipIfNeeded(): Translation2d =
    if (IS_RED) this.flip() else this

fun Translation2d.toTransform(): Transform2d = Transform2d(this, Rotation2d())

fun Translation2d.toPose(): Pose2d = Pose2d(this, Rotation2d())

fun Translation2d.toTranslation3d(z: Distance = 0.meters): Translation3d =
    Translation3d(this.measureX, this.measureY, z)

fun Translation2d.rotationToPoint(targetPoint: Translation2d): Rotation2d =
    Rotation2d(targetPoint.x - this.x, targetPoint.y - this.y)

fun Translation2d.rotationFromPoint(translation: Translation2d): Rotation2d =
    Rotation2d(this.x - translation.x, this.y - translation.y)

fun Rotation2d.flip(): Rotation2d = FlippingUtil.flipFieldRotation(this)

fun Rotation2d.flipIfNeeded(): Rotation2d = if (IS_RED) this.flip() else this

fun Rotation2d.toTransform(): Transform2d = Transform2d(Translation2d(), this)

fun Rotation2d.toPose(): Pose2d = Pose2d(Translation2d(), this)

fun Rotation2d.toRotation3d(): Rotation3d =
    Rotation3d(0.deg, 0.deg, this.measure)

fun Transform2d.toPose(): Pose2d = Pose2d(this.translation, this.rotation)

fun Transform3d.toPose(): Pose3d = Pose3d(this.translation, this.rotation)

fun Translation2d.mirror(): Translation2d =
    Translation2d(this.x, FlippingUtil.fieldSizeY - this.y)

fun Pose2d.mirror(): Pose2d =
    Pose2d(this.translation.mirror(), this.rotation + Rotation2d.k180deg)

fun Rectangle2d.mirror(): Rectangle2d =
    Rectangle2d(this.center.mirror(), this.xWidth, this.yWidth)

fun Rectangle2d.flip(): Rectangle2d =
    Rectangle2d(this.center.flip(), this.xWidth, this.yWidth)

fun Rectangle2d.flipIfNeeded(): Rectangle2d =
    if (IS_RED) Rectangle2d(this.center.flip(), this.xWidth, this.yWidth)
    else this

fun Translation3d.toPose3d(): Pose3d = Pose3d(this, Rotation3d.ZERO)

/** A free vector (velocity, direction, offset), as opposed to a position. */
typealias Vector2d = Translation2d

fun Vector2d.unit(): Vector2d = if (norm == 0.0) this else this / norm

fun Vector2d.clampNorm(max: Double): Vector2d =
    if (norm <= max) this else this * (max / norm)

/** Consecutive pairs, including (last, first). */
fun <T> List<T>.cyclicPairs(): List<Pair<T, T>> = zip(drop(1) + first())

fun Translation2d.closestPointOnSegment(
    a: Translation2d,
    b: Translation2d,
): Translation2d {
    val ab = b - a
    val lengthSquared = ab.dot(ab)
    if (lengthSquared == 0.0) return a
    return a + ab * ((this - a).dot(ab) / lengthSquared).coerceIn(0.0, 1.0)
}

/** Even-odd ray casting; [polygon] may be concave. */
fun Translation2d.isInsidePolygon(polygon: List<Translation2d>): Boolean =
    polygon.cyclicPairs().count { (a, b) ->
        (a.y > y) != (b.y > y) &&
            x < a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y)
    } % 2 == 1

fun Rectangle2d.corners(): List<Translation2d> =
    listOf(1.0 to 1.0, -1.0 to 1.0, -1.0 to -1.0, 1.0 to -1.0).map { (sx, sy) ->
        center
            .transformBy(
                Transform2d(sx * xWidth / 2, sy * yWidth / 2, Rotation2d.ZERO)
            )
            .translation
    }
