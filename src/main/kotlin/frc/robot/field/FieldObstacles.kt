package frc.robot.field

import frc.robot.lib.FlippingUtil
import frc.robot.lib.autopilot.APObstacle
import frc.robot.lib.extensions.corners
import frc.robot.lib.extensions.flip
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.shape.Rectangle2d

private const val HUB_SIZE = 1.1938 // 47 in

private val HUB_BLUE =
    APObstacle(
        Rectangle2d(
                Pose2d(HUB_TRANSLATION_BLUE, Rotation2d.ZERO),
                HUB_SIZE,
                HUB_SIZE,
            )
            .corners()
    )

// TODO: Use the measured tower footprint instead of the climb zone.
private val TOWER_BLUE = APObstacle(CLIMB_RECTANGLE_BLUE.corners())

private val FIELD_CORNERS =
    listOf(
        Translation2d(0.0, 0.0),
        Translation2d(FlippingUtil.fieldSizeX, 0.0),
        Translation2d(FlippingUtil.fieldSizeX, FlippingUtil.fieldSizeY),
        Translation2d(0.0, FlippingUtil.fieldSizeY),
    )

private val WALLS =
    FIELD_CORNERS.zip(FIELD_CORNERS.drop(1) + FIELD_CORNERS.first()) { a, b ->
        APObstacle(a, b)
    }

/** Both alliances, blue origin, so it never needs flipping. */
val FIELD_OBSTACLES: List<APObstacle> =
    listOf(HUB_BLUE, TOWER_BLUE).flatMap {
        listOf(it, it.map(Translation2d::flip))
    } + WALLS
