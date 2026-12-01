package frc.robot.field

import frc.robot.lib.autopilot.APObstacle
import frc.robot.lib.autopilot.FIELD_WALLS
import frc.robot.lib.autopilot.withFlipped
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.shape.Rectangle2d

private const val HUB_SIZE = 1.1938 // 47 in

private val HUB_BLUE =
    APObstacle(
        Rectangle2d(
            Pose2d(HUB_TRANSLATION_BLUE, Rotation2d.ZERO),
            HUB_SIZE,
            HUB_SIZE,
        )
    )

// TODO: Use the measured tower footprint instead of the climb zone.
private val TOWER_BLUE = APObstacle(CLIMB_RECTANGLE_BLUE)

val FIELD_OBSTACLES: List<APObstacle> =
    listOf(HUB_BLUE, TOWER_BLUE).withFlipped() + FIELD_WALLS
