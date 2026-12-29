package frc.robot.field

import frc.robot.drive
import frc.robot.lib.IS_RED
import frc.robot.lib.extensions.deg
import frc.robot.lib.extensions.logTrigger
import org.wpilib.command3.Trigger
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.units.measure.Angle

const val FIELD_LOGGING_PATH = "Field"

val isCloserToDepotSide: Trigger =
    Trigger { OUTPOST_CROSS_LINE_RECTANGLE.contains(drive.pose.translation) }
        .negate()
        .logTrigger("$FIELD_LOGGING_PATH/isCloserToDepotSide")

val isInDoubleFeedingZone: Trigger =
    Trigger {
            DEPOT_SIDE_DOUBLE_FEEDING_RECTANGLE.contains(drive.pose.translation)
        }
        .or {
            OUTPOST_SIDE_DOUBLE_FEEDING_RECTANGLE.contains(
                drive.pose.translation
            )
        }
        .logTrigger("$FIELD_LOGGING_PATH/isInDoubleFeedingZone")

val rotationForDoubleFeeding: Angle
    get() = if (IS_RED) 180.deg else 0.deg

val ROTATION_TOLERANCE = 30.deg

val isInDoubleFeedingRotation: Trigger =
    Trigger {
            // Subtracting rotations wraps, so headings on both sides of ±180°
            // count as near it.
            (drive.pose.rotation - Rotation2d(rotationForDoubleFeeding))
                .measure
                .isNear(0.deg, ROTATION_TOLERANCE)
        }
        .logTrigger("$FIELD_LOGGING_PATH/isInDoubleFeedingRotation")
