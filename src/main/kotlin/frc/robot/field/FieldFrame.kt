package frc.robot.field

import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.m
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.units.measure.Distance

// Every field position in this project uses WPILib's field frame: the origin is
// the center of the field, +X points at the blue alliance wall and +Y is to the
// left when facing +X. A blue driver faces 180 degrees and a red driver faces
// 0.
//
// Choreo and maple-sim still use the older frame, with the origin at the right
// corner of the blue alliance wall and +X pointing at the red alliance. Convert
// their positions where they enter or leave the robot code.

/** Dimensions the field constants, Choreo and maple-sim are drawn with. */
val FIELD_LENGTH: Distance = 16.541.m
val FIELD_WIDTH: Distance = 8.069.m

/**
 * Converts between the blue corner frame and the field center frame. The two
 * are half a turn apart, so the same conversion works in both directions.
 */
fun Translation2d.swapBlueCornerAndCenter(): Translation2d =
    Translation2d(FIELD_LENGTH[m] / 2 - x, FIELD_WIDTH[m] / 2 - y)

/** @see swapBlueCornerAndCenter */
fun Pose2d.swapBlueCornerAndCenter(): Pose2d =
    Pose2d(translation.swapBlueCornerAndCenter(), rotation + Rotation2d.PI)
