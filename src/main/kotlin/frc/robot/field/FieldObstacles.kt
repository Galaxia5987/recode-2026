package frc.robot.field

import frc.robot.lib.FlippingUtil
import frc.robot.lib.autopilot.APObstacle
import frc.robot.lib.autopilot.APVertexObstacle
import org.wpilib.math.geometry.Translation2d

/*
 * Obstacles for Autopilot's potential field, in absolute field coordinates
 * (blue origin). Both alliances' obstacles are listed, so nothing here
 * depends on which alliance we are on, and the list never needs flipping.
 *
 * This file only uses plain geometry (no HAL, no DriverStation), so the
 * offline simulation in src/test can use it too.
 */

/** The hub footprint is a 47 in square. */
private const val HUB_SIZE = 1.1938

/** Same as HUB_TRANSLATION_BLUE in FieldConstants.kt. */
private val HUB_CENTER_BLUE = Translation2d(4.62041, 4.03463)

private val HUB_BLUE = APVertexObstacle.box(HUB_CENTER_BLUE, HUB_SIZE, HUB_SIZE)

/**
 * Tower footprint, approximated by the climb rectangle from FieldConstants.kt.
 *
 * TODO: Replace with the measured tower upright/base footprint.
 */
private val TOWER_BLUE =
    APVertexObstacle(
        Translation2d(0.0, 3.113),
        Translation2d(1.060, 3.113),
        Translation2d(1.060, 4.363),
        Translation2d(0.0, 4.363),
    )

private fun APVertexObstacle.flipped() = map(FlippingUtil::flipFieldPosition)

private val FIELD_CORNERS =
    listOf(
        Translation2d(0.0, 0.0),
        Translation2d(FlippingUtil.fieldSizeX, 0.0),
        Translation2d(FlippingUtil.fieldSizeX, FlippingUtil.fieldSizeY),
        Translation2d(0.0, FlippingUtil.fieldSizeY),
    )

/** The four field walls, as two-vertex (segment) obstacles. */
val FIELD_WALLS: List<APObstacle> =
    FIELD_CORNERS.indices.map {
        APVertexObstacle(FIELD_CORNERS[it], FIELD_CORNERS[(it + 1) % 4])
    }

/** The hubs and towers of both alliances. */
val FIELD_STRUCTURES: List<APObstacle> =
    listOf(HUB_BLUE, HUB_BLUE.flipped(), TOWER_BLUE, TOWER_BLUE.flipped())

/**
 * Everything the robot should never drive into.
 *
 * Not included yet: the bumps (drivable) and the trench (drivable only if the
 * robot fits under it). Add them here as [APVertexObstacle]s if needed.
 */
val FIELD_OBSTACLES: List<APObstacle> = FIELD_STRUCTURES + FIELD_WALLS
